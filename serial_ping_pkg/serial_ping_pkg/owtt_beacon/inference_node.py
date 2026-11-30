"""OWTT beacon inference node (MQTT -> triangulation -> map).

Runs anywhere with MQTT reachability (e.g. a laptop). It subscribes to the
range reports the surface units publish to MQTT, and from two units' known
positions + measured ranges it triangulates the beacon's position (two-circle
intersection) and publishes it as a ``sensor_msgs/NavSatFix`` for visualisation
(e.g. Foxglove map panel).

Each MQTT report (JSON, see ``surface_unit_node``) carries the publishing
unit's lat/lon, its measured range to the beacon, and the decoded beacon
telemetry. This node ``json.loads`` that MQTT payload; it does **not**
subscribe to the surface ROS ``…/telemetry`` String. We keep the latest report
per surface unit and, on a timer, fuse the two freshest into a fix.

The estimation itself is pure and lives elsewhere: ``beacon_locator``
(BeaconLocator: freshness, slant-to-horizontal with the beacon depth,
triangulation, reported-position seeding, single-receiver fallback),
``multilateration`` (circle and least-squares geometry), ``mirror_tracker``
(MirrorTracker: resolves the two-receiver mirror over time) and
``range_only_ekf`` (RangeOnlyEkf: tracks from one receiver). This node owns
the parameters, MQTT, the START/STOP services, the publishers and timers, and
the lock that keeps the MQTT thread, the update timer and the services from
touching the locator at the same time.

Receivers: the node also re-publishes each surface unit's own GPS (carried in
its MQTT report) as a ``NavSatFix`` on ``.../receiver/<unit>`` so the receivers
show up on the same map as the beacon estimate.
"""

import json
import math
import re
import threading
import uuid
from dataclasses import fields

import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.geo import altitude_from_depth, offset_latlon
from serial_ping_pkg.common.node_clock import node_seconds, wait_on_node_clock
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport, expand_mqtt_reports
from serial_ping_pkg.owtt_beacon.beacon_locator import BeaconFix, BeaconLocator, InferenceConfig
from serial_ping_pkg.owtt_beacon.multilateration import FirstFixSide
from serial_ping_pkg.owtt_beacon.beacon_commander import BeaconCommander
from serial_ping_pkg.owtt_beacon.command_channel import BeaconCommandAck, BeaconCommandRequest
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient

# Hex digits of a uuid4 in a command's request id: unique among the few
# commands of one session, and short in the logs and the MQTT ack.
_REQUEST_ID_HEX_DIGITS = 8


class InferenceNode(Node):
    """Range reports from MQTT in, the beacon's NavSatFix out; START/STOP services out to MQTT."""

    def __init__(self) -> None:
        super().__init__('owtt_inference_node')

        config = load_yaml_config('serial_ping_pkg', 'owtt_beacon/owtt_beacon_config.yaml')
        mqtt_cfg = config.get('mqtt', {})
        inf_cfg = config.get('inference', {})
        beacon_cfg = config.get('beacon', {})

        self.declare_parameter('beacon.name', beacon_cfg.get('name', 'lolo'))

        self.declare_parameter('mqtt.host', mqtt_cfg.get('host', 'localhost'))
        self.declare_parameter('mqtt.port', mqtt_cfg.get('port', 1884))
        self.declare_parameter('mqtt.keepalive', mqtt_cfg.get('keepalive', 30))
        self.declare_parameter('mqtt.username', mqtt_cfg.get('username', ''))
        self.declare_parameter('mqtt.password', mqtt_cfg.get('password', ''))
        self.declare_parameter('mqtt.topic_prefix', mqtt_cfg.get('topic_prefix', 'owtt_beacon'))
        self.declare_parameter(
            'mqtt.acoustic_topic',
            mqtt_cfg.get('acoustic_topic', '+/unit/surface/+/+/sensor/acoustic'))

        self.config = self._read_inference_config(inf_cfg)

        self.beacon_name = self.get_parameter('beacon.name').get_parameter_value().string_value
        self.mqtt_host = self.get_parameter('mqtt.host').get_parameter_value().string_value
        self.mqtt_port = self.get_parameter('mqtt.port').get_parameter_value().integer_value
        self.mqtt_keepalive = self.get_parameter('mqtt.keepalive').get_parameter_value().integer_value
        self.mqtt_username = self.get_parameter('mqtt.username').get_parameter_value().string_value
        self.mqtt_password = self.get_parameter('mqtt.password').get_parameter_value().string_value
        self.mqtt_topic_prefix = self.get_parameter('mqtt.topic_prefix').get_parameter_value().string_value
        self.mqtt_acoustic_topic = self.get_parameter('mqtt.acoustic_topic').get_parameter_value().string_value

        # The MQTT thread adds reports, the update timer estimates, and the
        # START/STOP services reset: all three touch the locator and the smooth
        # target, so all three hold this lock while they do.
        self._lock = threading.Lock()
        self.locator = BeaconLocator(self.config, logger=self.get_logger())

        # NavSatFix publishers for each surface receiver's own GPS, created lazily.
        self._receiver_pubs: dict[str, Publisher] = {}      # unit_name -> publisher

        # Smooth-output dead-reckoning target: the last fix. The fast publish
        # timer glides it forward along its velocity between range updates, so
        # the estimate moves continuously instead of jumping. One reference, so
        # the timer thread reads a whole fix (no torn reads).
        self._smooth: BeaconFix | None = None

        self.fix_pub = self.create_publisher(
            NavSatFix, PackageTopics.OWTT_BEACON_ESTIMATE_TOPIC.format(beacon=self.beacon_name), 10)
        self.fix_alt_pub = self.create_publisher(
            NavSatFix, PackageTopics.OWTT_BEACON_ESTIMATE_ALT_TOPIC.format(beacon=self.beacon_name), 10)
        self.reported_pub = self.create_publisher(
            NavSatFix, PackageTopics.OWTT_BEACON_REPORTED_TOPIC.format(beacon=self.beacon_name), 10)
        self.telemetry_pub = self.create_publisher(
            String, PackageTopics.OWTT_BEACON_TELEMETRY_TOPIC.format(beacon=self.beacon_name), 10)

        # START/STOP command orchestration state.
        beacon_sel = self.beacon_name if self.beacon_name else '+'
        self.cmd_topic = f"{self.mqtt_topic_prefix}/{self.beacon_name}/cmd"
        self.cmd_ack_topic = f"{self.mqtt_topic_prefix}/{beacon_sel}/cmd_ack"
        self._cmd_lock = threading.Lock()     # one command in flight at a time
        self.commander = BeaconCommander(
            self.beacon_name, self.config.command_timeout_s, self.config.command_repeat_s, self.get_logger())
        # The MQTT thread feeds acks to the commander while the service thread
        # starts, sends and finishes: every commander call holds this lock, and
        # none holds it across the wait.
        self._commander_lock = threading.Lock()
        # Set by the MQTT thread when an ack closes the command in flight, to
        # end the service's wait early.
        self._acked = threading.Event()

        self.sub_topic = f"{self.mqtt_topic_prefix}/{beacon_sel}/range/+"
        self.mqtt = MqttClient(
            self.mqtt_host, self.mqtt_port, keepalive=self.mqtt_keepalive,
            username=(self.mqtt_username or None), password=(self.mqtt_password or None),
            client_id="owtt_inference", logger=self.get_logger())
        self.mqtt.set_message_handler(self._on_mqtt)
        self.mqtt.add_subscription(self.sub_topic)
        self.mqtt.add_subscription(self.mqtt_acoustic_topic)
        self.mqtt.add_subscription(self.cmd_ack_topic, qos=1)
        self.mqtt.start()

        # Services callable from Foxglove etc. Run in a reentrant group so the
        # blocking wait does not stall the estimation timer (MultiThreadedExecutor).
        self._srv_group = ReentrantCallbackGroup()
        self.start_srv = self.create_service(
            Trigger,
            PackageTopics.OWTT_BEACON_START_SERVICE.format(beacon=self.beacon_name),
            self._on_start_service,
            callback_group=self._srv_group)
        self.stop_srv = self.create_service(
            Trigger,
            PackageTopics.OWTT_BEACON_STOP_SERVICE.format(beacon=self.beacon_name),
            self._on_stop_service,
            callback_group=self._srv_group)

        self.timer = self.create_timer(self.config.update_period_s, self.update)
        # Fast publish timer: dead-reckons the latest fix along its velocity so the
        # estimate streams smoothly. Reentrant so a blocking START/STOP service or
        # the slower update() never stalls it.
        self.smooth_timer = self.create_timer(
            self.config.publish_period_s, self._publish_smooth, callback_group=self._srv_group)
        self.get_logger().info(
            f"OWTT inference node up: MQTT {self.mqtt_host}:{self.mqtt_port} "
            f"sub '{self.sub_topic}', publishing beacon '{self.beacon_name}' estimate. "
            f"Services: {self.resolve_service_name(self.start_srv.srv_name)}, "
            f"{self.resolve_service_name(self.stop_srv.srv_name)}.")

    def _read_inference_config(self, yaml_section: dict) -> InferenceConfig:
        """Declare every ``inference.*`` parameter and read it back, typed, into one InferenceConfig.

        Each defaults to the yaml value, else InferenceConfig's default.
        Declaring with the field's type keeps a whole-number yaml value from
        making a float parameter an integer one.
        """
        values = {}
        for field in fields(InferenceConfig):
            default = field.default
            if isinstance(default, FirstFixSide):
                # Declared as the lowercase word the yaml and launch files use.
                word = self.declare_parameter(
                    f'inference.{field.name}', yaml_section.get(field.name, default.value)
                ).get_parameter_value().string_value
                values[field.name] = FirstFixSide(word.lower())
                continue
            kind = type(default)
            given = yaml_section.get(field.name, default)
            # Only widen a whole-number yaml value for a float field; anything
            # else of the wrong type should fail in declare_parameter, not be
            # coerced (bool('false') is True, int(0.5) is 0).
            if kind is float and isinstance(given, int) and not isinstance(given, bool):
                given = float(given)
            value = self.declare_parameter(
                f'inference.{field.name}', given
            ).get_parameter_value()
            values[field.name] = {
                float: value.double_value,
                int: value.integer_value,
                bool: value.bool_value,
                str: value.string_value,
            }[kind]
        return InferenceConfig(**values)

    # ------------------------------------------------------------------ MQTT thread

    def _on_mqtt(self, topic: str, payload: str) -> None:
        if topic.endswith('/cmd_ack'):
            self._on_cmd_ack(payload)
            return
        reports = expand_mqtt_reports(
            payload,
            self.beacon_name,
            lambda problem: self.get_logger().warning(f"{problem} (on {topic})", throttle_duration_sec=5.0))
        if reports is None:
            self.get_logger().warning(f"Bad MQTT payload on {topic}", throttle_duration_sec=5.0)
            return
        now = node_seconds(self)
        with self._lock:
            for report in reports:
                # A unit that left its name out is named by its MQTT topic.
                if not report.surface_unit:
                    report.surface_unit = topic.rsplit('/', 1)[-1]
                self.locator.add_report(report, now)

    def _on_cmd_ack(self, payload: str) -> None:
        """A surface unit relayed the beacon's OK for the in-flight command."""
        try:
            ack = BeaconCommandAck.from_dict(json.loads(payload))
        except ValueError as e:
            self.get_logger().warning(f"Ignoring command ack: {e}", throttle_duration_sec=5.0)
            return
        with self._commander_lock:
            closed = self.commander.on_ack(ack)
        if closed:
            self._acked.set()

    # ------------------------------------------------------------------ services

    def _on_start_service(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        return self._run_command('START', response)

    def _on_stop_service(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        return self._run_command('STOP', response)

    def _run_command(self, command: str, response: Trigger.Response) -> Trigger.Response:
        """Publish the command to MQTT, re-sending until a surface unit relays
        the beacon's OK, or the timeout elapses. Returns a std_srvs/Trigger."""
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "another acoustic command is already in progress"
            return response
        try:
            request_id = uuid.uuid4().hex[:_REQUEST_ID_HEX_DIGITS]
            self._acked.clear()
            # Node clock, so a sim running faster or slower than the laptop
            # times the command the way the world sees it.
            with self._commander_lock:
                self.commander.start(command, request_id, node_seconds(self))
            self.get_logger().info(
                f"Service {command}: request {request_id}, timeout {self.config.command_timeout_s:.0f}s.")
            while True:
                with self._commander_lock:
                    request = self.commander.next_send(node_seconds(self))
                if request is None:
                    break
                self._publish_cmd(request)
                with self._commander_lock:
                    wait_s = self.commander.wait_s(node_seconds(self))
                if wait_on_node_clock(self, self._acked, wait_s):
                    break
            with self._commander_lock:
                acked_by = self.commander.finish()

            if acked_by is not None:
                response.success = True
                response.message = f"{command} acknowledged by '{acked_by}' (beacon OK)."
                # A fresh START means a new run: drop all stale tracker state and
                # buffered reports so the filter re-initialises from scratch. A
                # STOP halts estimation: clear state so the estimate stops being
                # (dead-reckoned and) published immediately instead of coasting
                # for the freshness window.
                if command == 'START':
                    self._reset_filter()
                    response.message += " Filter re-initialised."
                elif command == 'STOP':
                    self._reset_filter()
                    response.message += " Estimation halted."
            else:
                response.success = False
                response.message = (f"{command} timed out after {self.config.command_timeout_s:.0f}s "
                                    "with no beacon OK relayed.")
            self.get_logger().info(response.message)
            return response
        finally:
            self._cmd_lock.release()

    def _reset_filter(self) -> None:
        """Clear the tracker hypotheses, last estimate, and buffered range
        reports so the next update() starts a fresh estimation run."""
        with self._lock:
            self.locator.reset()
            self._smooth = None
        self.get_logger().info("Filter re-initialised (hypotheses, last fix, EKF, and reports cleared).")

    def _publish_cmd(self, request: BeaconCommandRequest) -> None:
        if self.mqtt is not None:
            self.mqtt.publish(self.cmd_topic, request.to_json(), qos=1)
        self.get_logger().info(f"-> {request.command} (request {request.request_id}) on '{self.cmd_topic}'",
                               throttle_duration_sec=1.0)

    # ------------------------------------------------------------------ ROS timer

    def update(self) -> None:
        """Timer: publish the receivers and telemetry, then the fix when there is one."""
        now = node_seconds(self)
        with self._lock:
            located = self.locator.located(now)
            # Receivers and telemetry go out whether or not a usable range
            # exists, so the receivers always show on the map.
            self._publish_receivers(located)
            self._publish_latest_telemetry(located)
            fix = self.locator.estimate(now)
            if fix is None:
                return
            # The smooth publisher streams the primary estimate, gliding it
            # along the velocity; the mirror is published here at the update rate.
            self._smooth = fix

        lat, lon = fix.latlon
        units = ', '.join(f"{r.surface_unit}={r.range_m:.1f}m" for r in fix.used)
        if len(fix.used) == 1:
            self.get_logger().info(
                f"Beacon '{self.beacon_name}' single-receiver estimate: lat={lat:.7f}, "
                f"lon={lon:.7f} (range-only EKF from {units}).", throttle_duration_sec=2.0)
            return
        mirror = fix.mirror if self.config.publish_both else None
        if mirror is not None:
            mlat, mlon = mirror
            self._publish_fix(self.fix_alt_pub, mlat, mlon, altitude_m=altitude_from_depth(fix.depth_m))
            self.get_logger().info(
                f"Beacon '{self.beacon_name}' estimate: lat={lat:.7f}, lon={lon:.7f} "
                f"| mirror: lat={mlat:.7f}, lon={mlon:.7f} (2-receiver ambiguity) "
                f"({len(fix.used)} units: {units})")
        else:
            self.get_logger().info(
                f"Beacon '{self.beacon_name}' estimate: lat={lat:.7f}, lon={lon:.7f} "
                f"({len(fix.used)} units: {units})")

    # ----------------------------------------------------- smooth output

    def _publish_smooth(self) -> None:
        """Fast timer: dead-reckon the latest fix along its velocity and publish.

        Glides the primary estimate between range updates so it moves smoothly
        instead of jumping. Stops extrapolating once measurements go stale
        (older than the freshness window) to avoid a runaway ghost.
        """
        sm = self._smooth
        if sm is None:
            return
        lat0, lon0 = sm.latlon
        vE, vN = sm.velocity
        t = sm.epoch
        dt = node_seconds(self) - t
        if dt < 0.0 or dt > self.config.freshness_window_s:
            if dt > self.config.freshness_window_s:
                return
            dt = 0.0
        sp = math.hypot(vE, vN)
        if sp > self.config.max_speed_mps and sp > 0.0:
            scale = self.config.max_speed_mps / sp
            vE, vN = vE * scale, vN * scale
        lat, lon = offset_latlon(lat0, lon0, vE * dt, vN * dt)
        self._publish_fix(self.fix_pub, lat, lon, altitude_m=altitude_from_depth(sm.depth_m))

    def _publish_receivers(self, fresh: list[RangeReport]) -> None:
        """Re-publish each surface unit's own GPS as a NavSatFix on
        ``owtt_beacon/<beacon>/receiver/<unit>`` (publishers created lazily)."""
        for r in fresh:
            unit = r.surface_unit
            pub = self._receiver_pubs.get(unit)
            if pub is None:
                pub = self.create_publisher(
                    NavSatFix,
                    PackageTopics.OWTT_BEACON_RECEIVER_TOPIC.format(
                        beacon=self.beacon_name, unit=self._safe_token(unit)),
                    10)
                self._receiver_pubs[unit] = pub
                self.get_logger().info(
                    f"Publishing receiver '{unit}' position on {pub.topic_name}")
            # Surface units sit at the surface, and the report carries no GPS altitude: 0.
            self._publish_fix(pub, float(r.unit_lat), float(r.unit_lon), altitude_m=0.0)

    @staticmethod
    def _safe_token(name: str) -> str:
        """Sanitise a unit name into a valid ROS topic token."""
        token = re.sub(r'[^0-9A-Za-z_]', '_', str(name))
        if not token or not (token[0].isalpha() or token[0] == '_'):
            token = '_' + token
        return token

    def _publish_latest_telemetry(self, located: list[RangeReport]) -> None:
        """Republish the newest report's telemetry dict as JSON (Foxglove); ``located`` is newest first."""
        if not located:
            return
        telem = located[0].telemetry
        msg = String()
        msg.data = json.dumps(telem)
        self.telemetry_pub.publish(msg)
        pos = telem.get('position')
        if isinstance(pos, dict) and pos.get('lat') is not None and pos.get('lon') is not None:
            # The beacon's own GPS fix sits at its telemetry depth.
            altitude_m = altitude_from_depth(telem.get('depth'))
            self._publish_fix(self.reported_pub, float(pos['lat']), float(pos['lon']), altitude_m=altitude_m)

    def _publish_fix(self, pub: Publisher, lat: float, lon: float, altitude_m: float) -> None:
        """Publish a NavSatFix at ``altitude_m`` (geo.altitude_from_depth's convention)."""
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.config.frame_id
        msg.latitude = float(lat)
        msg.longitude = float(lon)
        msg.altitude = float(altitude_m)
        pub.publish(msg)

    def destroy_node(self) -> None:
        """Stop the MQTT loop before the node goes."""
        try:
            self.mqtt.stop()
        except Exception:
            pass
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = InferenceNode()
    # Multi-threaded so a blocking START/STOP service call (waiting on the MQTT
    # ack) doesn't stall the estimation timer.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
