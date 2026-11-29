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
from dataclasses import dataclass
from operator import attrgetter

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.geo import offset_latlon
from serial_ping_pkg.common.node_clock import node_seconds, wait_on_node_clock
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.owtt_beacon.acoustic_sensor import expand_mqtt_reports
from serial_ping_pkg.owtt_beacon.beacon_locator import BeaconLocator
from serial_ping_pkg.owtt_beacon.range_only_ekf import RangeOnlyEkf
from serial_ping_pkg.owtt_beacon.command_channel import (
    ACK_STATUS_OK,
    BeaconCommandAck,
    BeaconCommandRequest,
)
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient


@dataclass
class _InFlightCommand:
    """The START/STOP service call waiting for a unit to relay the beacon's OK."""

    request: BeaconCommandRequest
    event: threading.Event          # set by the MQTT thread when the ack arrives
    acked_by: str | None = None     # the unit that relayed it


class InferenceNode(Node):
    def __init__(self):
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

        self.declare_parameter('inference.update_period_s', inf_cfg.get('update_period_s', 1.0))
        # How often to (re)publish the estimate. Faster than update_period_s so the
        # fix glides via the motion model between range measurements (no jumps).
        self.declare_parameter('inference.publish_period_s', inf_cfg.get('publish_period_s', 0.1))
        self.declare_parameter('inference.freshness_window_s', inf_cfg.get('freshness_window_s', 10.0))
        self.declare_parameter('inference.min_units', inf_cfg.get('min_units', 2))
        self.declare_parameter('inference.frame_id', inf_cfg.get('frame_id', 'map'))
        # first-fix disambiguation: which of the two solutions to prefer before
        # we have a previous estimate: north | south | east | west
        self.declare_parameter('inference.first_fix_prefer', inf_cfg.get('first_fix_prefer', 'north'))
        # With only 2 receivers the fix is genuinely two-fold ambiguous; publish
        # the mirror solution too (on .../estimate_alt) so both show on the map.
        self.declare_parameter('inference.publish_both', inf_cfg.get('publish_both', True))
        # Beacon depth (m, +down) to use when telemetry carries none: converts the
        # measured slant range to a horizontal range. 0 = treat ranges as horizontal.
        self.declare_parameter('inference.assumed_depth_m', inf_cfg.get('assumed_depth_m', 0.0))
        # Constant-velocity motion model: disambiguates over time + clamps jumps.
        self.declare_parameter('inference.motion_model', inf_cfg.get('motion_model', True))
        self.declare_parameter('inference.max_speed_mps', inf_cfg.get('max_speed_mps', 2.0))
        # Use the beacon's own reported GPS (telemetry 'position') to lock the
        # correct branch when it is available (e.g. seed broadcasts before diving).
        self.declare_parameter('inference.use_reported_position', inf_cfg.get('use_reported_position', True))
        # Single-receiver range-only EKF: when only one unit reports, track the
        # beacon from a known initial position + constant-velocity vehicle model.
        self.declare_parameter('inference.single_receiver', inf_cfg.get('single_receiver', True))
        # Known initial position to bootstrap the range-only filter (0,0 = use the
        # beacon's reported GPS, else the last multi-receiver fix).
        self.declare_parameter('inference.initial_lat', inf_cfg.get('initial_lat', 0.0))
        self.declare_parameter('inference.initial_lon', inf_cfg.get('initial_lon', 0.0))
        self.declare_parameter('inference.range_std_m', inf_cfg.get('range_std_m', 2.0))
        self.declare_parameter('inference.single_init_pos_std_m', inf_cfg.get('single_init_pos_std_m', 50.0))
        self.declare_parameter('inference.single_init_vel_std_mps', inf_cfg.get('single_init_vel_std_mps', 1.0))
        self.declare_parameter('inference.process_accel_std_mps2', inf_cfg.get('process_accel_std_mps2', 0.3))
        # Timestamp handling. Each report carries the surface unit's local 'stamp'
        # (set when the range was actually measured). Use it -- not the MQTT
        # arrival time -- as the measurement epoch, so delayed/jittery MQTT
        # delivery is placed correctly in time (freshness, filter dt, smoothing).
        # Assumes the surface units' clocks are roughly NTP-synced to this host.
        self.declare_parameter('inference.use_report_stamp', inf_cfg.get('use_report_stamp', True))
        # Trust the report 'stamp' only when |arrival - stamp| <= this; beyond it
        # the sender's clock is assumed unsynced and we fall back to arrival time.
        self.declare_parameter('inference.max_clock_skew_s', inf_cfg.get('max_clock_skew_s', 30.0))
        # START/STOP command orchestration (services -> MQTT -> surface units).
        self.declare_parameter('inference.command_timeout_s', inf_cfg.get('command_timeout_s', 10.0))
        self.declare_parameter('inference.command_repeat_s', inf_cfg.get('command_repeat_s', 1.5))

        self.beacon_name = self.get_parameter('beacon.name').get_parameter_value().string_value
        self.mqtt_host = self.get_parameter('mqtt.host').get_parameter_value().string_value
        self.mqtt_port = self.get_parameter('mqtt.port').get_parameter_value().integer_value
        self.mqtt_keepalive = self.get_parameter('mqtt.keepalive').get_parameter_value().integer_value
        self.mqtt_username = self.get_parameter('mqtt.username').get_parameter_value().string_value
        self.mqtt_password = self.get_parameter('mqtt.password').get_parameter_value().string_value
        self.mqtt_topic_prefix = self.get_parameter('mqtt.topic_prefix').get_parameter_value().string_value
        self.mqtt_acoustic_topic = self.get_parameter('mqtt.acoustic_topic').get_parameter_value().string_value
        self.update_period_s = self.get_parameter('inference.update_period_s').get_parameter_value().double_value
        self.publish_period_s = self.get_parameter('inference.publish_period_s').get_parameter_value().double_value
        self.freshness_window_s = self.get_parameter('inference.freshness_window_s').get_parameter_value().double_value
        self.min_units = self.get_parameter('inference.min_units').get_parameter_value().integer_value
        self.frame_id = self.get_parameter('inference.frame_id').get_parameter_value().string_value
        self.first_fix_prefer = self.get_parameter('inference.first_fix_prefer').get_parameter_value().string_value.lower()
        self.publish_both = self.get_parameter('inference.publish_both').get_parameter_value().bool_value
        self.assumed_depth_m = self.get_parameter('inference.assumed_depth_m').get_parameter_value().double_value
        self.motion_model = self.get_parameter('inference.motion_model').get_parameter_value().bool_value
        self.max_speed_mps = self.get_parameter('inference.max_speed_mps').get_parameter_value().double_value
        self.use_reported_position = self.get_parameter('inference.use_reported_position').get_parameter_value().bool_value
        self.single_receiver = self.get_parameter('inference.single_receiver').get_parameter_value().bool_value
        self.initial_lat = self.get_parameter('inference.initial_lat').get_parameter_value().double_value
        self.initial_lon = self.get_parameter('inference.initial_lon').get_parameter_value().double_value
        self.range_std_m = self.get_parameter('inference.range_std_m').get_parameter_value().double_value
        self.single_init_pos_std_m = self.get_parameter('inference.single_init_pos_std_m').get_parameter_value().double_value
        self.single_init_vel_std_mps = self.get_parameter('inference.single_init_vel_std_mps').get_parameter_value().double_value
        self.process_accel_std_mps2 = self.get_parameter('inference.process_accel_std_mps2').get_parameter_value().double_value
        self.use_report_stamp = self.get_parameter('inference.use_report_stamp').get_parameter_value().bool_value
        self.max_clock_skew_s = self.get_parameter('inference.max_clock_skew_s').get_parameter_value().double_value
        self.command_timeout_s = self.get_parameter('inference.command_timeout_s').get_parameter_value().double_value
        self.command_repeat_s = self.get_parameter('inference.command_repeat_s').get_parameter_value().double_value

        # The MQTT thread adds reports, the update timer estimates, and the
        # START/STOP services reset: all three touch the locator and the smooth
        # target, so all three hold this lock while they do.
        self._lock = threading.Lock()
        initial = (self.initial_lat, self.initial_lon)
        self.locator = BeaconLocator(
            freshness_window_s=self.freshness_window_s,
            min_units=self.min_units,
            first_fix_side=self.first_fix_prefer,
            assumed_depth_m=self.assumed_depth_m,
            motion_model=self.motion_model,
            max_speed_mps=self.max_speed_mps,
            use_reported_position=self.use_reported_position,
            single_receiver=self.single_receiver,
            # 0, 0 is the documented "no configured start".
            initial_latlon=None if initial == (0.0, 0.0) else initial,
            use_report_stamp=self.use_report_stamp,
            max_clock_skew_s=self.max_clock_skew_s,
            ekf=RangeOnlyEkf(
                range_std_m=self.range_std_m,
                init_pos_std_m=self.single_init_pos_std_m,
                init_vel_std_mps=self.single_init_vel_std_mps,
                process_accel_std_mps2=self.process_accel_std_mps2,
                max_speed_mps=self.max_speed_mps,
                max_dt_s=self.freshness_window_s,
            ),
            logger=self.get_logger(),
        )

        # NavSatFix publishers for each surface receiver's own GPS, created lazily.
        self._receiver_pubs = {}      # unit_name -> publisher

        # Smooth-output dead-reckoning target: (lat, lon, vE, vN, t). The fast
        # publish timer glides this forward along the velocity between range
        # updates, so the estimate moves continuously instead of jumping. Stored
        # as one tuple so the timer thread reads it atomically (no torn reads).
        self._smooth = None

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
        self._pending_cmd: _InFlightCommand | None = None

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

        self.timer = self.create_timer(self.update_period_s, self.update)
        # Fast publish timer: dead-reckons the latest fix along its velocity so the
        # estimate streams smoothly. Reentrant so a blocking START/STOP service or
        # the slower update() never stalls it.
        self.smooth_timer = self.create_timer(
            self.publish_period_s, self._publish_smooth, callback_group=self._srv_group)
        self.get_logger().info(
            f"OWTT inference node up: MQTT {self.mqtt_host}:{self.mqtt_port} "
            f"sub '{self.sub_topic}', publishing beacon '{self.beacon_name}' estimate. "
            f"Services: {self.resolve_service_name(self.start_srv.srv_name)}, "
            f"{self.resolve_service_name(self.stop_srv.srv_name)}.")

    # ------------------------------------------------------------------ MQTT thread

    def _on_mqtt(self, topic, payload):
        if topic.endswith('/cmd_ack'):
            self._on_cmd_ack(payload)
            return
        reports = expand_mqtt_reports(
            payload,
            self.beacon_name,
            lambda problem: self.get_logger().warn(f"{problem} (on {topic})", throttle_duration_sec=5.0))
        if reports is None:
            self.get_logger().warn(f"Bad MQTT payload on {topic}", throttle_duration_sec=5.0)
            return
        now = node_seconds(self)
        with self._lock:
            for report in reports:
                # A unit that left its name out is named by its MQTT topic.
                if not report.surface_unit:
                    report.surface_unit = topic.rsplit('/', 1)[-1]
                self.locator.add_report(report, now)

    def _on_cmd_ack(self, payload):
        """A surface unit relayed the beacon's OK for the in-flight command."""
        try:
            ack = BeaconCommandAck.from_dict(json.loads(payload))
        except ValueError as e:
            self.get_logger().warn(f"Ignoring command ack: {e}", throttle_duration_sec=5.0)
            return
        pend = self._pending_cmd
        if pend is None:
            return
        if (ack.request_id == pend.request.request_id
                and ack.command == pend.request.command
                and ack.status == ACK_STATUS_OK):
            pend.acked_by = ack.unit
            pend.event.set()
            self.get_logger().info(
                f"{pend.request.command} acked by '{ack.unit}' (request {pend.request.request_id}).")

    # ------------------------------------------------------------------ services

    def _on_start_service(self, request, response):
        return self._run_command('START', response)

    def _on_stop_service(self, request, response):
        return self._run_command('STOP', response)

    def _run_command(self, command, response):
        """Publish the command to MQTT, re-sending until a surface unit relays
        the beacon's OK, or the timeout elapses. Returns a std_srvs/Trigger."""
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "another acoustic command is already in progress"
            return response
        try:
            request_id = uuid.uuid4().hex[:8]
            event = threading.Event()
            in_flight = _InFlightCommand(
                BeaconCommandRequest(command, request_id, beacon=self.beacon_name), event)
            self._pending_cmd = in_flight
            self.get_logger().info(
                f"Service {command}: request {request_id}, timeout {self.command_timeout_s:.0f}s.")

            # Node clock, so a sim running faster or slower than the laptop
            # times the command the way the world sees it.
            deadline = node_seconds(self) + self.command_timeout_s
            while node_seconds(self) < deadline:
                self._publish_cmd(in_flight.request)
                remaining = deadline - node_seconds(self)
                if wait_on_node_clock(self, event, min(self.command_repeat_s, remaining)):
                    break

            pend = self._pending_cmd
            self._pending_cmd = None
            if pend is not None and pend.event.is_set():
                response.success = True
                response.message = f"{command} acknowledged by '{pend.acked_by}' (beacon OK)."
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
                response.message = (f"{command} timed out after {self.command_timeout_s:.0f}s "
                                    "with no beacon OK relayed.")
            self.get_logger().info(response.message)
            return response
        finally:
            self._cmd_lock.release()

    def _reset_filter(self):
        """Clear the tracker hypotheses, last estimate, and buffered range
        reports so the next update() starts a fresh estimation run."""
        with self._lock:
            self.locator.reset()
            self._smooth = None
        self.get_logger().info("Filter re-initialised (hypotheses, last fix, EKF, and reports cleared).")

    def _publish_cmd(self, request: BeaconCommandRequest) -> None:
        # Each repeat carries the time it was sent.
        request.ts = node_seconds(self)
        if self.mqtt is not None:
            self.mqtt.publish(self.cmd_topic, request.to_json(), qos=1)
        self.get_logger().info(f"-> {request.command} (request {request.request_id}) on '{self.cmd_topic}'",
                               throttle_duration_sec=1.0)

    # ------------------------------------------------------------------ ROS timer

    def update(self):
        now = node_seconds(self)
        with self._lock:
            located = self.locator.located(now)
            # Receivers and telemetry go out whether or not a usable range
            # exists, so the receivers always show on the map.
            self._publish_receivers(located)
            self._publish_latest_telemetry(located)
            fix = self.locator.estimate(located)
            if fix is None:
                return
            # The smooth publisher streams the primary estimate, gliding it
            # along the velocity; the mirror is published here at the update rate.
            self._smooth = (*fix.latlon, *fix.velocity, fix.epoch)

        lat, lon = fix.latlon
        units = ', '.join(f"{r.surface_unit}={r.range_m:.1f}m" for r in fix.used)
        if len(fix.used) == 1:
            self.get_logger().info(
                f"Beacon '{self.beacon_name}' single-receiver estimate: lat={lat:.7f}, "
                f"lon={lon:.7f} (range-only EKF from {units}).", throttle_duration_sec=2.0)
            return
        mirror = fix.mirror if self.publish_both else None
        if mirror is not None:
            mlat, mlon = mirror
            self._publish_fix(self.fix_alt_pub, mlat, mlon)
            self.get_logger().info(
                f"Beacon '{self.beacon_name}' estimate: lat={lat:.7f}, lon={lon:.7f} "
                f"| mirror: lat={mlat:.7f}, lon={mlon:.7f} (2-receiver ambiguity) "
                f"({len(fix.used)} units: {units})")
        else:
            self.get_logger().info(
                f"Beacon '{self.beacon_name}' estimate: lat={lat:.7f}, lon={lon:.7f} "
                f"({len(fix.used)} units: {units})")

    # ----------------------------------------------------- smooth output

    def _publish_smooth(self):
        """Fast timer: dead-reckon the latest fix along its velocity and publish.

        Glides the primary estimate between range updates so it moves smoothly
        instead of jumping. Stops extrapolating once measurements go stale
        (older than the freshness window) to avoid a runaway ghost.
        """
        sm = self._smooth
        if sm is None:
            return
        lat0, lon0, vE, vN, t = sm
        dt = node_seconds(self) - t
        if dt < 0.0 or dt > self.freshness_window_s:
            if dt > self.freshness_window_s:
                return
            dt = 0.0
        sp = math.hypot(vE, vN)
        if sp > self.max_speed_mps and sp > 0.0:
            scale = self.max_speed_mps / sp
            vE, vN = vE * scale, vN * scale
        lat, lon = offset_latlon(lat0, lon0, vE * dt, vN * dt)
        self._publish_fix(self.fix_pub, lat, lon)

    def _publish_receivers(self, fresh):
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
            self._publish_fix(pub, float(r.unit_lat), float(r.unit_lon))

    @staticmethod
    def _safe_token(name):
        """Sanitise a unit name into a valid ROS topic token."""
        token = re.sub(r'[^0-9A-Za-z_]', '_', str(name))
        if not token or not (token[0].isalpha() or token[0] == '_'):
            token = '_' + token
        return token

    def _publish_latest_telemetry(self, fresh):
        """Republish the newest report's telemetry dict as JSON (Foxglove)."""
        if not fresh:
            return
        latest = max(fresh, key=attrgetter('meas_time'))
        telem = latest.telemetry
        msg = String()
        msg.data = json.dumps(telem)
        self.telemetry_pub.publish(msg)
        pos = telem.get('position')
        if isinstance(pos, dict) and pos.get('lat') is not None and pos.get('lon') is not None:
            self._publish_fix(self.reported_pub, float(pos['lat']), float(pos['lon']))

    def _publish_fix(self, pub, lat, lon):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.latitude = float(lat)
        msg.longitude = float(lon)
        msg.altitude = 0.0
        pub.publish(msg)

    def destroy_node(self):
        try:
            self.mqtt.stop()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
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
