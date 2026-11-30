"""OWTT surface-unit node (telemetry receiver + range estimator + MQTT uplink).

A surface unit listens (Teensy in *receiver* mode) for the beacon's telemetry
broadcasts. For each telemetry frame it:

  1. decodes the DCCL telemetry payload (``beacon.codec`` is ``dccl``),
  2. turns the paired ``#I<delta_us>`` line into a one-way-travel-time range::

         range = (delta_us - offset_us) * 1e-6 * sound_velocity

     ``offset_us`` can be **auto-calibrated per modem pair**: while the beacon
     seeds its own GPS in telemetry (``position_seed_count``), the unit knows the
     true range (own GPS vs. beacon GPS) and solves ``offset_us = delta_us -
     true_slant / c * 1e6``, then locks it and uses it after seeding stops.

  3. publishes the range locally on ROS, plus the stick's acoustic contact
     document on ``waraps/sensor/acoustic``, and
  4. publishes a JSON "range report" (its own GPS position + the measured range
     + the decoded beacon telemetry) straight to an MQTT broker, mirroring the
     smarc2 ``str_json_mqtt_bridge`` JSON-string convention.

The inference node consumes those MQTT reports from both surface units to
triangulate the beacon. As with the other OWTT nodes, the Teensy is always
reset to WIRE mode on exit.

The pairing, range gate, offset calibration, report building and command
de-duplication are pure and live in ``surface_unit`` (SurfaceUnit); this node
owns the parameters, subscriptions, MQTT, publishers and serial callbacks.
"""

import json

from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.publisher import Publisher
from geographic_msgs.msg import GeoPoint
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32, Float64, String

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.acoustic_command import pack_command, unpack_command
from serial_ping_pkg.common.command_rules import is_beacon_ok
from serial_ping_pkg.common.node_clock import node_seconds
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode
from serial_ping_pkg.owtt_beacon import beacon_telemetry as bt_codec
from serial_ping_pkg.owtt_beacon.acoustic_sensor import acoustic_document
from serial_ping_pkg.owtt_beacon.agent_map import build_agent_tables
from serial_ping_pkg.owtt_beacon.command_channel import BeaconCommandRequest
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient
from serial_ping_pkg.owtt_beacon.surface_unit import SurfaceUnit


class SurfaceUnitNode(WireSafeSerialNode):
    """One surface unit: Teensy deltas and beacon telemetry in, ranges out on ROS and MQTT."""

    def __init__(self) -> None:
        super().__init__('owtt_surface_unit_node')

        config = load_yaml_config('serial_ping_pkg', 'owtt_beacon/owtt_beacon_config.yaml')
        owtt_cfg = config.get('owtt', {})
        teensy_cfg = config.get('teensy', {})
        unit_cfg = config.get('surface_unit', {})
        beacon_cfg = config.get('beacon', {})
        mqtt_cfg = config.get('mqtt', {})

        id_desc = ParameterDescriptor(dynamic_typing=True)

        # --- OWTT range conversion ---
        self.declare_parameter('owtt.delta_prefix', owtt_cfg.get('delta_prefix', '#I'))
        self.declare_parameter('owtt.offset_us', owtt_cfg.get('offset_us', 771600.0))
        # Sanity band on the converted range. Anything below min (incl. negatives
        # from a too-large offset / unsynced clocks) or above max (0 = no cap) is
        # dropped before it reaches MQTT / triangulation.
        self.declare_parameter('owtt.min_range_m', owtt_cfg.get('min_range_m', 0.0))
        self.declare_parameter('owtt.max_range_m', owtt_cfg.get('max_range_m', 0.0))
        # Auto-calibrate offset_us per modem pair from the beacon's seeded GPS:
        # offset = delta_us - true_slant_range / c * 1e6. Locks after min_samples
        # and is then used in place of the configured owtt.offset_us.
        self.declare_parameter('owtt.auto_calibrate', owtt_cfg.get('auto_calibrate', True))
        self.declare_parameter('owtt.calib_min_samples', owtt_cfg.get('calib_min_samples', 5))
        self.declare_parameter('owtt.default_sound_velocity', owtt_cfg.get('default_sound_velocity', 1500.0))

        # --- Teensy receiver config ---
        self.declare_parameter('teensy.own_modem_id', teensy_cfg.get('own_modem_id', '067'), id_desc)
        self.declare_parameter('teensy.command_terminator', teensy_cfg.get('command_terminator', '\r\n'))
        self.declare_parameter('teensy.mode', teensy_cfg.get('mode', 'receiver'))

        # --- This surface unit + the beacon it tracks ---
        self.declare_parameter('surface_unit.name', unit_cfg.get('name', 'surface_unit'))
        # Exactly ONE surface unit should be the commander: only it transmits the
        # acoustic START/STOP (so the modems never transmit on top of each other).
        # Every unit still listens for the beacon's OK and relays it to MQTT.
        self.declare_parameter('surface_unit.commander', unit_cfg.get('commander', False))
        self.declare_parameter('beacon.name', beacon_cfg.get('name', 'lolo'))
        self.declare_parameter('beacon.codec', beacon_cfg.get('codec', bt_codec.DEFAULT_CODEC))
        # If set, only telemetry frames from this modem id are accepted. Empty =
        # accept any telemetry frame (single-beacon deployments).
        self.declare_parameter('beacon.modem_id', beacon_cfg.get('modem_id', ''), id_desc)

        # --- MQTT uplink ---
        self.declare_parameter('mqtt.enabled', mqtt_cfg.get('enabled', True))
        self.declare_parameter('mqtt.host', mqtt_cfg.get('host', 'localhost'))
        self.declare_parameter('mqtt.port', mqtt_cfg.get('port', 1884))
        self.declare_parameter('mqtt.keepalive', mqtt_cfg.get('keepalive', 30))
        self.declare_parameter('mqtt.username', mqtt_cfg.get('username', ''))
        self.declare_parameter('mqtt.password', mqtt_cfg.get('password', ''))
        self.declare_parameter('mqtt.topic_prefix', mqtt_cfg.get('topic_prefix', 'owtt_beacon'))
        self.declare_parameter('mqtt.qos', mqtt_cfg.get('qos', 0))

        self.delta_prefix = self.get_parameter('owtt.delta_prefix').get_parameter_value().string_value
        self.min_range_m = self.get_parameter('owtt.min_range_m').get_parameter_value().double_value
        self.max_range_m = self.get_parameter('owtt.max_range_m').get_parameter_value().double_value
        self.auto_calibrate = self.get_parameter('owtt.auto_calibrate').get_parameter_value().bool_value
        self.default_sound_velocity = self.get_parameter('owtt.default_sound_velocity').get_parameter_value().double_value
        self.own_modem_id = ti.normalize_modem_id(self.get_parameter('teensy.own_modem_id').value)
        self.command_terminator = self.get_parameter('teensy.command_terminator').get_parameter_value().string_value
        self.mode = self.get_parameter('teensy.mode').get_parameter_value().string_value.lower()

        self.unit_name = self.get_parameter('surface_unit.name').get_parameter_value().string_value
        self.is_commander = self.get_parameter('surface_unit.commander').get_parameter_value().bool_value
        self.beacon_name = self.get_parameter('beacon.name').get_parameter_value().string_value
        self.telemetry_codec = bt_codec.require_codec_runtime(
            self.get_parameter('beacon.codec').get_parameter_value().string_value)
        self.get_logger().info(
            f"Telemetry codec: {self.telemetry_codec} (DCCL+CRC-8)")
        beacon_modem_raw = self.get_parameter('beacon.modem_id').value
        self.beacon_modem_id = ti.normalize_modem_id(beacon_modem_raw) if beacon_modem_raw not in (None, '') else ''
        _agents_by_name, agents_by_modem = build_agent_tables(config, self.beacon_name, self.beacon_modem_id)

        self.mqtt_enabled = self.get_parameter('mqtt.enabled').get_parameter_value().bool_value
        self.mqtt_host = self.get_parameter('mqtt.host').get_parameter_value().string_value
        self.mqtt_port = self.get_parameter('mqtt.port').get_parameter_value().integer_value
        self.mqtt_keepalive = self.get_parameter('mqtt.keepalive').get_parameter_value().integer_value
        self.mqtt_username = self.get_parameter('mqtt.username').get_parameter_value().string_value
        self.mqtt_password = self.get_parameter('mqtt.password').get_parameter_value().string_value
        self.mqtt_topic_prefix = self.get_parameter('mqtt.topic_prefix').get_parameter_value().string_value
        self.mqtt_qos = self.get_parameter('mqtt.qos').get_parameter_value().integer_value

        self.unit = SurfaceUnit(
            unit_name=self.unit_name,
            beacon_name=self.beacon_name,
            beacon_modem_id=self.beacon_modem_id,
            own_modem_id=self.own_modem_id,
            agents_by_modem=agents_by_modem,
            telemetry_codec=self.telemetry_codec,
            min_range_m=self.min_range_m,
            max_range_m=self.max_range_m,
            auto_calibrate=self.auto_calibrate,
            # Per-modem-pair offset: owtt.offset_us until the beacon's seeded GPS
            # has given calib_min_samples true ranges for that pair.
            offset_calibrator=OffsetCalibrator(
                configured_offset_us=self.get_parameter('owtt.offset_us').get_parameter_value().double_value,
                min_samples=self.get_parameter('owtt.calib_min_samples').get_parameter_value().integer_value,
            ),
            sound_velocity=self.default_sound_velocity,
            is_commander=self.is_commander,
            logger=self.get_logger(),
        )

        # Lines are ignored until the node is fully initialised (guards against an
        # inbound line racing the publisher/MQTT setup below).
        self._ready = False

        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        # Everything comes on the one frames topic, text lines included, so an
        # #I arrives after the #B it follows on the wire (see _on_serial_frame).
        self.connect_driver(on_frame=self._on_serial_frame, wait_timeout=5.0)

        self.install_shutdown_guard()

        if self.mode == 'wire':
            self.send_command(ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
            self.get_logger().warn("Started in WIRE mode: Teensy is transparent, surface unit is passive.")
            return

        self.arm_config_retry(
            ti.build_config_command(ti.TeensyMode.RECEIVER, self.own_modem_id))

        # --- ROS publishers ---
        self.range_pub = self.create_publisher(
            Float32, PackageTopics.OWTT_BEACON_RANGE_TOPIC.format(beacon=self.beacon_name), 10)
        self.telemetry_pub = self.create_publisher(
            String, PackageTopics.OWTT_BEACON_TELEMETRY_TOPIC.format(beacon=self.beacon_name), 10)
        # One document lists every agent this stick has heard; the bridge
        # forwards it from /<robot>/waraps/sensor/acoustic.
        self.acoustic_pub = self.create_publisher(
            String, PackageTopics.WARA_PS_SENSOR_ACOUSTIC_TOPIC, 10)
        self._range_pubs: dict[str, Publisher] = {self.beacon_name: self.range_pub}

        # --- subscriptions ---
        self.latlon_sub = self.create_subscription(
            GeoPoint, Topics.POS_LATLON_TOPIC, self._unit_latlon_cb, 10)
        self.get_logger().info(f"Own position <- {self.latlon_sub.topic_name}")
        sound_velocity_sub = self.create_subscription(
            Float64, PackageTopics.SOUND_VELOCITY_TOPIC, self._sound_velocity_cb, 10)
        self.get_logger().info(
            f"Sound velocity <- {sound_velocity_sub.topic_name}; "
            f"{self.default_sound_velocity} m/s until a sample arrives.")

        # --- MQTT uplink + command channel ---
        self.mqtt = None
        self.report_topic = f"{self.mqtt_topic_prefix}/{self.beacon_name}/range/{self.unit_name}"
        self.cmd_topic = f"{self.mqtt_topic_prefix}/{self.beacon_name}/cmd"
        self.cmd_ack_topic = f"{self.mqtt_topic_prefix}/{self.beacon_name}/cmd_ack"
        if self.mqtt_enabled:
            self.mqtt = MqttClient(
                self.mqtt_host, self.mqtt_port, keepalive=self.mqtt_keepalive,
                username=(self.mqtt_username or None), password=(self.mqtt_password or None),
                client_id=f"owtt_surface_{self.unit_name}", logger=self.get_logger())
            self.mqtt.set_message_handler(self._on_mqtt)
            self.mqtt.add_subscription(self.cmd_topic, qos=1)
            self.mqtt.start()
            self.get_logger().info(
                f"MQTT uplink -> {self.mqtt_host}:{self.mqtt_port} topic '{self.report_topic}'; "
                f"command channel <- '{self.cmd_topic}'"
                + (" (this unit is the COMMANDER)." if self.is_commander else " (listener)."))

        self._ready = True
        self.get_logger().info(
            f"OWTT surface unit '{self.unit_name}' initialised (receiver mode), "
            f"tracking beacon '{self.beacon_name}'"
            + (f" (modem {self.beacon_modem_id})." if self.beacon_modem_id else " (any modem)."))

    # ------------------------------------------------------------------ callbacks

    def _unit_latlon_cb(self, msg: GeoPoint) -> None:
        self.unit.unit_position = (msg.latitude, msg.longitude)

    def _sound_velocity_cb(self, msg: Float64) -> None:
        self.unit.sound_velocity = float(msg.data)

    # ---------------------------------------------------- command channel (MQTT)

    def _on_mqtt(self, topic: str, payload: str) -> None:
        """MQTT thread: a START/STOP request from the inference node.

        The commander transmits a DCCL START_TELEMETRY or STOP_TELEMETRY
        addressed to ``beacon.modem_id``. Every unit remembers the pending
        command so that whoever hears the beacon's OK relays the ack.
        The inference node re-publishes until acked, so we de-dup by request_id.
        """
        try:
            request = BeaconCommandRequest.from_dict(json.loads(payload))
        except ValueError as e:
            self.get_logger().warn(f"Ignoring MQTT command on {topic}: {e}", throttle_duration_sec=5.0)
            return
        frame = self.unit.on_command_request(request)
        if frame is None:
            return
        try:
            self.send_command(ti.build_broadcast_command(pack_command(frame)))
            self.get_logger().info(
                f"[commander] transmitting {request.command} to modem {frame.dest:03d} "
                f"seq {frame.seq} for request {request.request_id}.")
        except Exception as e:
            self.get_logger().error(f"Failed to transmit {request.command}: {e}")

    def _relay_beacon_ok(self, modem_id: str) -> None:
        """Heard the beacon's OK; relay an ack to MQTT for the request waiting on it."""
        ack = self.unit.on_beacon_ok(modem_id, node_seconds(self))
        if ack is None:
            return
        if self.mqtt is not None:
            self.mqtt.publish(self.cmd_ack_topic, ack.to_json(), qos=1)
        self.get_logger().info(
            f"Beacon OK heard -> relayed {ack.command} ack (request "
            f"{ack.request_id}) to '{self.cmd_ack_topic}'.")

    # ------------------------------------------------------------------ runtime

    def _on_serial_frame(self, data: bytes, stamp: Time) -> None:
        """Every serial record in wire order: ``#B``/``#U`` as bytes, the rest as text.

        An ``#I`` pairs with the last ``#B`` heard, so both must come on the
        driver's one frames topic. On the text topic an ``#I`` could overtake
        the ``#B`` sent just before it, since two topics keep no order.
        """
        del stamp
        if data.startswith(b'#B') or data.startswith(b'#U'):
            if getattr(self, '_ready', False):
                self.handle_line(data)
            return
        # The driver's own decoding of a text line.
        self._on_serial_line(data.decode('utf-8', 'replace'))

    def _on_serial_line(self, line: str) -> None:
        line = line.strip()
        if not line:
            return
        if self.handle_config_line(line):
            return
        if not getattr(self, '_ready', False):
            return
        self.handle_line(line)

    def handle_line(self, line: str | bytes) -> None:
        broadcast = ti.parse_broadcast_payload(line)
        if broadcast is not None:
            modem_id, payload_data = broadcast
            cmd = unpack_command(payload_data)
            if cmd is not None:
                if is_beacon_ok(cmd, modem_id) and self.unit.accepts_modem(modem_id):
                    self._relay_beacon_ok(modem_id)
                return
            telemetry = self.unit.on_telemetry(modem_id, payload_data)
            if telemetry is not None:
                # Foxglove / ros2 echo only. Inference reads MQTT range-report JSON.
                self.telemetry_pub.publish(String(data=json.dumps(telemetry)))
            return

        delta_us = ti.parse_owtt_delta(line, self.delta_prefix)
        if delta_us is not None:
            self._handle_delta(delta_us)
            return

        self.get_logger().debug(f"<- Teensy (unhandled): {line}")

    def _handle_delta(self, delta_us: float) -> None:
        # Node clock: the inference node compares the stamp with its own node clock.
        report = self.unit.on_delta(delta_us, node_seconds(self))
        if report is None:
            return
        self._range_publisher(report.beacon).publish(Float32(data=report.range_m))
        self.acoustic_pub.publish(
            String(data=json.dumps(acoustic_document(self.unit.contacts.values()))))
        if self.mqtt is not None:
            topic = f"{self.mqtt_topic_prefix}/{report.beacon}/range/{self.unit_name}"
            self.mqtt.publish(topic, report.to_json(), qos=self.mqtt_qos)

        if report.unit_lat is None:
            self.get_logger().warn(
                f"range={report.range_m:.2f} m but own position unknown ({self.latlon_sub.topic_name} "
                "not received yet); report has null position.", throttle_duration_sec=5.0)
        self.get_logger().info(
            f"[{self.unit_name}] beacon '{report.beacon}' delta={delta_us} us, "
            f"offset={report.offset_us:.0f} us ({report.offset_src.value}), "
            f"c={report.sound_velocity:.1f} m/s ({report.sound_velocity_src.value}) "
            f"-> range={report.range_m:.2f} m")

    def _range_publisher(self, beacon_label: str) -> Publisher:
        """The range publisher for ``beacon_label``, created the first time that beacon is heard."""
        pub = self._range_pubs.get(beacon_label)
        if pub is None:
            pub = self.create_publisher(
                Float32, PackageTopics.OWTT_BEACON_RANGE_TOPIC.format(beacon=beacon_label), 10)
            self._range_pubs[beacon_label] = pub
        return pub

    def to_wire_mode(self) -> None:
        # Stop the MQTT loop alongside the Teensy reset.
        if getattr(self, 'mqtt', None) is not None:
            try:
                self.mqtt.stop()
            except Exception:
                pass
        super().to_wire_mode()


def main(args: list[str] | None = None) -> None:
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(SurfaceUnitNode, args=args, before_shutdown=SurfaceUnitNode.to_wire_mode)


if __name__ == '__main__':
    main()
