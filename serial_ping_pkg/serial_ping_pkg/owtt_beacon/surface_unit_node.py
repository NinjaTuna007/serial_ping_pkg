"""OWTT surface-unit node (telemetry receiver + range estimator + MQTT uplink).

A surface unit listens (Teensy in *receiver* mode) for the beacon's telemetry
broadcasts. For each telemetry frame it:

  1. decodes the DCCL telemetry payload,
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
It is past 300 lines with this docstring: the code is about 290 lines of
parameter reads into SurfaceUnit and one callback per topic, with no logic
left to split out.
"""

import json

from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from geographic_msgs.msg import GeoPoint
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32, Float64, String

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.acoustic_command import pack_command, unpack_command
from serial_ping_pkg.common.command_rules import is_beacon_ok
from serial_ping_pkg.common.node_clock import node_seconds
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode
from serial_ping_pkg.owtt_beacon.acoustic_sensor import acoustic_document
from serial_ping_pkg.owtt_beacon.agent_map import DEFAULT_BEACON_MODEM_ID, DEFAULT_BEACON_NAME, Agent
from serial_ping_pkg.owtt_beacon.command_channel import BeaconCommandRequest, cmd_ack_topic, cmd_topic, range_topic
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient
from serial_ping_pkg.owtt_beacon.surface_unit import SurfaceUnit


class SurfaceUnitNode(WireSafeSerialNode):
    """One surface unit: Teensy deltas and beacon telemetry in, ranges out on ROS and MQTT."""

    def __init__(self) -> None:
        super().__init__('owtt_surface_unit_node')

        # The surface unit's own name in MQTT reports (own GPS is smarc/latlon under robot_name).
        self.unit_name = self.declare_parameter('surface_unit.name', 'surface_unit').get_parameter_value().string_value
        self.beacon_name = self.declare_parameter('beacon.name', DEFAULT_BEACON_NAME).get_parameter_value().string_value
        # Modem ids tolerate ros2 launch coercion (str '067', int 67): dynamically typed, normalised on read.
        id_desc = ParameterDescriptor(dynamic_typing=True)
        # Only telemetry from this modem is accepted; '' accepts any (single-beacon deployments).
        # Anything else that is not a modem id fails here, through Agent.
        beacon_modem_raw = self.declare_parameter('beacon.modem_id', DEFAULT_BEACON_MODEM_ID, id_desc).value
        self.beacon_modem_id = (
            Agent(self.beacon_name, beacon_modem_raw).modem_id if beacon_modem_raw not in (None, '') else '')
        self.own_modem_id = ti.normalize_modem_id(
            self.declare_parameter('teensy.own_modem_id', '067', id_desc).value)
        # Sanity band on the converted range. Anything below min (incl. negatives
        # from a too-large offset / unsynced clocks) or above max (0 = no cap) is
        # dropped before it reaches MQTT / triangulation.
        self.min_range_m = self.declare_parameter('owtt.min_range_m', 0.0).get_parameter_value().double_value
        self.max_range_m = self.declare_parameter('owtt.max_range_m', 0.0).get_parameter_value().double_value
        # Auto-calibrate offset_us per modem pair from the beacon's seeded GPS:
        # offset = delta_us - true_slant_range / c * 1e6. Locks after
        # calib_min_samples and is then used in place of owtt.offset_us.
        self.auto_calibrate = self.declare_parameter('owtt.auto_calibrate', True).get_parameter_value().bool_value
        # Calibrated for lolo <-> floatsam, Askö 2026.
        offset_us = self.declare_parameter('owtt.offset_us', 771600.0).get_parameter_value().double_value
        calib_min_samples = self.declare_parameter('owtt.calib_min_samples', 5).get_parameter_value().integer_value
        # Until smarc/sound_velocity or the beacon's own svs arrives.
        self.default_sound_velocity = self.declare_parameter(
            'owtt.default_sound_velocity', 1500.0).get_parameter_value().double_value
        # Exactly ONE surface unit should be the commander: only it transmits the
        # acoustic START/STOP (so the modems never transmit on top of each other).
        # Every unit still listens for the beacon's OK and relays it to MQTT.
        self.is_commander = self.declare_parameter('surface_unit.commander', False).get_parameter_value().bool_value

        self.unit = SurfaceUnit(
            unit_name=self.unit_name,
            beacon_name=self.beacon_name,
            beacon_modem_id=self.beacon_modem_id,
            own_modem_id=self.own_modem_id,
            min_range_m=self.min_range_m,
            max_range_m=self.max_range_m,
            auto_calibrate=self.auto_calibrate,
            offset_calibrator=OffsetCalibrator(
                configured_offset_us=offset_us,
                min_samples=calib_min_samples,
                # No stability gate: the beacon moves while it seeds its GPS,
                # so its true range never holds still.
                stable_window_s=None,
                max_spread_m=None,
            ),
            sound_velocity=self.default_sound_velocity,
            is_commander=self.is_commander,
            logger=self.get_logger(),
        )

        self.mode = self.declare_teensy_mode(ti.TeensyMode.RECEIVER)
        # MQTT is set up last, but its params are declared here, before the
        # wire-mode return and whether or not MQTT is enabled, so they always
        # show in `ros2 param list` and a launch value is never dropped silently.
        mqtt_enabled = self.declare_parameter('mqtt.enabled', True).get_parameter_value().bool_value
        # An empty host or port 0 is MqttClient's default broker.
        mqtt_host = self.declare_parameter('mqtt.host', '').get_parameter_value().string_value
        mqtt_port = self.declare_parameter('mqtt.port', 0).get_parameter_value().integer_value
        mqtt_keepalive = self.declare_parameter('mqtt.keepalive', 30).get_parameter_value().integer_value
        mqtt_username = self.declare_parameter('mqtt.username', '').get_parameter_value().string_value
        mqtt_password = self.declare_parameter('mqtt.password', '').get_parameter_value().string_value
        # Prefix of the beacon topics command_channel spells (range_topic, cmd_topic, ...).
        self.mqtt_topic_prefix = self.declare_parameter(
            'mqtt.topic_prefix', 'tuper/owtt_beacon').get_parameter_value().string_value
        self.mqtt_qos = self.declare_parameter('mqtt.qos', 0).get_parameter_value().integer_value

        # Lines are ignored until the node is fully initialised (guards against an
        # inbound line racing the publisher/MQTT setup below).
        self._ready = False
        # The MQTT uplink, or None in WIRE mode and with MQTT off.
        self.mqtt: MqttClient | None = None

        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        # Everything comes on the one frames topic, text lines included, so an
        # #I arrives after the #B it follows on the wire (see _on_serial_frame).
        self.connect_driver(on_frame=self._on_serial_frame, wait_timeout=5.0)

        if self.mode is ti.TeensyMode.WIRE:
            self.send_command(ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
            self.get_logger().warning("Started in WIRE mode: Teensy is transparent, surface unit is passive.")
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
        self.cmd_topic = cmd_topic(self.mqtt_topic_prefix, self.beacon_name)
        self.cmd_ack_topic = cmd_ack_topic(self.mqtt_topic_prefix, self.beacon_name)
        if mqtt_enabled:
            self.mqtt = MqttClient(
                mqtt_host, mqtt_port, keepalive=mqtt_keepalive,
                username=(mqtt_username or None), password=(mqtt_password or None),
                client_id=f"owtt_surface_{self.unit_name}", logger=self.get_logger())
            self.mqtt.set_message_handler(self._on_mqtt)
            self.mqtt.add_subscription(self.cmd_topic, qos=1)
            self.mqtt.start()
            report_topic = range_topic(self.mqtt_topic_prefix, self.beacon_name, self.unit_name)
            self.get_logger().info(
                f"MQTT uplink -> {self.mqtt.host}:{self.mqtt.port} topic '{report_topic}'; "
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
            self.get_logger().warning(f"Ignoring MQTT command on {topic}: {e}", throttle_duration_sec=5.0)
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

    def _on_serial_frame(self, data: bytes, _stamp: Time) -> None:
        """Every serial record in wire order: ``#B``/``#U`` as bytes, the rest as text.

        An ``#I`` pairs with the last ``#B`` heard, so both must come on the
        driver's one frames topic. On the text topic an ``#I`` could overtake
        the ``#B`` sent just before it, since two topics keep no order.
        """
        if data.startswith(b'#B') or data.startswith(b'#U'):
            if self._ready:
                self.read_beacon_frame(data)
            return
        # The driver's own decoding of a text line.
        self._on_serial_line(data.decode('utf-8', 'replace'))

    def _on_serial_line(self, line: str) -> None:
        line = line.strip()
        if not line:
            return
        if self.handle_config_line(line):
            return
        if not self._ready:
            return
        # Broadcasts come as frames (read_beacon_frame); a text line is an #I or noise.
        delta_us = ti.parse_owtt_delta(line)
        if delta_us is not None:
            self._handle_delta(delta_us)
            return
        self.get_logger().debug(f"<- Teensy (unhandled): {line}")

    def read_beacon_frame(self, frame: bytes) -> None:
        """A ``#B``/``#U``: relay the beacon's OK, or decode its telemetry."""
        broadcast = ti.parse_broadcast_payload(frame)
        if broadcast is None:
            self.get_logger().debug(f"<- Teensy (unhandled): {frame!r}")
            return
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

    def _handle_delta(self, delta_us: float) -> None:
        # Node clock: the inference node compares the stamp with its own node clock.
        report = self.unit.on_delta(delta_us, node_seconds(self))
        if report is None:
            return
        self.range_pub.publish(Float32(data=report.range_m))
        self.acoustic_pub.publish(
            String(data=json.dumps(acoustic_document(self.unit.contacts.values()))))
        if self.mqtt is not None:
            self.mqtt.publish(
                range_topic(self.mqtt_topic_prefix, report.beacon, self.unit_name),
                report.to_json(),
                qos=self.mqtt_qos)

        if report.unit_lat is None:
            self.get_logger().warning(
                f"range={report.range_m:.2f} m but own position unknown ({self.latlon_sub.topic_name} "
                "not received yet); report has null position.", throttle_duration_sec=5.0)
        self.get_logger().info(
            f"[{self.unit_name}] beacon '{report.beacon}' delta={delta_us} us, "
            f"offset={report.offset_us:.0f} us ({report.offset_src.value}), "
            f"c={report.sound_velocity:.1f} m/s ({report.sound_velocity_src.value}) "
            f"-> range={report.range_m:.2f} m")

    def to_wire_mode(self) -> None:
        # The Teensy first, so a broker that will not let go cannot keep it out of WIRE.
        super().to_wire_mode()
        if self.mqtt is not None:
            self.mqtt.stop()


def main(args: list[str] | None = None) -> None:
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(SurfaceUnitNode, args=args, before_shutdown=SurfaceUnitNode.to_wire_mode)


if __name__ == '__main__':
    main()
