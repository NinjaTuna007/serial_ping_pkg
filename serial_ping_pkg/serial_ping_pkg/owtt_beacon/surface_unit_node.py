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
"""

import json
import math
from dataclasses import dataclass

from rcl_interfaces.msg import ParameterDescriptor
from geographic_msgs.msg import GeoPoint
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32, Float64, String

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.common.geo import geodesic_m
from serial_ping_pkg.common.node_clock import node_seconds
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator, OffsetSource
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode
from serial_ping_pkg.owtt_beacon import beacon_telemetry as bt_codec
from serial_ping_pkg.owtt_beacon.acoustic_sensor import (
    RangeReport,
    SoundVelocitySource,
    acoustic_document,
    make_contact,
)
from serial_ping_pkg.owtt_beacon.agent_map import build_agent_tables
from serial_ping_pkg.owtt_beacon.command_channel import (
    ACK_STATUS_OK,
    BeaconCommandAck,
    BeaconCommandRequest,
)
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient
from serial_ping_pkg.common.acoustic_command import (
    CommandCode,
    CommandFrame,
    is_beacon_ok,
    modem_int,
    pack_command,
    parse_command,
    unpack_command,
)

# What an MQTT request may make the commander transmit to the beacon. Each is
# addressed and acked; ABORT_ALL is a shout with neither, so it is not here.
_MQTT_CODES = (
    CommandCode.START_TELEMETRY,
    CommandCode.STOP_TELEMETRY,
    CommandCode.ABORT,
    CommandCode.ENOUGH,
    CommandCode.ENOUGH_TASK,
)


@dataclass
class _RelayingCommand:
    """A command request this unit relays an ack for once it hears the beacon's OK."""

    command: str        # the MQTT word, echoed in the ack
    request_id: str


@dataclass
class _AwaitingDelta:
    """A decoded beacon broadcast waiting for the Teensy's #I delta that times it."""

    modem_id: str
    telemetry: dict     # decoded beacon telemetry, keys as the beacon sent them


class SurfaceUnitNode(WireSafeSerialNode):
    def __init__(self):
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
        # Per-modem-pair offset: owtt.offset_us until the beacon's seeded GPS
        # has given calib_min_samples true ranges for that pair.
        self.offset_calibrator = OffsetCalibrator(
            configured_offset_us=self.get_parameter('owtt.offset_us').get_parameter_value().double_value,
            min_samples=self.get_parameter('owtt.calib_min_samples').get_parameter_value().integer_value,
        )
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
        self._agents_by_name, self._agents_by_modem = build_agent_tables(
            config, self.beacon_name, self.beacon_modem_id)
        self._acoustic_contacts = {}
        self._cmd_seq = 0

        self.mqtt_enabled = self.get_parameter('mqtt.enabled').get_parameter_value().bool_value
        self.mqtt_host = self.get_parameter('mqtt.host').get_parameter_value().string_value
        self.mqtt_port = self.get_parameter('mqtt.port').get_parameter_value().integer_value
        self.mqtt_keepalive = self.get_parameter('mqtt.keepalive').get_parameter_value().integer_value
        self.mqtt_username = self.get_parameter('mqtt.username').get_parameter_value().string_value
        self.mqtt_password = self.get_parameter('mqtt.password').get_parameter_value().string_value
        self.mqtt_topic_prefix = self.get_parameter('mqtt.topic_prefix').get_parameter_value().string_value
        self.mqtt_qos = self.get_parameter('mqtt.qos').get_parameter_value().integer_value

        self.sound_velocity = self.default_sound_velocity
        self.unit_position = None     # (lat, lon) of this surface unit
        self.pending: _AwaitingDelta | None = None
        # Latest START/STOP command relayed from the inference node over MQTT,
        # awaiting the beacon's OK so we can relay the ack back.
        self.pending_cmd: _RelayingCommand | None = None
        self._acked_request_ids = set()

        # Lines are ignored until the node is fully initialised (guards against an
        # inbound line racing the publisher/MQTT setup below).
        self._ready = False

        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        self.connect_driver(
            on_line=self._on_serial_line,
            on_frame=self._on_serial_frame,
            wait_timeout=5.0)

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
        self._range_pubs = {self.beacon_name: self.range_pub}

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

    def _unit_latlon_cb(self, msg):
        self.unit_position = (msg.latitude, msg.longitude)

    def _sound_velocity_cb(self, msg):
        self.sound_velocity = float(msg.data)

    # ---------------------------------------------------- command channel (MQTT)

    def _on_mqtt(self, topic, payload):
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
        if parse_command(request.command) not in _MQTT_CODES:
            return
        if request.request_id in self._acked_request_ids:
            return  # already handled this request
        self.pending_cmd = _RelayingCommand(request.command, request.request_id)
        if self.is_commander:
            self._transmit_telemetry_command(request.command, request.request_id)

    def _transmit_telemetry_command(self, command, request_id):
        """Addressed DCCL start/stop. No beacon id means nothing is sent."""
        dest = modem_int(self.beacon_modem_id)
        own = modem_int(self.own_modem_id)
        if dest is None or own is None:
            self.get_logger().error(
                f"Not transmitting {command}: beacon.modem_id and own modem id "
                "must both be 001-255.")
            return
        code = parse_command(command)
        if code not in _MQTT_CODES:
            return
        self._cmd_seq = 1 if self._cmd_seq >= 65535 else self._cmd_seq + 1
        try:
            blob = pack_command(CommandFrame(code, dest=dest, sender=own, seq=self._cmd_seq))
            self.send_command(ti.build_broadcast_command(blob))
            self.get_logger().info(
                f"[commander] transmitting {command} to modem {dest:03d} "
                f"seq {self._cmd_seq} for request {request_id}.")
        except Exception as e:
            self.get_logger().error(f"Failed to transmit {command}: {e}")

    def _on_beacon_ack(self, modem_id):
        """Heard the beacon's OK; relay an ack to MQTT for the pending command."""
        if self.pending_cmd is None:
            self.get_logger().debug("Heard OK with no pending command; ignoring.")
            return
        pend = self.pending_cmd
        ack = BeaconCommandAck(
            command=pend.command,
            status=ACK_STATUS_OK,
            unit=self.unit_name,
            beacon=self.beacon_name,
            beacon_modem_id=modem_id,
            request_id=pend.request_id,
            stamp=node_seconds(self),
        )
        if self.mqtt is not None:
            self.mqtt.publish(self.cmd_ack_topic, ack.to_json(), qos=1)
        self._acked_request_ids.add(pend.request_id)
        if len(self._acked_request_ids) > 256:          # bound the memory
            self._acked_request_ids = set(list(self._acked_request_ids)[-128:])
        self.pending_cmd = None
        self.get_logger().info(
            f"Beacon OK heard -> relayed {ack.command} ack (request "
            f"{ack.request_id}) to '{self.cmd_ack_topic}'.")

    # ------------------------------------------------------------------ runtime

    def _on_serial_frame(self, data, stamp):
        del stamp
        if not getattr(self, '_ready', False):
            return
        if data.startswith(b'#B') or data.startswith(b'#U'):
            self.handle_line(data)

    def _on_serial_line(self, line):
        line = line.strip()
        if not line:
            return
        if line.startswith('#B') or line.startswith('#U'):
            return
        if self.handle_config_line(line):
            return
        if not getattr(self, '_ready', False):
            return
        self.handle_line(line)

    def handle_line(self, line):
        broadcast = ti.parse_broadcast_payload(line)
        if broadcast is not None:
            modem_id, payload_data = broadcast
            cmd = unpack_command(payload_data)
            if cmd is not None:
                if is_beacon_ok(cmd, modem_id) and self._accepts_modem(modem_id):
                    self._on_beacon_ack(modem_id)
                return
            telem_payload = payload_data
            if not self._accepts_modem(modem_id):
                self.get_logger().debug(
                    f"Telemetry from modem {modem_id} is not in the agent map; ignoring.")
                self.pending = None
                return
            telemetry = bt_codec.decode_telemetry(
                telem_payload, codec=self.telemetry_codec)
            if telemetry is None:
                self.get_logger().warn(
                    "Dropping telemetry frame (CRC-8 / DCCL decode failed).",
                    throttle_duration_sec=5.0)
                self.pending = None
                return
            self.pending = _AwaitingDelta(modem_id, telemetry)
            self._publish_telemetry(telemetry)
            return

        delta_us = ti.parse_owtt_delta(line, self.delta_prefix)
        if delta_us is not None:
            self._handle_delta(delta_us)
            return

        self.get_logger().debug(f"<- Teensy (unhandled): {line}")

    def _publish_telemetry(self, telemetry):
        """Foxglove / ros2 echo only. Inference reads MQTT range-report JSON."""
        msg = String()
        msg.data = json.dumps(self._jsonable_telemetry(telemetry))
        self.telemetry_pub.publish(msg)

    @staticmethod
    def _jsonable_telemetry(telemetry):
        out = dict(telemetry)
        if 'position' in out and out['position'] is not None:
            lat, lon = out['position']
            out['position'] = {'lat': lat, 'lon': lon}
        return out

    def _handle_delta(self, delta_us):
        if self.pending is None:
            self.get_logger().warn(
                "Got OWTT delta with no preceding telemetry frame, ignoring.",
                throttle_duration_sec=5.0)
            return
        modem_id = self.pending.modem_id
        telemetry = self.pending.telemetry
        # Prefer the beacon's broadcast in-situ sound velocity over our own
        # sound velocity topic / frozen default.
        c, c_src = self.sound_velocity, SoundVelocitySource.LOCAL
        telem_svs = telemetry.get('svs')
        if telem_svs is not None:
            try:
                c, c_src = float(telem_svs), SoundVelocitySource.BEACON
            except (TypeError, ValueError):
                pass

        # Resolve the offset for this modem pair (auto-calibrated if the beacon
        # is seeding its GPS; otherwise the configured fallback).
        offset_us, offset_src = self._resolve_offset(modem_id, delta_us, c, telemetry)
        rng = ti.delta_to_range_m(delta_us, offset_us, c)

        # Sanity guard: an OWTT range can't be negative, and is usually bounded.
        if rng < self.min_range_m or (self.max_range_m > 0.0 and rng > self.max_range_m):
            if rng < 0.0:
                why = (f"delta_us ({delta_us}) < offset_us ({offset_us:.0f}): "
                       "offset is too large for this link (mis-calibrated) "
                       "or the modems' clocks aren't PPS-synchronised")
            elif rng < self.min_range_m:
                why = f"below owtt.min_range_m ({self.min_range_m:.1f} m)"
            else:
                why = f"above owtt.max_range_m ({self.max_range_m:.1f} m)"
            self.get_logger().warn(
                f"Dropping unphysical range {rng:.1f} m ({why}); "
                f"delta={delta_us} us, offset={offset_us:.0f} us ({offset_src.value}), c={c:.1f} m/s.",
                throttle_duration_sec=5.0)
            self.pending = None
            return

        agent = self._agent_for(modem_id)
        beacon_label = agent.name if agent is not None else self.beacon_name
        range_msg = Float32()
        range_msg.data = float(rng)
        self._range_publisher(beacon_label).publish(range_msg)

        telem = self._jsonable_telemetry(self.pending.telemetry)
        # Node clock: the inference node compares this with its own node clock.
        stamp = node_seconds(self)
        report = RangeReport(
            surface_unit=self.unit_name,
            beacon=beacon_label,
            beacon_modem_id=self.pending.modem_id,
            stamp=stamp,
            unit_lat=self.unit_position[0] if self.unit_position else None,
            unit_lon=self.unit_position[1] if self.unit_position else None,
            range_m=float(rng),
            delta_us=float(delta_us),
            offset_us=float(offset_us),
            offset_src=offset_src,
            sound_velocity=float(c),
            sound_velocity_src=c_src,
            telemetry=telem,
        )
        self._acoustic_contacts[beacon_label] = make_contact(report)
        acoustic_msg = String()
        acoustic_msg.data = json.dumps(acoustic_document(self._acoustic_contacts.values()))
        if getattr(self, 'acoustic_pub', None) is not None:
            self.acoustic_pub.publish(acoustic_msg)

        if self.mqtt is not None:
            topic = f"{self.mqtt_topic_prefix}/{beacon_label}/range/{self.unit_name}"
            self.mqtt.publish(topic, report.to_json(), qos=self.mqtt_qos)

        if self.unit_position is None:
            self.get_logger().warn(
                f"range={rng:.2f} m but own position unknown ({self.latlon_sub.topic_name} "
                "not received yet); report has null position.", throttle_duration_sec=5.0)
        self.get_logger().info(
            f"[{self.unit_name}] beacon '{beacon_label}' delta={delta_us} us, "
            f"offset={offset_us:.0f} us ({offset_src.value}), c={c:.1f} m/s ({c_src.value}) "
            f"-> range={rng:.2f} m")
        self.pending = None

    def _accepts_modem(self, modem_id):
        table = getattr(self, '_agents_by_modem', None)
        if table:
            return ti.normalize_modem_id(modem_id) in table
        if not self.beacon_modem_id:
            return True
        return modem_id == self.beacon_modem_id

    def _agent_for(self, modem_id):
        table = getattr(self, '_agents_by_modem', None) or {}
        return table.get(ti.normalize_modem_id(modem_id))

    def _range_publisher(self, beacon_label):
        pubs = getattr(self, '_range_pubs', None)
        if pubs is None:
            return self.range_pub
        pub = pubs.get(beacon_label)
        if pub is None:
            pub = self.create_publisher(
                Float32, PackageTopics.OWTT_BEACON_RANGE_TOPIC.format(beacon=beacon_label), 10)
            pubs[beacon_label] = pub
        return pub

    def _resolve_offset(
        self,
        modem_id: str,
        delta_us: int,
        c: float,
        telemetry: dict,
    ) -> tuple[float, OffsetSource]:
        """Feed this delta to the calibrator if the beacon seeded its GPS, then return its offset.

        The true range is the slant from our antenna to the beacon's seeded
        position at its reported depth (0 if it sent none).
        """
        beacon_pos = telemetry.get('position')
        if (self.auto_calibrate and beacon_pos is not None
                and self.unit_position is not None and c > 0.0):
            depth = telemetry.get('depth') or 0.0
            slant = math.hypot(geodesic_m(*self.unit_position, *beacon_pos), depth)
            cal = self.offset_calibrator
            locked_now = cal.add_sample(modem_id, delta_us, slant, c)
            offset_us, _ = cal.offset_for(modem_id)
            count = cal.sample_count(modem_id)
            if locked_now:
                self.get_logger().info(
                    f"Auto-calibrated offset for pair (self {self.own_modem_id} "
                    f"<-> beacon {modem_id}): {offset_us:.0f} us from "
                    f"{count} seeded samples "
                    f"(configured was {cal.configured_offset_us:.0f} us). Locked.")
            elif count < cal.min_samples:
                self.get_logger().info(
                    f"Calibrating offset for beacon {modem_id}: "
                    f"{count}/{cal.min_samples} samples, "
                    f"provisional {offset_us:.0f} us "
                    f"(true range {slant:.1f} m).", throttle_duration_sec=2.0)
        return self.offset_calibrator.offset_for(modem_id)

    def to_wire_mode(self):
        # Stop the MQTT loop alongside the Teensy reset.
        if getattr(self, 'mqtt', None) is not None:
            try:
                self.mqtt.stop()
            except Exception:
                pass
        super().to_wire_mode()


def main(args=None):
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(SurfaceUnitNode, args=args, before_shutdown=SurfaceUnitNode.to_wire_mode)


if __name__ == '__main__':
    main()
