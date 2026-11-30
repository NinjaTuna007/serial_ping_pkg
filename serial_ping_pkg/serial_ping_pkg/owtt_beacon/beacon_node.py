"""OWTT beacon node (telemetry transmitter).

This is the "beacon" of the owtt_beacon scenario: a vehicle (default ``lolo``,
configurable) that periodically broadcasts a small telemetry payload over the
acoustic link. It talks to a Teensy 4.1 in *transmitter* mode (not the
Succorfish directly).

It subscribes to a configurable subset of telemetry sources and packs them
with ``beacon.codec`` (``dccl``: ``BeaconTelemetry`` id 124 plus CRC-8),
then pushes ``$K<nn><payload>`` to the Teensy. The Teensy stores those bytes
as-is and broadcasts on its PPS/OCXO schedule.

Telemetry sources, relative to the robot namespace the launch pushes:
    position  smarc/latlon          geographic_msgs/GeoPoint
    depth     smarc/depth           std_msgs/Float32 (metres, +down)
    svs       smarc/sound_velocity  std_msgs/Float64 (m/s)
    speed     smarc/speed           std_msgs/Float32
    bt        waraps/sensor/bt      std_msgs/String (JSON, field 'tip')

Broadcasting svs lets the surface units convert travel time to range with the
beacon's in-situ sound velocity instead of a frozen default.

Broadcasting depth lets the inference node turn the surface units' *slant*
ranges into horizontal ranges (the beacon may be submerged).

Like the OWTT leader, it waits for the Teensy's ``#Y,OK,<own_id>`` mode-apply
confirmation before sending, and always resets the Teensy to WIRE mode on exit.

Command channel: ``acoustic_cmd_node`` hears the DCCL command and publishes
``START_TELEMETRY`` or ``STOP_TELEMETRY`` on ``acoustic_telemetry``. This node
follows that topic. It does not broadcast until a start arrives, unless
``autostart`` is set. The acoustic command node sends the DCCL ``OK``.
"""

import json

from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from geographic_msgs.msg import GeoPoint
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32, Float64, String

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode
from serial_ping_pkg.owtt_beacon import beacon_telemetry as bt_codec
from serial_ping_pkg.common.acoustic_command import CommandCode
from serial_ping_pkg.common.ascii_on_air import LATLON_DECIMALS


class BeaconNode(WireSafeSerialNode):
    """Packs this vehicle's telemetry and hands it to the Teensy, between START and STOP."""

    def __init__(self) -> None:
        super().__init__('owtt_beacon_node')

        config = load_yaml_config('serial_ping_pkg', 'owtt_beacon/owtt_beacon_config.yaml')
        teensy_cfg = config.get('teensy', {})
        beacon_cfg = config.get('beacon', {})

        # --- Teensy transmitter config ---
        id_desc = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('teensy.own_modem_id', teensy_cfg.get('own_modem_id', '101'), id_desc)
        self.declare_parameter('teensy.listen_for_modem_id', teensy_cfg.get('listen_for_modem_id', '000'), id_desc)
        self.declare_parameter('teensy.broadcast_interval_s', teensy_cfg.get('broadcast_interval_s', 1))
        self.declare_parameter('teensy.command_terminator', teensy_cfg.get('command_terminator', '\r\n'))
        self.declare_parameter('teensy.mode', teensy_cfg.get('mode', 'transmitter'))

        # --- Beacon telemetry config ---
        self.declare_parameter('beacon.name', beacon_cfg.get('name', 'lolo'))
        # Subset of {position, speed, bt}; default broadcasts ONLY bt info.
        self.declare_parameter('beacon.telemetry_fields', beacon_cfg.get('telemetry_fields', ['bt']))
        self.declare_parameter('beacon.codec', beacon_cfg.get('codec', bt_codec.DEFAULT_CODEC))
        self.declare_parameter('beacon.bt_json_field', beacon_cfg.get('bt_json_field', 'tip'))
        # Keep only the action-client name from the bt tip, dropping the trailing
        # status, e.g. "A_Chilling (Status.RUNNING)" -> "A_Chilling" (saves bytes).
        self.declare_parameter('beacon.bt_name_only', beacon_cfg.get('bt_name_only', True))
        # The action name is a ROS-topic-like path; keep only the segment after
        # the last '/', e.g. "/lolo/move_to" -> "move_to" (the prefix is the robot).
        self.declare_parameter('beacon.bt_basename', beacon_cfg.get('bt_basename', True))
        # Strip this leading prefix from the bt name, e.g. "A_Chilling" ->
        # "Chilling" (the "A_" carries no info). Empty = keep as-is.
        self.declare_parameter('beacon.bt_strip_prefix', beacon_cfg.get('bt_strip_prefix', 'A_'))
        self.declare_parameter(
            'beacon.position_precision',
            beacon_cfg.get('position_precision', LATLON_DECIMALS))
        self.declare_parameter('beacon.max_bt_len', beacon_cfg.get('max_bt_len', 32))
        # Max on-air bytes for the modem packet (Succorfish NM3 caps at 64).
        # Encoded application is trimmed to this; the Teensy adds the envelope.
        self.declare_parameter('beacon.max_onair_bytes', beacon_cfg.get('max_onair_bytes', 64))
        self.declare_parameter('beacon.send_period_s', beacon_cfg.get('send_period_s', 1.0))
        # Include the beacon's own GPS in the first N broadcasts (even if
        # 'position' is not a permanent field) so the inference node can lock the
        # correct branch, then drop it to save acoustic bytes. 0 = disabled.
        self.declare_parameter('beacon.position_seed_count', beacon_cfg.get('position_seed_count', 0))

        # --- Broadcast START/STOP command channel ---
        # The beacon does NOT broadcast until it hears a DCCL START addressed
        # to this modem (and stops on STOP). Both are acknowledged with a
        # DCCL OK sent immediately as $B.
        self.declare_parameter('beacon.autostart', beacon_cfg.get('autostart', False))
        # Modem ids allowed to command START/STOP. Empty list = accept anyone.
        self.declare_parameter('beacon.commander_modem_ids',
                               beacon_cfg.get('commander_modem_ids', []), id_desc)

        self.own_modem_id = ti.normalize_modem_id(self.get_parameter('teensy.own_modem_id').value)
        self.listen_for_modem_id = ti.normalize_modem_id(self.get_parameter('teensy.listen_for_modem_id').value)
        self.broadcast_interval_s = self.get_parameter('teensy.broadcast_interval_s').get_parameter_value().integer_value
        self.command_terminator = self.get_parameter('teensy.command_terminator').get_parameter_value().string_value
        self.mode = self.get_parameter('teensy.mode').get_parameter_value().string_value.lower()

        self.name = self.get_parameter('beacon.name').get_parameter_value().string_value
        self.telemetry_fields = list(self.get_parameter('beacon.telemetry_fields').get_parameter_value().string_array_value)
        self.telemetry_codec = bt_codec.require_codec_runtime(
            self.get_parameter('beacon.codec').get_parameter_value().string_value)
        self.bt_json_field = self.get_parameter('beacon.bt_json_field').get_parameter_value().string_value
        self.bt_name_only = self.get_parameter('beacon.bt_name_only').get_parameter_value().bool_value
        self.bt_basename = self.get_parameter('beacon.bt_basename').get_parameter_value().bool_value
        self.bt_strip_prefix = self.get_parameter('beacon.bt_strip_prefix').get_parameter_value().string_value
        self.position_precision = self.get_parameter('beacon.position_precision').get_parameter_value().integer_value
        self.max_bt_len = self.get_parameter('beacon.max_bt_len').get_parameter_value().integer_value
        self.max_onair_bytes = self.get_parameter('beacon.max_onair_bytes').get_parameter_value().integer_value
        # Budget for the encoded payload = modem on-air limit (envelope is
        # added by the Teensy; application is the $K bytes).
        self._max_payload_len = max(0, self.max_onair_bytes)
        self.send_period_s = self.get_parameter('beacon.send_period_s').get_parameter_value().double_value
        self.position_seed_count = self.get_parameter('beacon.position_seed_count').get_parameter_value().integer_value

        self.autostart = self.get_parameter('beacon.autostart').get_parameter_value().bool_value
        commander_ids_raw = self.get_parameter('beacon.commander_modem_ids').value or []
        self.commander_modem_ids = {ti.normalize_modem_id(c) for c in commander_ids_raw}

        if not self.telemetry_fields:
            self.telemetry_fields = ['bt']
        self.get_logger().info(
            f"Telemetry codec: {self.telemetry_codec} (DCCL+CRC-8)")

        # Telemetry is gated by START/STOP commands (unless autostart is set).
        self.broadcasting = self.autostart

        # Latest telemetry values.
        self._telemetry_sent = 0      # count of telemetry broadcasts pushed
        self.latest_position: tuple[float, float] | None = None   # (lat, lon)
        self.latest_depth: float | None = None      # metres below surface (+down)
        self.latest_svs: float | None = None        # sound velocity, m/s
        self.latest_speed: float | None = None      # m/s
        self.latest_bt: str | None = None

        # Hold off on $K telemetry until the Teensy reports #Y,OK (mode applied).
        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        self.connect_driver(
            on_line=self._on_serial_line,
            on_frame=self._on_serial_frame,
            wait_timeout=5.0)

        # Always leave the Teensy as a tame wire when this process exits.
        self.install_shutdown_guard()

        if self.mode == 'wire':
            self.send_command(ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
            self.get_logger().warn("Started in WIRE mode: Teensy is transparent, beacon is passive.")
            return

        # Configure the Teensy as a transmitter; retry until #Y,OK.
        self.arm_config_retry(ti.build_config_command(
            ti.TeensyMode.TRANSMITTER,
            self.own_modem_id,
            listen_for_modem_id=self.listen_for_modem_id,
            broadcast_interval_s=self.broadcast_interval_s,
        ))

        self.create_subscription(
            String, PackageTopics.ACOUSTIC_TELEMETRY_TOPIC, self._on_telemetry_command, 10)
        self._setup_subscriptions()

        self.send_timer = self.create_timer(self.send_period_s, self.push_telemetry)
        cmd_src = (', '.join(sorted(self.commander_modem_ids))
                   if self.commander_modem_ids else 'anyone')
        self.get_logger().info(
            f"OWTT beacon '{self.name}' initialised (transmitter mode); fields="
            f"{self.telemetry_fields}, every {self.send_period_s}s. "
            f"Telemetry is {'ON (autostart)' if self.broadcasting else 'OFF'}; "
            f"waiting for START_TELEMETRY/STOP_TELEMETRY on "
            f"{PackageTopics.ACOUSTIC_TELEMETRY_TOPIC} "
            f"(air address {self.own_modem_id}, from {cmd_src}).")

    # ------------------------------------------------------------------ setup

    def _setup_subscriptions(self) -> None:
        fields = set(self.telemetry_fields)
        # Subscribe to position if it is a permanent field OR we are seeding it.
        if 'position' in fields or self.position_seed_count > 0:
            sub = self.create_subscription(
                GeoPoint, Topics.POS_LATLON_TOPIC, self._latlon_cb, 10)
            self.get_logger().info(f"Telemetry[position] <- {sub.topic_name}")
        if 'depth' in fields:
            sub = self.create_subscription(Float32, Topics.DEPTH_TOPIC, self._depth_cb, 10)
            self.get_logger().info(f"Telemetry[depth] <- {sub.topic_name}")
        if 'svs' in fields:
            sub = self.create_subscription(
                Float64, PackageTopics.SOUND_VELOCITY_TOPIC, self._svs_cb, 10)
            self.get_logger().info(f"Telemetry[svs] <- {sub.topic_name}")
        if 'speed' in fields:
            sub = self.create_subscription(Float32, Topics.SPEED_TOPIC, self._speed_cb, 10)
            self.get_logger().info(f"Telemetry[speed] <- {sub.topic_name}")
        if 'bt' in fields:
            sub = self.create_subscription(
                String, Topics.WARA_PS_SENSOR_BT_TOPIC, self._bt_cb, 10)
            self.get_logger().info(f"Telemetry[bt] <- {sub.topic_name}")

    # ------------------------------------------------------------------ callbacks

    def _latlon_cb(self, msg: GeoPoint) -> None:
        self.latest_position = (msg.latitude, msg.longitude)

    def _depth_cb(self, msg: Float32) -> None:
        self.latest_depth = float(msg.data)

    def _svs_cb(self, msg: Float64) -> None:
        self.latest_svs = float(msg.data)

    def _speed_cb(self, msg: Float32) -> None:
        self.latest_speed = float(msg.data)

    def _bt_cb(self, msg: String) -> None:
        # bt is published as a JSON string, e.g. {"agent-uuid": ..., "tip": "..."}.
        # Extract the configured field; fall back to the raw string.
        raw = msg.data
        try:
            obj = json.loads(raw)
            tip = str(obj.get(self.bt_json_field, raw))
        except (ValueError, TypeError):
            tip = raw
        if self.bt_name_only:
            # Keep only the action-client name before the status parenthetical,
            # e.g. "A_Chilling (Status.RUNNING)" -> "A_Chilling".
            tip = tip.split(' (')[0].strip()
        if self.bt_basename and '/' in tip:
            # The action name is a ROS-topic-like path; keep the last segment,
            # e.g. "/lolo/move_to" -> "move_to" or "ActionClient(/lolo/move_to)"
            # -> "move_to". Strip wrapping punctuation left by parents like
            # "ActionClient(...)".
            tip = tip.rsplit('/', 1)[-1].strip(' ()[]{}')
        if self.bt_strip_prefix and tip.startswith(self.bt_strip_prefix):
            # Drop the useless leading prefix, e.g. "A_Chilling" -> "Chilling".
            tip = tip[len(self.bt_strip_prefix):]
        self.latest_bt = tip

    # ------------------------------------------------------------------ runtime

    def _on_serial_frame(self, data: bytes, stamp: Time) -> None:
        del stamp
        if data.startswith(b'#B') or data.startswith(b'#U'):
            self.handle_line(data)

    def _on_serial_line(self, line: str | bytes) -> None:
        """Parse an inbound line: config confirmation + DCCL START/STOP.

        The Teensy forwards every received modem broadcast to the host even in
        transmitter mode, so the beacon can listen for command broadcasts here.
        ``#B``/``#U`` are handled on ``on_frame`` so binary payloads are not
        dropped.
        """
        if isinstance(line, (bytes, bytearray)):
            self.handle_line(bytes(line))
            return
        line = line.strip()
        if not line:
            return
        if line.startswith('#B') or line.startswith('#U'):
            return
        self.handle_line(line)

    def handle_line(self, line: str | bytes) -> None:
        """Config acks only; a heard ``#B``/``#U`` needs nothing here (acoustic_cmd_node takes commands)."""
        if isinstance(line, str) and self.handle_config_line(line):
            return

    def _on_telemetry_command(self, msg: String) -> None:
        verb = (msg.data or '').split(' ', 1)[0]
        if verb not in (CommandCode.START_TELEMETRY.name, CommandCode.STOP_TELEMETRY.name):
            return
        want_broadcasting = (verb == CommandCode.START_TELEMETRY.name)
        transition = (want_broadcasting != self.broadcasting)
        self.broadcasting = want_broadcasting
        if transition:
            self.get_logger().info(
                f"{verb}: telemetry "
                f"{'STARTED' if self.broadcasting else 'STOPPED'}.")
        else:
            self.get_logger().info(
                f"{verb}: already "
                f"{'broadcasting' if self.broadcasting else 'stopped'}.")

    def push_telemetry(self) -> None:
        """Timer: hand the Teensy a fresh ``$K`` while broadcasting and configured."""
        if not self.broadcasting:
            return
        if not self.config_confirmed:
            self.get_logger().info(
                f"Waiting for Teensy config confirmation ({self._expected_ok_prefix}…) "
                "before sending telemetry...", throttle_duration_sec=5.0)
            return

        # During the seeding window, force-include position so the inference
        # node can lock the correct branch; afterwards revert to configured fields.
        fields = list(self.telemetry_fields)
        seeding = self._telemetry_sent < self.position_seed_count
        if seeding and 'position' not in fields:
            fields = fields + ['position']

        payload = bt_codec.encode_telemetry(
            fields,
            position=self.latest_position,
            depth=self.latest_depth,
            svs=self.latest_svs,
            speed=self.latest_speed,
            bt=self.latest_bt,
            precision=self.position_precision,
            max_bt_len=self.max_bt_len,
            max_payload_len=self._max_payload_len,
            codec=self.telemetry_codec,
        )
        if not payload:
            self.get_logger().info(
                "No telemetry available yet for the enabled fields; nothing to send.",
                throttle_duration_sec=5.0)
            return

        if self._max_payload_len:
            full = bt_codec.encode_telemetry(
                fields, position=self.latest_position, depth=self.latest_depth,
                svs=self.latest_svs, speed=self.latest_speed, bt=self.latest_bt,
                precision=self.position_precision, max_bt_len=self.max_bt_len,
                codec=self.telemetry_codec)
            if len(full) > self._max_payload_len:
                self.get_logger().warn(
                    f"Telemetry payload {len(full)}B exceeds the "
                    f"{self.max_onair_bytes}B on-air limit; trimmed to {len(payload)}B. "
                    f"Shorten bt (beacon.max_bt_len) or drop fields.",
                    throttle_duration_sec=10.0)

        try:
            self.send_command(ti.build_telemetry_command(payload))
            self._telemetry_sent += 1
            if seeding and self._telemetry_sent == self.position_seed_count:
                self.get_logger().info(
                    f"Position-seeding done after {self.position_seed_count} broadcasts; "
                    "reverting to configured telemetry fields.")
        except Exception as e:
            self.get_logger().error(f"Serial communication error: {e}")


def main(args: list[str] | None = None) -> None:
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(BeaconNode, args=args, before_shutdown=BeaconNode.to_wire_mode)


if __name__ == '__main__':
    main()
