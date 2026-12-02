"""OWTT leader / transmitter node.

Talks to a Teensy 4.1 (not the Succorfish directly). The Teensy is put into
"transmitter" mode and broadcasts the leader's position on a PPS/OCXO-disciplined
schedule. This node's job on the ROS side is:

  1. On a timer, look up the modem's lat/lon from tf with smarc_georef_cpp's
     ``GeorefUtils``: the ``<robot_name>/modem_link`` origin in the tree's
     ``utm_<zone>_<band>`` frame. That includes the lever arm from the GPS
     antenna and the vehicle's current orientation.
  2. Pack it as DCCL ``Pose`` and push it to the Teensy as ``$K<nn><bytes>``.
     The Teensy shunts those bytes on air (envelope + application) and does
     timing; it does not encode.

``robot_name`` is a parameter; the launch also uses it as the namespace. A
submerged leader (LoLo) sends its depth in the Pose, so followers range to it
through the water rather than along the surface.

``smarc/latlon`` is subscribed only as a liveness signal: when the GPS goes
silent for ``max_position_age_s`` the leader stops pushing, because tf keeps
answering with the last transform it had.

The Teensy stores the latest ``$K`` payload and emits the actual ``$B``
broadcast to the Succorfish at the configured interval, optionally waiting to
hear another modem id first for round-robin scheduling among multiple leaders.
The pose that goes out is pushed again in the moment before that key, so a
moving leader is not still carrying the position from the last slow push.
"""

from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from geographic_msgs.msg import GeoPoint
from smarc_georef_cpp import GeorefUtils
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32

from serial_ping_interfaces.msg import Links
from serial_ping_pkg.common.broadcast_slot import (
    _POSE_CHECK_S,
    _POSE_LEAD_S,
    _due_key_s,
    _in_pose_lead,
    _key_after_predecessor,
)
from serial_ping_pkg.common.node_clock import node_seconds, stamp_seconds
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.common.dccl_codec import pack_pose
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.modem_position import modem_latlon
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode


class OwttLeaderNode(WireSafeSerialNode):
    """Pushes this vehicle's modem position to the Teensy as a DCCL Pose, once configured."""

    def __init__(self) -> None:
        super().__init__('owtt_leader_node')

        # robot_name is the tf prefix of this vehicle's links. Checked before
        # touching the Teensy so a bad launch fails without leaving it half-configured.
        robot_name = self.declare_parameter('robot_name', '').get_parameter_value().string_value
        self.mode = self.declare_teensy_mode(ti.TeensyMode.TRANSMITTER)
        if not robot_name and self.mode is not ti.TeensyMode.WIRE:
            raise ValueError(
                "owtt_leader_node: robot_name is empty, so there is no "
                f"'<robot_name>/{Links.MODEM_LINK}' frame. Launch it with robot_name:=<vehicle>.")
        # Modem ids tolerate ros2 launch coercion (str '069' / int 69 / float 69.0):
        # dynamically typed, normalised on read.
        id_desc = ParameterDescriptor(dynamic_typing=True)
        self.own_modem_id = ti.normalize_modem_id(
            self.declare_parameter('teensy.own_modem_id', '007', id_desc).value)
        # '000' = go first; otherwise wait to hear this modem before broadcasting.
        self.listen_for_modem_id = ti.normalize_modem_id(
            self.declare_parameter('teensy.listen_for_modem_id', '000', id_desc).value)
        # Broadcast cadence in PPS epochs (the firmware takes 1..3600).
        self.broadcast_interval_s = self.declare_parameter(
            'teensy.broadcast_interval_s', 4).get_parameter_value().integer_value
        # How often a fresh Pose is handed over between keys. The one the modem
        # actually sends is pushed again in the lead before the key.
        self.send_period_s = self.declare_parameter('leader.send_period_s', 1.0).get_parameter_value().double_value
        # Teensy $ZPAYLOADTTL: expire a stored $K after this many PPS epochs (0 = never).
        self.payload_ttl_epochs = self.declare_parameter(
            'teensy.payload_ttl_epochs', 1).get_parameter_value().integer_value
        # Stop pushing $K if the position topic has been silent this long.
        self.max_position_age_s = self.declare_parameter(
            'leader.max_position_age_s', 5.0).get_parameter_value().double_value
        self.modem_frame = f'{robot_name}/{Links.MODEM_LINK}'
        # Only transmitter mode reads tf; wire mode stays passive.
        self.georef: GeorefUtils | None = None

        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        self.connect_driver(
            on_line=self._on_serial_line, on_frame=self._on_serial_frame, wait_timeout=5.0)

        # Wire mode: configure the Teensy as a transparent passthrough and stay idle.
        if self.mode is ti.TeensyMode.WIRE:
            self.send_command(ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
            self.get_logger().warning("Started in WIRE mode: Teensy is transparent, leader is passive.")
            return

        # Put the Teensy into transmitter mode; gate $K on #Y,OK (not merely #A).
        self.arm_config_retry(ti.build_config_command(
            ti.TeensyMode.TRANSMITTER,
            self.own_modem_id,
            listen_for_modem_id=self.listen_for_modem_id,
            broadcast_interval_s=self.broadcast_interval_s,
        ))

        self.georef = GeorefUtils(node=self)

        self._last_position_stamp = None
        self._position_stale = False
        self._payload_ttl_sent = False
        self.subscription = self.create_subscription(
            GeoPoint, Topics.POS_LATLON_TOPIC, self.note_position_alive, 10)
        self.get_logger().info(
            f"Modem position from tf frame {self.modem_frame}; "
            f"GPS liveness from {self.subscription.topic_name}")
        # A vehicle with a depth sensor sends its depth in the Pose, so followers
        # place it below the surface; a stick has none and the field stays out.
        self._depth_m: float | None = None
        depth_sub = self.create_subscription(Float32, Topics.DEPTH_TOPIC, self._depth_callback, 10)
        self.get_logger().info(f"Depth for the Pose from {depth_sub.topic_name} when it publishes")

        # None until a pose has gone out, and until a predecessor has been heard.
        self._last_push_s: float | None = None
        self._key_pushed_s: float | None = None
        self._predecessor_key_s: float | None = None
        # Often enough to land inside the lead even when send_period_s is longer than it.
        self.timer = self.create_timer(min(self.send_period_s, _POSE_CHECK_S), self._on_pose_tick)
        self.get_logger().info(
            f"OWTT leader initialised (transmitter mode), pushing every "
            f"{self.send_period_s}s and again in the {_POSE_LEAD_S}s before each key; "
            f"max_position_age_s={self.max_position_age_s}, "
            f"payload_ttl_epochs={self.payload_ttl_epochs}.")

    # ------------------------------------------------------------------ helpers

    def _depth_callback(self, msg: Float32) -> None:
        # pack_pose clamps it into the Pose's depth field.
        self._depth_m = float(msg.data)

    def note_position_alive(self, _msg: GeoPoint) -> None:
        """Note when the GPS last spoke; the position itself comes from tf."""
        self._last_position_stamp = self.get_clock().now()
        if self._position_stale:
            self._position_stale = False
            self.get_logger().warning(
                f"Position topic {self.subscription.topic_name!r} resumed; "
                "resuming $K pose pushes to Teensy.")

    def destroy_node(self) -> None:
        """Stop GeorefUtils' tf thread now rather than at garbage collection."""
        if self.georef is not None:
            self.georef.shutdown()
        super().destroy_node()

    # ------------------------------------------------------------------ runtime

    def _on_serial_frame(self, data: bytes, stamp: Time) -> None:
        """A round-robin leader keys one period after the epoch it hears its predecessor."""
        if self.mode is not ti.TeensyMode.TRANSMITTER or self.listen_for_modem_id == '000':
            return
        parsed = ti.parse_broadcast_payload(data)
        if parsed is None:
            return
        modem_id, _app = parsed
        if ti.normalize_modem_id(modem_id) != self.listen_for_modem_id:
            return
        self._predecessor_key_s = _key_after_predecessor(
            stamp_seconds(stamp), self.broadcast_interval_s)

    def _on_pose_tick(self) -> None:
        """Push on the send period, and once more in the lead before this leader's key."""
        now_s = node_seconds(self)
        key_s = self._key_due(now_s)
        if key_s is not None and key_s != self._key_pushed_s:
            if self.push_pose_to_teensy():
                self._key_pushed_s = key_s
                self._last_push_s = now_s
                # The Teensy keys on this UTC second. The line is that second,
                # so a follower #I can be set against the broadcast that caused it.
                self.get_logger().info(f"Leader key at {key_s:.0f}.")
            return
        if self._last_push_s is not None and now_s - self._last_push_s < self.send_period_s:
            return
        if self.push_pose_to_teensy():
            self._last_push_s = now_s

    def _key_due(self, now_s: float) -> float | None:
        """The key this instant should refresh the pose for, or None."""
        if self.listen_for_modem_id == '000':
            return _due_key_s(now_s, self.broadcast_interval_s)
        key_s = self._predecessor_key_s
        if key_s is None or not _in_pose_lead(now_s, key_s):
            return None
        return key_s

    def _on_serial_line(self, line: str) -> None:
        """Confirm mode apply on #Y,OK; #A alone is not enough."""
        line = line.strip()
        was_confirmed = self.config_confirmed
        self.handle_config_line(line)
        if self.config_confirmed and not was_confirmed:
            self._apply_payload_ttl()

    def _apply_payload_ttl(self) -> None:
        """Push Teensy payload expiry so a dead host cannot keep stale acoustics on air."""
        if self._payload_ttl_sent:
            return
        self.send_command(f'$ZPAYLOADTTL={int(self.payload_ttl_epochs)}')
        self._payload_ttl_sent = True

    def push_pose_to_teensy(self) -> bool:
        """Hand the Teensy a fresh Pose while the position topic is alive. False when nothing was sent."""
        # Inbound #Y,OK config confirmation arrives via _on_serial_line.
        if not self.config_confirmed:
            self.get_logger().info(
                f"Waiting for Teensy config confirmation ({self._expected_ok_prefix}…) "
                "before sending pose...", throttle_duration_sec=5.0)
            return False
        if not self._payload_ttl_sent:
            self._apply_payload_ttl()
        if self._last_position_stamp is None:
            self.get_logger().debug("No position fix yet; nothing to push.")
            return False
        age_s = (self.get_clock().now() - self._last_position_stamp).nanoseconds * 1e-9
        if age_s > self.max_position_age_s:
            if not self._position_stale:
                self._position_stale = True
                self.get_logger().warning(
                    f"Position topic {self.subscription.topic_name!r} silent for {age_s:.1f}s "
                    f"(limit {self.max_position_age_s:.1f}s); stopping $K pose pushes to Teensy.")
            return False
        latlon = modem_latlon(self.georef, self.modem_frame, self.get_logger(), 'not pushing $K')
        if latlon is None:
            return False
        modem_lat, modem_lon = latlon
        try:
            blob = pack_pose(modem_lat, modem_lon, depth=self._depth_m)
        except Exception as e:
            self.get_logger().error(f"DCCL Pose pack failed: {e}")
            return False
        try:
            self.send_command(ti.build_telemetry_command(blob))
        except Exception as e:
            self.get_logger().error(f"Serial communication error: {e}")
            return False
        return True


def main(args: list[str] | None = None) -> None:
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(OwttLeaderNode, args=args, before_shutdown=OwttLeaderNode.to_wire_mode)


if __name__ == '__main__':
    main()
