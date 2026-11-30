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

``robot_name`` is a parameter; the launch also uses it as the namespace. Leaders are
vehicle-specific and are never named ``lolo`` (that is the follower).

``smarc/latlon`` is subscribed only as a liveness signal: when the GPS goes
silent for ``max_position_age_s`` the leader stops pushing, because tf keeps
answering with the last transform it had.

The Teensy stores the latest ``$K`` payload and emits the actual ``$B``
broadcast to the Succorfish at the configured interval, optionally waiting to
hear another modem id first for round-robin scheduling among multiple leaders.
"""

from rcl_interfaces.msg import ParameterDescriptor
from geographic_msgs.msg import GeoPoint
from smarc_georef_cpp import GeorefUtils
from smarc_msgs.msg import Topics
from std_msgs.msg import Float32

from serial_ping_interfaces.msg import Links
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.common.dccl_codec import pack_pose
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.modem_position import modem_latlon
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode


class OwttLeaderNode(WireSafeSerialNode):
    """Pushes this vehicle's modem position to the Teensy as a DCCL Pose, once configured."""

    def __init__(self) -> None:
        super().__init__('owtt_leader_node')

        config = load_yaml_config('serial_ping_pkg', 'tuper_owtt/tuper_owtt_config.yaml')
        teensy_cfg = config.get('teensy', {})
        leader_cfg = config.get('leader', {})

        # --- Teensy transmitter parameters ---
        # Modem ids tolerate ros2 launch coercion (str '069' / int 69 / float 69.0);
        # declared dynamically typed and normalised on read.
        id_desc = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('teensy.own_modem_id', teensy_cfg.get('own_modem_id', '007'), id_desc)
        self.declare_parameter('teensy.listen_for_modem_id', teensy_cfg.get('listen_for_modem_id', '000'), id_desc)
        self.declare_parameter('teensy.broadcast_interval_s', teensy_cfg.get('broadcast_interval_s', 4))
        self.declare_parameter('teensy.mode', teensy_cfg.get('mode', 'transmitter'))

        # --- Leader parameters ---
        # Leaders are vehicle-specific and are NOT named 'lolo' (that's the follower).
        # robot_name is the tf prefix of this vehicle's links.
        self.declare_parameter('robot_name', '')
        self.declare_parameter('leader.send_period_s', leader_cfg.get('send_period_s', 1.0))
        # Stop pushing $K if the position topic has been silent this long.
        self.declare_parameter(
            'leader.max_position_age_s',
            leader_cfg.get('max_position_age_s', 5.0))
        # Teensy $ZPAYLOADTTL — expire stored $K after N PPS epochs (0 = never).
        self.declare_parameter(
            'teensy.payload_ttl_epochs',
            teensy_cfg.get('payload_ttl_epochs', 1))

        self.own_modem_id = ti.normalize_modem_id(self.get_parameter('teensy.own_modem_id').value)
        self.listen_for_modem_id = ti.normalize_modem_id(self.get_parameter('teensy.listen_for_modem_id').value)
        self.broadcast_interval_s = self.get_parameter('teensy.broadcast_interval_s').get_parameter_value().integer_value
        self.mode = self.get_parameter('teensy.mode').get_parameter_value().string_value.lower()
        self.send_period_s = self.get_parameter('leader.send_period_s').get_parameter_value().double_value
        self.max_position_age_s = self.get_parameter(
            'leader.max_position_age_s').get_parameter_value().double_value
        self.payload_ttl_epochs = int(self.get_parameter(
            'teensy.payload_ttl_epochs').get_parameter_value().integer_value)

        # Checked before touching the Teensy so a bad launch fails without
        # leaving it half-configured.
        robot_name = self.get_parameter('robot_name').get_parameter_value().string_value
        if not robot_name and self.mode != 'wire':
            raise ValueError(
                "owtt_leader_node: robot_name is empty, so there is no "
                f"'<robot_name>/{Links.MODEM_LINK}' frame. Launch it with robot_name:=<vehicle>.")
        self.modem_frame = f'{robot_name}/{Links.MODEM_LINK}'
        # Only transmitter mode reads tf; wire mode stays passive.
        self.georef: GeorefUtils | None = None

        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        self.connect_driver(on_line=self._on_serial_line, wait_timeout=5.0)

        # Always leave the Teensy as a tame wire when this process exits.
        self.install_shutdown_guard()

        # Wire mode: configure the Teensy as a transparent passthrough and stay idle.
        if self.mode == 'wire':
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
            GeoPoint, Topics.POS_LATLON_TOPIC, self.latlon_callback, 10)
        self.get_logger().info(
            f"Modem position from tf frame {self.modem_frame}; "
            f"GPS liveness from {self.subscription.topic_name}")
        # A vehicle with a depth sensor sends its depth in the Pose, so followers
        # place it below the surface; a stick has none and the field stays out.
        self._depth_m: float | None = None
        depth_sub = self.create_subscription(Float32, Topics.DEPTH_TOPIC, self._depth_callback, 10)
        self.get_logger().info(f"Depth for the Pose from {depth_sub.topic_name} when it publishes")

        self.timer = self.create_timer(self.send_period_s, self.push_gps_to_teensy)
        self.get_logger().info(
            f"OWTT leader initialised (transmitter mode), pushing every "
            f"{self.send_period_s}s; max_position_age_s={self.max_position_age_s}, "
            f"payload_ttl_epochs={self.payload_ttl_epochs}.")

    # ------------------------------------------------------------------ helpers

    def _depth_callback(self, msg: Float32) -> None:
        # pack_pose clamps it into the Pose's depth field.
        self._depth_m = float(msg.data)

    def latlon_callback(self, msg: GeoPoint) -> None:
        """Note when the GPS last spoke; the position itself comes from tf."""
        del msg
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

    def push_gps_to_teensy(self) -> None:
        """Timer: hand the Teensy a fresh Pose while the position topic is alive."""
        # Inbound #Y,OK config confirmation arrives via _on_serial_line.
        if not self.config_confirmed:
            self.get_logger().info(
                f"Waiting for Teensy config confirmation ({self._expected_ok_prefix}…) "
                "before sending pose...", throttle_duration_sec=5.0)
            return
        if not self._payload_ttl_sent:
            self._apply_payload_ttl()
        if self._last_position_stamp is None:
            self.get_logger().debug("No position fix yet; nothing to push.")
            return
        age_s = (self.get_clock().now() - self._last_position_stamp).nanoseconds * 1e-9
        if age_s > self.max_position_age_s:
            if not self._position_stale:
                self._position_stale = True
                self.get_logger().warning(
                    f"Position topic {self.subscription.topic_name!r} silent for {age_s:.1f}s "
                    f"(limit {self.max_position_age_s:.1f}s); stopping $K pose pushes to Teensy.")
            return
        latlon = modem_latlon(self.georef, self.modem_frame, self.get_logger(), 'not pushing $K')
        if latlon is None:
            return
        modem_lat, modem_lon = latlon
        try:
            blob = pack_pose(modem_lat, modem_lon, depth=self._depth_m)
        except Exception as e:
            self.get_logger().error(f"DCCL Pose pack failed: {e}")
            return
        try:
            self.send_command(ti.build_telemetry_command(blob))
        except Exception as e:
            self.get_logger().error(f"Serial communication error: {e}")


def main(args: list[str] | None = None) -> None:
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(OwttLeaderNode, args=args, before_shutdown=OwttLeaderNode.to_wire_mode)


if __name__ == '__main__':
    main()
