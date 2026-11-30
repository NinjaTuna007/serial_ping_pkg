"""OWTT follower / receiver node.

Talks to a Teensy 4.1 (not the Succorfish directly). The Teensy is put into
"receiver" mode and:
  * passes through the Succorfish broadcast frames (``#B`` with ASCII
    ``lat,lon`` or DCCL Pose after the timestamp envelope)
  * additionally emits a one-way-travel-time delta line (default prefix ``#I``)
    once it has measured the OWTT for the most recent broadcast.

This node decodes the leader position from the broadcast and turns the delta
into a range using::

    range = (delta_us - offset_us) * 1e-6 * sound_velocity

``offset_us`` can be **auto-calibrated per leader modem** (same idea as the
beacon surface unit): while this stick has a GPS fix and the leader's broadcast
carries a position, each sample solves
``offset = delta_us - true_range / c * 1e6``, folds it into a running median,
and locks after ``calib_min_samples``. Until then (or if auto-cal is off) the
configured ``owtt.offset_us`` is used.

True range is **modem-to-modem**: the leader broadcast already carries the
leader modem's lat/lon (``owtt_leader_node`` reads it from tf). This node reads
its own modem's lat/lon the same way, with smarc_georef_cpp's ``GeorefUtils`` on
``<robot_name>/modem_link``, so auto-cal matches the acoustic path rather than
antenna-to-modem. ``robot_name`` is a parameter; the launch also uses it as the
namespace.

``sound_velocity`` is ``owtt.default_sound_velocity`` (1500 m/s) until a
``std_msgs/Float64`` arrives on ``smarc/sound_velocity``. The first broadcast
from a modem opens publishers under this node's namespace (so two followers on
one computer do not collide)::

    owtt/m<modem_id>/latlon
    owtt/m<modem_id>/range

e.g. modem ``067`` in namespace ``lolo`` becomes ``/lolo/owtt/m067/range``.
The ``m`` keeps the token from starting with a digit, which ROS rejects.
A modem that has not been heard yet has no topics.
"""


from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from geographic_msgs.msg import GeoPoint
from sensor_msgs.msg import NavSatFix
from smarc_georef_cpp import GeorefUtils
from std_msgs.msg import Float32, Float64

from serial_ping_interfaces.msg import Links
from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.modem_position import modem_latlon
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode
from serial_ping_pkg.tuper_owtt.owtt_follower import IgnorePpsPhase, OwttFollower


# Seconds between re-sends of a $ZIGNOREPPSAFTER command whose ack is missing.
_IGNORE_PPS_ACK_RETRY_S = 2.0


class OwttFollowerNode(WireSafeSerialNode):
    """Leader broadcasts and #I deltas in, each leader's position and range out."""

    def __init__(self) -> None:
        super().__init__('owtt_follower_node')

        config = load_yaml_config('serial_ping_pkg', 'tuper_owtt/tuper_owtt_config.yaml')
        owtt_cfg = config.get('owtt', {})
        follower_cfg = config.get('follower', {})
        teensy_cfg = config.get('teensy', {})

        # --- OWTT parameters ---
        self.declare_parameter('owtt.delta_prefix', owtt_cfg.get('delta_prefix', '#I'))
        self.declare_parameter('owtt.offset_us', owtt_cfg.get('offset_us', 0.0))
        self.declare_parameter('owtt.default_sound_velocity', owtt_cfg.get('default_sound_velocity', 1500.0))
        # Physical validity gate: acoustic ranges are strictly positive and
        # bounded by modem reach. Anything outside is a timing transient or
        # an RxS/decode mispair on the Teensy — drop it. Default matches the
        # firmware's 3 s TOF ceiling at nominal 1500 m/s sound speed.
        self.declare_parameter('owtt.max_range_m', owtt_cfg.get('max_range_m', 4500.0))
        # Auto-calibrate offset_us per leader modem from modem-modem GPS truth:
        # offset = delta_us - range / c * 1e6. Locks after min_samples.
        self.declare_parameter('owtt.auto_calibrate', owtt_cfg.get('auto_calibrate', True))
        self.declare_parameter('owtt.calib_min_samples', owtt_cfg.get('calib_min_samples', 5))

        # Modem ids must tolerate however ros2 launch coerced the override
        # (str '069', int 69, or float 69.0). Declare them dynamically typed and
        # normalise on read; see teensy_interface.normalize_modem_id.
        id_desc = ParameterDescriptor(dynamic_typing=True)

        # --- Follower parameters ---
        # robot_name is the tf prefix of this vehicle's links.
        self.declare_parameter('robot_name', '')
        self.declare_parameter('follower.leader_gps_msg_type', follower_cfg.get('leader_gps_msg_type', 'GeoPoint'))

        # --- Teensy / mode parameters ---
        self.declare_parameter('teensy.own_modem_id', teensy_cfg.get('own_modem_id', '101'), id_desc)
        self.declare_parameter('teensy.command_terminator', teensy_cfg.get('command_terminator', '\r\n'))
        self.declare_parameter('teensy.mode', teensy_cfg.get('mode', 'receiver'))
        # Holdover experiment: seconds after arming ($ZIGNOREPPSAFTER=N) before
        # the Teensy stops accepting PPS and free-runs on the OCXO.
        # 0 = never (normal sticks). On start we send =0 (ack) then =N (ack)
        # so a driver restart restarts the countdown from *now*.
        self.declare_parameter('teensy.ignore_pps_after_s', teensy_cfg.get('ignore_pps_after_s', 0))
        self._ignore_pps_retry_timer = None

        self.delta_prefix = self.get_parameter('owtt.delta_prefix').get_parameter_value().string_value
        self.auto_calibrate = self.get_parameter('owtt.auto_calibrate').get_parameter_value().bool_value
        self.default_sound_velocity = self.get_parameter('owtt.default_sound_velocity').get_parameter_value().double_value
        self.leader_gps_msg_type = self.get_parameter('follower.leader_gps_msg_type').get_parameter_value().string_value
        self.own_modem_id = ti.normalize_modem_id(self.get_parameter('teensy.own_modem_id').value)
        self.command_terminator = self.get_parameter('teensy.command_terminator').get_parameter_value().string_value
        self.mode = self.get_parameter('teensy.mode').get_parameter_value().string_value.lower()

        self.follower = OwttFollower(
            own_modem_id=self.own_modem_id,
            max_range_m=self.get_parameter('owtt.max_range_m').get_parameter_value().double_value,
            auto_calibrate=self.auto_calibrate,
            # Per-leader offset: owtt.offset_us until GPS truth has given
            # calib_min_samples true ranges for that leader's modem.
            offset_calibrator=OffsetCalibrator(
                configured_offset_us=self.get_parameter('owtt.offset_us').get_parameter_value().double_value,
                min_samples=self.get_parameter('owtt.calib_min_samples').get_parameter_value().integer_value,
            ),
            # Falls back to the default until a sound velocity sample arrives.
            sound_velocity=self.default_sound_velocity,
            ignore_pps_after_s=self.get_parameter('teensy.ignore_pps_after_s').get_parameter_value().integer_value,
            logger=self.get_logger(),
        )

        # Only auto-cal reads the own modem position, so only auto-cal needs
        # robot_name. Checked before touching the Teensy so a bad launch fails
        # without leaving it half-configured.
        robot_name = self.get_parameter('robot_name').get_parameter_value().string_value
        uses_tf = self.auto_calibrate and self.mode != 'wire'
        if uses_tf and not robot_name:
            raise ValueError(
                "owtt_follower_node: robot_name is empty, so there is no "
                f"'<robot_name>/{Links.MODEM_LINK}' frame. Launch it with "
                "robot_name:=<vehicle>, or auto_calibrate:=false.")
        self.modem_frame = f'{robot_name}/{Links.MODEM_LINK}'
        self.georef: GeorefUtils | None = GeorefUtils(node=self) if uses_tf else None

        # Lines other than config ACKs are ignored until fully initialised
        # (guards against an inbound broadcast racing robots/state setup).
        self._ready = False

        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        # Everything comes on the one frames topic, text lines included, so an
        # #I arrives after the #B it follows on the wire (see _on_serial_frame).
        self.connect_driver(on_frame=self._on_serial_frame, wait_timeout=5.0)

        # Always leave the Teensy as a tame wire when this process exits.
        self.install_shutdown_guard()

        # Wire mode: configure the Teensy as a transparent passthrough and stay idle.
        if self.mode == 'wire':
            self.send_command(ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
            self.get_logger().warn("Started in WIRE mode: Teensy is transparent, follower is passive.")
            return

        # Put the Teensy into receiver mode; retry until #Y,OK confirms apply.
        self.arm_config_retry(
            ti.build_config_command(ti.TeensyMode.RECEIVER, self.own_modem_id))

        # Holdover experiment (stick 4): clear any prior deadline, then arm N s
        # from *now*. Requires firmware that treats N as time-since-command
        # (not Teensy boot). $Z is accepted while $Y is still pending.
        self._arm_ignore_pps_experiment()

        # Resolve leader GPS message type.
        self.LeaderMsgType = self._resolve_gps_type(self.leader_gps_msg_type)

        # modem_id -> (position, range) publishers, opened the first time that
        # leader has something to publish. Topics are owtt/m<modem_id>/...
        # under this node's namespace.
        self._leader_pubs: dict[str, tuple] = {}

        sound_velocity_sub = self.create_subscription(
            Float64, PackageTopics.SOUND_VELOCITY_TOPIC, self.sound_velocity_callback, 10)
        self.get_logger().info(
            f"Subscribed to sound velocity on {sound_velocity_sub.topic_name}.")
        if self.georef is not None:
            self.get_logger().info(f"Auto-cal: own modem position from tf frame {self.modem_frame}")

        self._ready = True
        cal_msg = (
            f"auto-cal ON (lock after {self.follower.offset_calibrator.min_samples} samples/leader)"
            if self.auto_calibrate else "auto-cal OFF (fixed offset_us)"
        )
        self.get_logger().info(
            f"OWTT follower initialised (receiver mode); leaders are opened "
            f"as owtt/m<modem_id>/ when heard; {cal_msg}, "
            f"configured offset_us={self.follower.offset_calibrator.configured_offset_us:.0f}.")

    # ------------------------------------------------------------------ helpers

    def _resolve_gps_type(self, name: str) -> type[GeoPoint] | type[NavSatFix]:
        if name == 'GeoPoint':
            return GeoPoint
        if name == 'NavSatFix':
            return NavSatFix
        raise ValueError(f"Unsupported leader_gps_msg_type: {name}")

    def destroy_node(self) -> None:
        """Stop GeorefUtils' tf thread now rather than at garbage collection."""
        if self.georef is not None:
            self.georef.shutdown()
        super().destroy_node()

    # ------------------------------------------------------------------ runtime

    def _on_serial_frame(self, data: bytes, stamp: Time) -> None:
        """Every serial record in wire order: ``#B``/``#U`` as bytes, the rest as text.

        An ``#I`` pairs with the last broadcast heard, so both must come on the
        driver's one frames topic. On the text topic an ``#I`` could overtake
        the ``#B`` sent just before it, since two topics keep no order.
        """
        del stamp
        if data.startswith(b'#B') or data.startswith(b'#U'):
            if getattr(self, '_ready', False):
                self.handle_broadcast_frame(data)
            return
        # The driver's own decoding of a text line.
        self._on_serial_line(data.decode('utf-8', 'replace'))

    def _on_serial_line(self, line: str) -> None:
        line = line.strip()
        if not line:
            return
        # Config ACKs must be handled even before _ready (fast #Y,OK during init).
        if self.handle_config_line(line):
            return
        if self.follower.is_holdover_ack(line):
            command = self.follower.on_holdover_ack(line)
            if command is not None:
                self.send_command(command)
            if self.follower.holdover_phase is IgnorePpsPhase.DONE:
                self._stop_ignore_pps_retry()
            return
        if not getattr(self, '_ready', False):
            return
        self.handle_line(line)

    def _arm_ignore_pps_experiment(self) -> None:
        """Send the first $ZIGNOREPPSAFTER command and re-send it until acked."""
        command = self.follower.start_holdover()
        if command is None:
            return
        self.send_command(command)
        self._stop_ignore_pps_retry()
        self._ignore_pps_retry_timer = self.create_timer(_IGNORE_PPS_ACK_RETRY_S, self._retry_ignore_pps)

    def _retry_ignore_pps(self) -> None:
        command = self.follower.holdover_retry()
        if command is not None:
            self.send_command(command)

    def _stop_ignore_pps_retry(self) -> None:
        if self._ignore_pps_retry_timer is not None:
            self._ignore_pps_retry_timer.cancel()
            self.destroy_timer(self._ignore_pps_retry_timer)
            self._ignore_pps_retry_timer = None

    def handle_broadcast_frame(self, frame: bytes) -> None:
        """A leader broadcast: publish its position, unless the follower holds it back."""
        position = self.follower.on_broadcast(frame)
        if position is None:
            return
        modem_id, lat, lon = position
        msg = self.LeaderMsgType()
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = 0.0
        self._publishers_for(modem_id)[0].publish(msg)

    def handle_line(self, line: str) -> None:
        # Leader position broadcast is handled on on_frame (handle_broadcast_frame).
        # Absolute #I TOF -> range, paired with the most recent broadcast.
        delta_us = ti.parse_owtt_delta(line, self.delta_prefix)
        if delta_us is not None:
            ranged = self.follower.on_delta(delta_us, self._own_modem_latlon)
            if ranged is not None:
                modem_id, range_m = ranged
                self._publishers_for(modem_id)[1].publish(Float32(data=range_m))
            return
        # Anything else (e.g. classic Succorfish responses) is just logged.
        self.get_logger().debug(f"<- Teensy (unhandled): {line}")

    def _own_modem_latlon(self) -> tuple[float, float] | None:
        """This vehicle's modem (lat, lon) from tf, or None (warned) until tf has it."""
        return modem_latlon(self.georef, self.modem_frame, self.get_logger(), 'skipping this auto-cal sample')

    def _publishers_for(self, modem_id: str) -> tuple:
        """(position, range) publishers for a leader, opened the first time it is heard."""
        pubs = self._leader_pubs.get(modem_id)
        if pubs is None:
            # 'm' prefix in the template: a ROS topic token cannot start with a digit.
            pubs = (
                self.create_publisher(
                    self.LeaderMsgType, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id=modem_id), 10),
                self.create_publisher(
                    Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id=modem_id), 10),
            )
            self._leader_pubs[modem_id] = pubs
            self.get_logger().info(f"Leader {modem_id} heard -> {pubs[0].topic_name}, {pubs[1].topic_name}")
        return pubs

    def sound_velocity_callback(self, msg: Float64) -> None:
        self.follower.sound_velocity = float(msg.data)


def main(args: list[str] | None = None) -> None:
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(OwttFollowerNode, args=args, before_shutdown=OwttFollowerNode.to_wire_mode)


if __name__ == '__main__':
    main()
