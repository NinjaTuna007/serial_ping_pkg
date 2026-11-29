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


from rcl_interfaces.msg import ParameterDescriptor
from geographic_msgs.msg import GeoPoint
from sensor_msgs.msg import NavSatFix
from smarc_georef_cpp import GeorefUtils
from std_msgs.msg import Float32, Float64

from serial_ping_interfaces.msg import Links
from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.common.geo import geodesic_m
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator, OffsetSource
from serial_ping_pkg.utils import load_yaml_config
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.modem_position import modem_latlon
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode


class OwttFollowerNode(WireSafeSerialNode):
    # A leader whose decoded GPS repeats byte-for-byte this many times in a row
    # is treated as frozen/stale (e.g. its bringup died and the Teensy keeps
    # re-broadcasting the last stored fix). We then drop BOTH its position and
    # range until it moves again, because a frozen position fused with a live,
    # changing range diverges downstream filters.
    FROZEN_REPEAT_LIMIT = 3

    def __init__(self):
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
        self.IGNORE_PPS_ACK_RETRY_S = 2.0
        self._ignore_pps_phase = 'idle'  # idle | clear | arm | done
        self._ignore_pps_retry_timer = None

        self.delta_prefix = self.get_parameter('owtt.delta_prefix').get_parameter_value().string_value
        self.max_range_m = self.get_parameter('owtt.max_range_m').get_parameter_value().double_value
        self.auto_calibrate = self.get_parameter('owtt.auto_calibrate').get_parameter_value().bool_value
        # Per-leader offset: owtt.offset_us until GPS truth has given
        # calib_min_samples true ranges for that leader's modem.
        self.offset_calibrator = OffsetCalibrator(
            configured_offset_us=self.get_parameter('owtt.offset_us').get_parameter_value().double_value,
            min_samples=self.get_parameter('owtt.calib_min_samples').get_parameter_value().integer_value,
        )
        self.default_sound_velocity = self.get_parameter('owtt.default_sound_velocity').get_parameter_value().double_value
        self.leader_gps_msg_type = self.get_parameter('follower.leader_gps_msg_type').get_parameter_value().string_value
        self.own_modem_id = ti.normalize_modem_id(self.get_parameter('teensy.own_modem_id').value)
        self.command_terminator = self.get_parameter('teensy.command_terminator').get_parameter_value().string_value
        self.mode = self.get_parameter('teensy.mode').get_parameter_value().string_value.lower()
        self.ignore_pps_after_s = self.get_parameter('teensy.ignore_pps_after_s').get_parameter_value().integer_value

        # Latest sound velocity (falls back to default until a sample arrives).
        self.sound_velocity = self.default_sound_velocity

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
        self.connect_driver(
            on_line=self._on_serial_line,
            on_frame=self._on_serial_frame,
            wait_timeout=5.0)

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

        # modem_id -> publishers. Filled on the first broadcast from that modem.
        # Topics are owtt/m<modem_id>/... under this node's namespace.
        self.robots = {}

        # Pairing state: the delta line refers to the most recent broadcast.
        self.pending_modem_id = None

        sound_velocity_sub = self.create_subscription(
            Float64, PackageTopics.SOUND_VELOCITY_TOPIC, self.sound_velocity_callback, 10)
        self.get_logger().info(
            f"Subscribed to sound velocity on {sound_velocity_sub.topic_name}.")
        if self.georef is not None:
            self.get_logger().info(f"Auto-cal: own modem position from tf frame {self.modem_frame}")

        self._ready = True
        cal_msg = (
            f"auto-cal ON (lock after {self.offset_calibrator.min_samples} samples/leader)"
            if self.auto_calibrate else "auto-cal OFF (fixed offset_us)"
        )
        self.get_logger().info(
            f"OWTT follower initialised (receiver mode); leaders are opened "
            f"as owtt/m<modem_id>/ when heard; {cal_msg}, "
            f"configured offset_us={self.offset_calibrator.configured_offset_us:.0f}.")

    # ------------------------------------------------------------------ helpers

    def _resolve_gps_type(self, name):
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

    def _resolve_offset(
        self,
        modem_id: str,
        delta_us: int,
        leader_pos: tuple[float, float] | None,
    ) -> tuple[float, OffsetSource]:
        """Feed this delta to the calibrator if both modem positions are known, then return its offset.

        The true range is horizontal modem to modem: both ends are surface
        robots, so there is no depth term.
        """
        c = self.sound_velocity
        _, source = self.offset_calibrator.offset_for(modem_id)
        # Ask tf only when the sample can be used: a locked pair takes no more.
        wants_sample = (self.auto_calibrate and leader_pos is not None and c > 0.0
                        and source is not OffsetSource.AUTO_LOCKED)
        own_modem = (modem_latlon(self.georef, self.modem_frame, self.get_logger(),
                                  'skipping this auto-cal sample')
                     if wants_sample else None)
        if own_modem is not None:
            slant = geodesic_m(*own_modem, *leader_pos)
            cal = self.offset_calibrator
            locked_now = cal.add_sample(modem_id, delta_us, slant, c)
            offset_us, _ = cal.offset_for(modem_id)
            count = cal.sample_count(modem_id)
            name = self.robots.get(modem_id, {}).get('name', modem_id)
            if locked_now:
                self.get_logger().info(
                    f"Auto-calibrated offset for pair (self {self.own_modem_id} "
                    f"<-> {name}/{modem_id}): {offset_us:.0f} us from "
                    f"{count} modem-modem GPS-truth samples "
                    f"(configured was {cal.configured_offset_us:.0f} us). Locked.")
            elif count < cal.min_samples:
                self.get_logger().info(
                    f"Calibrating offset for {name}/{modem_id}: "
                    f"{count}/{cal.min_samples} samples, "
                    f"provisional {offset_us:.0f} us "
                    f"(true modem range {slant:.1f} m).", throttle_duration_sec=2.0)
        return self.offset_calibrator.offset_for(modem_id)

    # ------------------------------------------------------------------ runtime

    def _on_serial_frame(self, data, stamp):
        """``#B``/``#U`` frames, including binary payloads, arrive here."""
        del stamp
        if not data.startswith(b'#B') and not data.startswith(b'#U'):
            return
        if not getattr(self, '_ready', False):
            return
        self.handle_broadcast_frame(data)

    def _on_serial_line(self, line):
        line = line.strip()
        if not line:
            return
        if line.startswith('#B') or line.startswith('#U'):
            return
        # Config ACKs must be handled even before _ready (fast #Y,OK during init).
        if self.handle_config_line(line):
            return
        if self._handle_ignore_pps_ack(line):
            return
        if not getattr(self, '_ready', False):
            return
        self.handle_line(line)

    def _arm_ignore_pps_experiment(self):
        """Send $ZIGNOREPPSAFTER=0, wait for ack, then =N and wait for ack."""
        if self.ignore_pps_after_s <= 0:
            self._ignore_pps_phase = 'idle'
            return
        self._ignore_pps_phase = 'clear'
        self.send_command('$ZIGNOREPPSAFTER=0')
        self.get_logger().warn(
            f"Holdover experiment: clearing PPS-ignore, then arming "
            f"{self.ignore_pps_after_s} s from now (OCXO free-run after that).")
        if self._ignore_pps_retry_timer is not None:
            self._ignore_pps_retry_timer.cancel()
            self.destroy_timer(self._ignore_pps_retry_timer)
        self._ignore_pps_retry_timer = self.create_timer(
            self.IGNORE_PPS_ACK_RETRY_S, self._retry_ignore_pps_if_needed)

    def _retry_ignore_pps_if_needed(self):
        if self._ignore_pps_phase == 'clear':
            self.get_logger().warn("No #IGNOREPPSAFTER,0 yet; retrying clear.")
            self.send_command('$ZIGNOREPPSAFTER=0')
        elif self._ignore_pps_phase == 'arm':
            cmd = f'$ZIGNOREPPSAFTER={self.ignore_pps_after_s}'
            self.get_logger().warn(
                f"No #IGNOREPPSAFTER,{self.ignore_pps_after_s} yet; retrying arm.")
            self.send_command(cmd)

    def _handle_ignore_pps_ack(self, line):
        """Advance clear→arm→done on ``#IGNOREPPSAFTER,<n>``. Returns True if handled."""
        if not line.startswith('#IGNOREPPSAFTER,'):
            return False
        payload = line.split(',', 1)[1].strip()
        if payload == 'ERROR' or self.ignore_pps_after_s <= 0:
            self.get_logger().warn(f"Ignore-PPS ACK unexpected: {line}")
            return True
        try:
            value = int(payload)
        except ValueError:
            self.get_logger().warn(f"Ignore-PPS ACK parse failed: {line}")
            return True

        if self._ignore_pps_phase == 'clear' and value == 0:
            self._ignore_pps_phase = 'arm'
            self.get_logger().info("PPS-ignore cleared (#IGNOREPPSAFTER,0); arming countdown.")
            self.send_command(f'$ZIGNOREPPSAFTER={self.ignore_pps_after_s}')
            return True

        if self._ignore_pps_phase == 'arm' and value == self.ignore_pps_after_s:
            self._ignore_pps_phase = 'done'
            if self._ignore_pps_retry_timer is not None:
                self._ignore_pps_retry_timer.cancel()
                self.destroy_timer(self._ignore_pps_retry_timer)
                self._ignore_pps_retry_timer = None
            self.get_logger().warn(
                f"Holdover armed: Teensy will ignore PPS in "
                f"{self.ignore_pps_after_s} s from now.")
            return True

        self.get_logger().info(f"Ignore-PPS status: {line}")
        return True

    def handle_broadcast_frame(self, frame):
        """Pair ranging with any #B/#U; publish lat/lon for ASCII or DCCL Pose."""
        parsed = ti.parse_broadcast_payload(frame)
        if parsed is None:
            return
        modem_id, app = parsed
        self.pending_modem_id = modem_id
        gps = ti.parse_broadcast_position(frame)
        if gps is not None:
            _, lat, lon = gps
            self.publish_position(modem_id, lat, lon)
            return
        preview = app if isinstance(app, str) else bytes(app)[:24]
        why = ti._POSE_DECODE_ERROR or 'not Pose'
        self.get_logger().warn(
            f"No Pose in broadcast from {modem_id} ({preview!r}): {why}",
            throttle_duration_sec=5.0)

    def handle_line(self, line):
        # Leader position broadcast is handled on on_frame (handle_broadcast_frame).

        # Absolute #I TOF -> range, paired with the most recent broadcast.
        delta_us = ti.parse_owtt_delta(line, self.delta_prefix)
        if delta_us is not None:
            self.publish_range(delta_us)
            return

        # Anything else (e.g. classic Succorfish responses) is just logged.
        self.get_logger().debug(f"<- Teensy (unhandled): {line}")

    def _ensure_leader(self, modem_id):
        """Create position and range publishers the first time this modem is heard."""
        modem_id = ti.normalize_modem_id(modem_id)
        robot = self.robots.get(modem_id)
        if robot is not None:
            return robot
        # Relative topics inherit the launch namespace, so two followers on
        # one computer do not share a graph.
        # 'm' prefix in the template: a ROS topic token cannot start with a digit.
        robot = {
            'name': modem_id,
            'pos_pub': self.create_publisher(
                self.LeaderMsgType,
                PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id=modem_id),
                10),
            'dist_pub': self.create_publisher(
                Float32,
                PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id=modem_id),
                10),
            'last_pos': None,
            'identical_count': 0,
            'stale': False,
            'stale_warned': False,
        }
        self.robots[modem_id] = robot
        self.get_logger().info(
            f"Leader {modem_id} heard -> {robot['pos_pub'].topic_name}, "
            f"{robot['dist_pub'].topic_name}")
        return robot

    def publish_position(self, modem_id, lat, lon):
        robot = self._ensure_leader(modem_id)

        # Frozen-position guard: count byte-for-byte repeats of this leader's GPS.
        pos = (lat, lon)
        if pos == robot['last_pos']:
            robot['identical_count'] += 1
        else:
            if robot['stale']:
                self.get_logger().info(
                    f"[{robot['name']}] position updating again; resuming position + range.")
            robot['identical_count'] = 1
            robot['stale'] = False
            robot['stale_warned'] = False
        robot['last_pos'] = pos

        if robot['identical_count'] >= self.FROZEN_REPEAT_LIMIT:
            robot['stale'] = True

        if robot['stale']:
            if not robot['stale_warned']:
                self.get_logger().warn(
                    f"[{robot['name']}] GPS position frozen (identical for "
                    f"{robot['identical_count']} broadcasts: lat={lat}, lon={lon}); "
                    f"suppressing position AND range until it changes "
                    f"(leader bringup / GPS feed likely died).")
                robot['stale_warned'] = True
            return

        msg = self.LeaderMsgType()
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = 0.0
        robot['pos_pub'].publish(msg)
        self.get_logger().info(f"[{robot['name']}] position lat={lat}, lon={lon}")

    def publish_range(self, delta_us):
        if self.pending_modem_id is None:
            self.get_logger().warn("Got OWTT delta with no preceding broadcast, ignoring.")
            return
        modem_id = self.pending_modem_id
        robot = self._ensure_leader(modem_id)
        if robot['stale']:
            self.get_logger().debug(
                f"[{robot['name']}] range suppressed: leader position is frozen/stale.")
            return
        offset_us, offset_src = self._resolve_offset(
            modem_id, delta_us, robot.get('last_pos'))
        rng = ti.delta_to_range_m(delta_us, offset_us, self.sound_velocity)
        if not (0.0 < rng <= self.max_range_m):
            self.get_logger().warn(
                f"[{robot['name']}] dropping unphysical range {rng:.3f} m "
                f"(delta={delta_us} us, offset={offset_us:.0f} us [{offset_src.value}]) "
                f"— timing transient on TX or RX stick.")
            return
        msg = Float32()
        msg.data = float(rng)
        robot['dist_pub'].publish(msg)
        self.get_logger().info(
            f"[{robot['name']}] delta={delta_us} us, offset={offset_us:.0f} us "
            f"({offset_src.value}), c={self.sound_velocity} m/s -> range={rng:.3f} m")

    def sound_velocity_callback(self, msg):
        self.sound_velocity = float(msg.data)


def main(args=None):
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(OwttFollowerNode, args=args, before_shutdown=OwttFollowerNode.to_wire_mode)


if __name__ == '__main__':
    main()
