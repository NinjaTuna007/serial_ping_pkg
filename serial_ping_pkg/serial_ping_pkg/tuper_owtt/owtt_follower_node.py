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

``offset_us`` is **one offset for this clock**, the same for every leader,
auto-calibrated against one of two truths (``owtt.calib_truth``). ``ping``
(the default) needs no GPS, tf or odometry. ``owtt.ping_modem_ids`` lists every
follower that sends ``$P``, this one included, the same list on each of them.
Sorted, this modem's index is its turn: one id pings every leader slot, and
several ids take turns so they never share a slot. In its turn it pings the
next known leader whose exchange fits before the next broadcast (``$P<id>``),
and takes that leader's delta at the ping's time less the one-way flight the
NM3 measured (``tuper_owtt.ping_calibration``). Once the offset locks it pings
every seventh of its own turns and logs the drift. ``gps`` is the surface unit's idea: while
this stick has a GPS fix and a leader's broadcast carries a position, each
sample solves ``offset = delta_us - true_range / c * 1e6``. Every far modem's
samples fold into one running median, which locks once its last
``calib_min_samples`` offsets agree within ``calib_max_offset_mad_us``
(100 us, 1.4826 * MAD). A GPS sample counts only while this vehicle's own
horizontal accuracy, from the pose covariance on ``smarc/odom``, is under
``calib_max_hacc_m`` (0.5 m); with no usable accuracy (none, all zero, or an
odometry older than ``offset_calibration.ODOM_MAX_AGE_S``) there is no GPS
sample. The leader's own accuracy is not in its broadcast yet, so only this
end is checked. Until that offset locks (or if auto-cal is off) the configured
``owtt.offset_us`` is used.

True range is **modem-to-modem**, the slant through both depths: the leader
broadcast carries the leader modem's lat/lon (``owtt_leader_node`` reads it from
tf) and its depth when it has one. This node reads its own modem's lat/lon the
same way, with smarc_georef_cpp's ``GeorefUtils`` on ``<robot_name>/modem_link``,
so auto-cal matches the acoustic path rather than antenna-to-modem. A depth that
is not known is 0, at the surface. ``robot_name`` is a parameter; the launch
also uses it as the namespace.

``sound_velocity`` is ``owtt.default_sound_velocity`` (1500 m/s) until a
``std_msgs/Float64`` arrives on ``smarc/sound_velocity``. This node's own
depth (+down) is the latest ``std_msgs/Float32`` on ``smarc/depth``. The
first broadcast from a modem opens publishers under this node's namespace (so
two followers on one computer do not collide)::

    owtt/m<modem_id>/latlon
    owtt/m<modem_id>/range

e.g. modem ``067`` in namespace ``lolo`` becomes ``/lolo/owtt/m067/range``.
The ``m`` keeps the token from starting with a digit, which ROS rejects.
A modem that has not been heard yet has no topics.

The module is past 300 lines because the node's parameters, the Teensy
setup, the per-modem publishers, the auto-cal tf lookups and the ping writes
are all wiring; the timing, pairing, ping and offset logic is already pure, in
``owtt_follower`` and ``ping_calibration``.
"""


from dataclasses import dataclass

from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.timer import Timer
from geographic_msgs.msg import GeoPoint
from nav_msgs.msg import Odometry
from smarc_georef_cpp import GeorefUtils
from rclpy.publisher import Publisher
from std_msgs.msg import Float32, Float64
from succorfish_driver import nm3_frame

from smarc_msgs.msg import Topics
from serial_ping_interfaces.msg import Links
from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.common.broadcast_slot import BroadcastSlot, declare_broadcast_slot
from serial_ping_pkg.common.geo import altitude_from_depth
from serial_ping_pkg.common.node_clock import node_seconds, stamp_seconds
from serial_ping_pkg.common.spin import run_node
from serial_ping_pkg.common.offset_calibration import (
    CalibrationTruth,
    OffsetCalibrator,
    horizontal_accuracy_m,
)
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.modem_position import modem_latlon
from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode
from serial_ping_pkg.tuper_owtt.owtt_follower import IgnorePpsPhase, OwttFollower
from serial_ping_pkg.tuper_owtt.ping_calibration import PingOffsetSampler


# Seconds between re-sends of a $ZIGNOREPPSAFTER command whose ack is missing.
_IGNORE_PPS_ACK_RETRY_S = 2.0


@dataclass(frozen=True)
class _LeaderPublishers:
    """One leader's topics: its position (GeoPoint) and the range to it."""

    position: Publisher
    range: Publisher


class OwttFollowerNode(WireSafeSerialNode):
    """Leader broadcasts and #I deltas in, each leader's position and range out."""

    def __init__(self) -> None:
        super().__init__('owtt_follower_node')

        # Modem ids tolerate ros2 launch coercion (str '069', int 69, float 69.0):
        # dynamically typed, normalised on read.
        id_desc = ParameterDescriptor(dynamic_typing=True)
        self.own_modem_id = ti.normalize_modem_id(
            self.declare_parameter('teensy.own_modem_id', '101', id_desc).value)
        # Physical validity gate: acoustic ranges are strictly positive and
        # bounded by modem reach. Anything outside is a timing transient or
        # an RxS/decode mispair on the Teensy -- drop it. Default matches the
        # firmware's 3 s TOF ceiling at nominal 1500 m/s sound speed.
        max_range_m = self.declare_parameter('owtt.max_range_m', 4500.0).get_parameter_value().double_value
        # Auto-calibrate the one offset_us, against owtt.calib_truth (below).
        self.auto_calibrate = self.declare_parameter('owtt.auto_calibrate', True).get_parameter_value().bool_value
        # Until auto-cal locks. 78076 us is the bench offset: the #I median
        # minus the broadcast's five 31.25 us ticks. 79500 us sat above the
        # delta and the range came out negative.
        offset_us = self.declare_parameter('owtt.offset_us', 78076.0).get_parameter_value().double_value
        # Five so three have to agree. Three locks when two bad brackets match.
        calib_min_samples = self.declare_parameter('owtt.calib_min_samples', 5).get_parameter_value().integer_value
        # Take an auto-cal sample only while this vehicle's own hAcc (m) is under
        # this: a float fix metres off but steady must not lock (HIL 2026-11-30: +8.3 m).
        calib_max_hacc_m = self.declare_parameter(
            'owtt.calib_max_hacc_m', 0.5).get_parameter_value().double_value
        # Lock only once the last calib_min_samples offsets agree within this
        # (us, 1.4826 * MAD); until then the window slides on.
        calib_max_offset_mad_us = self.declare_parameter(
            'owtt.calib_max_offset_mad_us', 100.0).get_parameter_value().double_value
        # Used until a sound velocity sample arrives.
        self.default_sound_velocity = self.declare_parameter(
            'owtt.default_sound_velocity', 1500.0).get_parameter_value().double_value
        # Holdover experiment: seconds after arming ($ZIGNOREPPSAFTER=N) before
        # the Teensy stops accepting PPS and free-runs on the OCXO.
        # 0 = never (normal sticks). On start we send =0 (ack) then =N (ack)
        # so a driver restart restarts the countdown from *now*.
        ignore_pps_after_s = self.declare_parameter('teensy.ignore_pps_after_s', 0).get_parameter_value().integer_value
        self._ignore_pps_retry_timer = None
        # What auto-cal measures the offset against: the NM3 ping (no GPS, tf or
        # odometry) or the two GPS positions, kept for one campaign to compare them.
        truth_word = self.declare_parameter(
            'owtt.calib_truth', CalibrationTruth.PING.value).get_parameter_value().string_value
        try:
            self.calib_truth = CalibrationTruth(truth_word)
        except ValueError:
            raise ValueError(
                f"owtt.calib_truth must be one of {[truth.value for truth in CalibrationTruth]}, "
                f"got '{truth_word}'.") from None

        # robot_name is the tf prefix of this vehicle's links. Only GPS auto-cal
        # reads the own modem position, so only it needs it. Checked before
        # touching the Teensy so a bad launch fails without leaving it half-configured.
        robot_name = self.declare_parameter('robot_name', '').get_parameter_value().string_value
        self.mode = self.declare_teensy_mode(ti.TeensyMode.RECEIVER)
        listens = self.mode is not ti.TeensyMode.WIRE
        uses_tf = self.auto_calibrate and self.calib_truth is CalibrationTruth.GPS and listens
        if uses_tf and not robot_name:
            raise ValueError(
                "owtt_follower_node: robot_name is empty, so there is no "
                f"'<robot_name>/{Links.MODEM_LINK}' frame. Launch it with "
                "robot_name:=<vehicle>, calib_truth:=ping or auto_calibrate:=false.")

        # The leaders' broadcast schedule, and the frame lengths heard on it;
        # None in WIRE mode, where this node sends nothing of its own.
        self._slot: BroadcastSlot | None = declare_broadcast_slot(self) if listens else None
        pings = self.auto_calibrate and self.calib_truth is CalibrationTruth.PING and listens
        ping_ids: tuple[str, ...] = ()
        if pings:
            raw_ids = self.declare_parameter('owtt.ping_modem_ids', '').get_parameter_value().string_value
            ping_ids = tuple(
                ti.normalize_modem_id(part) for part in raw_ids.split(',') if part.strip())
            if not ping_ids:
                raise ValueError(
                    'owtt.ping_modem_ids is empty. Pass the modem ids of the followers that '
                    'send $P, this one included, the same list on every follower.')
        # The $P waiting for its quiet time; one at a time, as the modem tracks one ping.
        self._ping_timer: Timer | None = None

        self.follower = OwttFollower(
            own_modem_id=self.own_modem_id,
            max_range_m=max_range_m,
            auto_calibrate=self.auto_calibrate,
            offset_calibrator=OffsetCalibrator(
                configured_offset_us=offset_us,
                min_samples=calib_min_samples,
                # No position goes into a ping sample, so it has no hAcc gate.
                max_hacc_m=calib_max_hacc_m if self.calib_truth is CalibrationTruth.GPS else None,
                max_offset_mad_us=calib_max_offset_mad_us,
            ),
            sound_velocity=self.default_sound_velocity,
            ignore_pps_after_s=ignore_pps_after_s,
            logger=self.get_logger(),
            ping_sampler=PingOffsetSampler(
                self._slot, self.own_modem_id, ping_ids, self.get_logger()) if pings else None,
        )
        self.modem_frame = f'{robot_name}/{Links.MODEM_LINK}'
        self.georef: GeorefUtils | None = GeorefUtils(node=self) if uses_tf else None

        # Lines other than config ACKs are ignored until fully initialised
        # (guards against an inbound broadcast racing robots/state setup).
        self._ready = False

        # Connect to the modem/Teensy via succorfish_driver (no direct serial).
        # Everything comes on the one frames topic, text lines included, so an
        # #I arrives after the #B it follows on the wire (see _on_serial_frame).
        self.connect_driver(on_frame=self._on_serial_frame, wait_timeout=5.0)

        # Wire mode: configure the Teensy as a transparent passthrough and stay idle.
        if self.mode is ti.TeensyMode.WIRE:
            self.send_command(ti.build_config_command(ti.TeensyMode.WIRE, self.own_modem_id))
            self.get_logger().warning("Started in WIRE mode: Teensy is transparent, follower is passive.")
            return

        # Put the Teensy into receiver mode; retry until #Y,OK confirms apply,
        # out of the leaders' broadcasts (bringup passes the combined interval).
        self.arm_config_retry(
            ti.build_config_command(ti.TeensyMode.RECEIVER, self.own_modem_id), self._slot)

        # Holdover experiment (stick 4): clear any prior deadline, then arm N s
        # from *now*. Requires firmware that treats N as time-since-command
        # (not Teensy boot). $Z is accepted while $Y is still pending.
        self._arm_ignore_pps_experiment()

        # modem_id -> its publishers, opened the first time that leader has
        # something to publish. Topics are owtt/m<modem_id>/... under this
        # node's namespace.
        self._leader_pubs: dict[str, _LeaderPublishers] = {}

        sound_velocity_sub = self.create_subscription(
            Float64, PackageTopics.SOUND_VELOCITY_TOPIC, self.sound_velocity_callback, 10)
        self.get_logger().info(
            f"Subscribed to sound velocity on {sound_velocity_sub.topic_name}.")
        # GPS auto-cal only. A submerged follower (LoLo) ranges through the water
        # to the leader, so the slant range needs its depth: None until the depth
        # topic publishes (a stick never does, and is at the surface). The hAcc
        # gate reads the pose covariance of this vehicle's odometry as the
        # accuracy of the tf position it ranges from: on a stick the u-blox fix;
        # on LoLo the INS, whose covariance is all zero for now, so with
        # calib_truth:=gps LoLo stays on the configured offset.
        self._own_depth_m: float | None = None
        self._own_odom: Odometry | None = None
        if self.georef is not None:
            depth_sub = self.create_subscription(
                Float32, Topics.DEPTH_TOPIC, self.depth_callback, 10)
            self.get_logger().info(f"Own depth for auto-cal from {depth_sub.topic_name} when it publishes")
            odom_sub = self.create_subscription(Odometry, Topics.ODOM_TOPIC, self.store_odom, 10)
            self.get_logger().info(
                f"Auto-cal: own modem position from tf frame {self.modem_frame}, its accuracy "
                f"from {odom_sub.topic_name} (hAcc under {calib_max_hacc_m} m).")

        self._ready = True
        if not self.auto_calibrate:
            cal_msg = "auto-cal OFF (fixed offset_us)"
        else:
            samples = ("ping samples on this follower's turns" if pings
                       else f"GPS samples while own hAcc <= {calib_max_hacc_m} m")
            cal_msg = (f"auto-cal ON ({samples}; lock once the last {calib_min_samples} "
                       f"offsets agree within {calib_max_offset_mad_us:.0f} us)")
        self.get_logger().info(
            f"OWTT follower initialised (receiver mode); leaders are opened "
            f"as owtt/m<modem_id>/ when heard; {cal_msg}, "
            f"configured offset_us={self.follower.offset_calibrator.configured_offset_us:.0f}.")

    # ------------------------------------------------------------------ helpers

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
        if data.startswith(b'#B') or data.startswith(b'#U'):
            # Only stores the length and the time; the next $Y retry reads them.
            if self._slot is not None:
                self._slot.note_leader_frame(data, node_seconds(self))
            if self._ready:
                self.publish_leader_position(data)
            return
        # The driver's own decoding of a text line. Its stamp is when the driver
        # read it, on the ROS clock: the ping truth times #I and #R from it.
        self._on_serial_line(data.decode('utf-8', 'replace'), stamp_seconds(stamp))

    def _on_serial_line(self, line: str, stamp_s: float) -> None:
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
        if not self._ready:
            return
        sampler = self.follower.ping_sampler
        if sampler is not None:
            # The exchange runs from the modem's $P echo. The write can be a
            # second earlier when the line waits in the sim's ROS link.
            if line.startswith('$P'):
                sampler.note_sent(stamp_s, echo=line)
            if line == nm3_frame.PING_TIMEOUT_LINE:
                self.get_logger().info(f"<- Teensy: {line}")
                sampler.on_ping_timeout()
                return
            reply = nm3_frame.parse(line)
            if reply is not None and reply.kind is nm3_frame.Nm3FrameKind.RANGE:
                self.get_logger().info(f"<- Teensy: {line}")
                sampler.on_range_reply(reply, stamp_s)
                return
        if line.startswith('#E,'):
            self.get_logger().info(f"<- Teensy: {line}")
        self.range_from_owtt_delta(line, stamp_s)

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

    def publish_leader_position(self, frame: bytes) -> None:
        """A leader broadcast: publish its position, unless the follower holds it back."""
        position = self.follower.on_broadcast(frame)
        if position is None:
            return
        modem_id, leader = position
        msg = GeoPoint()
        msg.latitude = leader.lat
        msg.longitude = leader.lon
        # A leader that sent no depth is a surface vehicle (or has no depth sensor): 0.
        msg.altitude = altitude_from_depth(leader.depth)
        self._publishers_for(modem_id).position.publish(msg)

    def range_from_owtt_delta(self, line: str, stamp_s: float) -> None:
        """An ``#I`` line read at ``stamp_s``: publish the range to the leader heard last.

        On our slot, ping the next known leader whose exchange fits, even when
        this range was held back. Anything else is logged.
        """
        # Leader position broadcasts come as frames (publish_leader_position).
        delta_us = ti.parse_owtt_delta(line)
        if delta_us is not None:
            odom = self._own_odom
            own_hacc_m = None
            if odom is not None:
                # Age on the node clock, from the stamp: when the fix was taken, not when it arrived.
                odom_age_s = node_seconds(self) - stamp_seconds(odom.header.stamp)
                own_hacc_m = horizontal_accuracy_m(odom.pose.covariance, odom_age_s)
            ranged = self.follower.on_delta(
                delta_us, stamp_s, self._own_modem_latlon, self._own_depth_m, own_hacc_m)
            if ranged is not None:
                modem_id, range_m = ranged
                self._publishers_for(modem_id).range.publish(Float32(data=range_m))
            self._ping_in_our_turn()
            return
        # Anything else (e.g. classic Succorfish responses) is just logged.
        self.get_logger().debug(f"<- Teensy (unhandled): {line}")

    def _ping_in_our_turn(self) -> None:
        """On our slot, ping the next known leader whose exchange fits.

        Not before ``#Y,OK``: the Teensy answers ``#E,Y,BUSY`` to a line sent
        while a ``$Y`` is pending. ``DriverClient.write``, not ``SendCommand``:
        a service call would hold the driver's TX for the whole wait.
        """
        if not self.config_confirmed:
            return
        now_s = node_seconds(self)
        ping = self.follower.ping_command(now_s)
        if ping is None:
            return
        command, send_s = ping
        if send_s <= now_s:
            self.follower.ping_sampler.note_sent(now_s)
            self.send_command(command)
            return
        self._ping_timer = self.create_timer(send_s - now_s, lambda: self._send_ping(command))

    def _send_ping(self, command: str) -> None:
        """The ping's quiet time has come: send it once."""
        if self._ping_timer is not None:
            self._ping_timer.cancel()
            self.destroy_timer(self._ping_timer)
            self._ping_timer = None
        sampler = self.follower.ping_sampler
        if sampler is not None:
            sampler.note_sent(node_seconds(self))
        self.send_command(command)

    def _own_modem_latlon(self) -> tuple[float, float] | None:
        """This vehicle's modem (lat, lon) from tf, or None (warned) until tf has it."""
        return modem_latlon(self.georef, self.modem_frame, self.get_logger(), 'skipping this auto-cal sample')

    def _publishers_for(self, modem_id: str) -> _LeaderPublishers:
        """A leader's publishers, opened the first time it is heard."""
        pubs = self._leader_pubs.get(modem_id)
        if pubs is None:
            # 'm' prefix in the template: a ROS topic token cannot start with a digit.
            pubs = _LeaderPublishers(
                position=self.create_publisher(
                    GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id=modem_id), 10),
                range=self.create_publisher(
                    Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id=modem_id), 10),
            )
            self._leader_pubs[modem_id] = pubs
            self.get_logger().info(
                f"Leader {modem_id} heard -> {pubs.position.topic_name}, {pubs.range.topic_name}")
        return pubs

    def sound_velocity_callback(self, msg: Float64) -> None:
        self.follower.sound_velocity = float(msg.data)

    def depth_callback(self, msg: Float32) -> None:
        self._own_depth_m = float(msg.data)

    def store_odom(self, msg: Odometry) -> None:
        self._own_odom = msg


def main(args: list[str] | None = None) -> None:
    # The Teensy goes back to WIRE on any exit, while rclpy can still publish.
    run_node(OwttFollowerNode, args=args, before_shutdown=OwttFollowerNode.to_wire_mode)


if __name__ == '__main__':
    main()
