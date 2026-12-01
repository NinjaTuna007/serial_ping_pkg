"""What an OWTT follower makes of the leaders' broadcasts and the Teensy's deltas. No ROS.

The Teensy relays each leader broadcast (``#B``, a DCCL Pose after the
timestamp envelope) and then the one-way travel time of that broadcast
(``#I<delta_us>``). ``OwttFollower`` pairs the two: the delta belongs to the
latest broadcast. It keeps per-leader state (a leader whose position repeats
byte for byte is frozen, and both its position and range are held back),
turns a delta into a range through the per-pair offset, and runs the
holdover experiment's ``$ZIGNOREPPSAFTER`` exchange.

The offset auto-calibrates against one of two truths. With a
``PingOffsetSampler`` it is the NM3 ping (no GPS, tf or odometry); without one,
the leader's broadcast position against this modem's own from tf.

Messages go to a ``NodeLogger``.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum

# Loads libdccl now, so a follower without it fails at startup, not on every broadcast.
import serial_ping_pkg.common.dccl_codec  # noqa: F401
from serial_ping_pkg.common.geo import geodesic_m
from serial_ping_pkg.common.node_logger import NodeLogger
from serial_ping_pkg.common.offset_calibration import (
    CalibrationTruth,
    OffsetCalibrator,
    OffsetSource,
    calibrated_offset_us,
)
from serial_ping_pkg.tuper_owtt import teensy_interface as ti
from serial_ping_pkg.tuper_owtt.ping_calibration import PingOffsetSampler

# A leader whose decoded GPS repeats byte-for-byte this many times in a row is
# treated as frozen (e.g. its bringup died and the Teensy keeps re-broadcasting
# the last stored fix). Both its position and range are dropped until it moves
# again: a frozen position fused with a live, changing range diverges
# downstream filters.
_FROZEN_REPEAT_LIMIT = 3
# The Teensy's answer to $ZIGNOREPPSAFTER=<n> is #IGNOREPPSAFTER,<n>.
_IGNORE_PPS_ACK = '#IGNOREPPSAFTER,'


class IgnorePpsPhase(Enum):
    """Where the holdover experiment's $ZIGNOREPPSAFTER exchange is."""

    IDLE = 'idle'      # experiment off
    CLEAR = 'clear'    # sent =0, waiting for its ack
    ARM = 'arm'        # sent =N, waiting for its ack
    DONE = 'done'      # armed: the Teensy ignores PPS N s from the arm


@dataclass
class _LeaderTrack:
    """What the follower remembers about one leader modem."""

    last_pos: tuple[float, float] | None = None
    last_depth_m: float | None = None   # +down, from the same broadcast as last_pos
    identical_count: int = 0     # broadcasts in a row with exactly last_pos
    stale: bool = False          # frozen: position and range are held back
    stale_warned: bool = False


def _ignore_pps_command(seconds: int) -> str:
    return f'$ZIGNOREPPSAFTER={seconds}'


class OwttFollower:
    """Broadcast/delta pairing, frozen-leader detection, ranges, and the holdover exchange."""

    def __init__(
        self,
        *,
        own_modem_id: str,
        max_range_m: float,
        auto_calibrate: bool,
        offset_calibrator: OffsetCalibrator,
        sound_velocity: float,
        ignore_pps_after_s: int,
        logger: NodeLogger,
        ping_sampler: PingOffsetSampler | None = None,
    ) -> None:
        """Configure from the node's parameters; ``ignore_pps_after_s`` 0 turns the experiment off.

        ``ping_sampler`` makes the ping the auto-cal truth; None leaves it GPS.
        """
        self.own_modem_id = own_modem_id
        self.max_range_m = max_range_m
        self.auto_calibrate = auto_calibrate
        self.offset_calibrator = offset_calibrator
        self.ignore_pps_after_s = ignore_pps_after_s
        self.logger = logger
        self.ping_sampler = ping_sampler
        # Set by the node's subscription.
        self.sound_velocity = sound_velocity
        self.holdover_phase = IgnorePpsPhase.IDLE
        self._leaders: dict[str, _LeaderTrack] = {}
        # The delta line refers to the most recent broadcast.
        self._pending_modem_id: str | None = None

    # ------------------------------------------------------------- broadcasts

    def on_broadcast(self, frame: bytes | str) -> tuple[str, ti.BroadcastPosition] | None:
        """A ``#B`` frame: the (modem_id, position) to publish, or None (the reason is logged).

        Any parseable broadcast pairs the next delta with its modem, even one
        that carries no pose.
        """
        parsed = ti.parse_broadcast_payload(frame)
        if parsed is None:
            return None
        modem_id, app = parsed
        self._pending_modem_id = modem_id
        try:
            position = ti.pose_from_application(app)
        except ValueError as why:
            self.logger.warning(
                f"No Pose in broadcast from {modem_id} ({app[:24]!r}): {why}", throttle_duration_sec=5.0)
            return None
        track = self._track(modem_id)
        name = ti.normalize_modem_id(modem_id)

        # Frozen-position guard: count byte-for-byte repeats of this leader's GPS.
        lat, lon = position.lat, position.lon
        pos = (lat, lon)
        if pos == track.last_pos:
            track.identical_count += 1
        else:
            if track.stale:
                self.logger.info(f"[{name}] position updating again; resuming position + range.")
            track.identical_count = 1
            track.stale = False
            track.stale_warned = False
        track.last_pos = pos
        track.last_depth_m = position.depth
        if track.identical_count >= _FROZEN_REPEAT_LIMIT:
            track.stale = True
        if track.stale:
            if not track.stale_warned:
                self.logger.warning(
                    f"[{name}] GPS position frozen (identical for "
                    f"{track.identical_count} broadcasts: lat={lat}, lon={lon}); "
                    f"suppressing position AND range until it changes "
                    f"(leader bringup / GPS feed likely died).")
                track.stale_warned = True
            return None
        self.logger.info(f"[{name}] position lat={lat}, lon={lon}")
        return name, position

    def on_delta(
        self,
        delta_us: float,
        stamp_s: float,
        own_modem: Callable[[], tuple[float, float] | None],
        own_depth_m: float | None,
        own_hacc_m: float | None,
    ) -> tuple[str, float] | None:
        """A ``#I`` delta: (modem_id, range_m) for the latest broadcast's leader, or None (logged).

        ``stamp_s`` is when the ``#I`` was read (the driver's stamp, ROS
        clock s); the ping truth places the delta in time from it.
        ``own_modem`` gives this vehicle's modem (lat, lon) from tf, or None;
        it is only called when the delta can be an auto-cal sample.
        ``own_depth_m`` is this vehicle's depth (+down), None for one with no
        depth sensor, which is at the surface. ``own_hacc_m`` is this
        vehicle's horizontal accuracy (m), None if unknown; the auto-cal hAcc
        gate reads it.
        """
        if self._pending_modem_id is None:
            self.logger.warning("Got OWTT delta with no preceding broadcast, ignoring.")
            return None
        modem_id = ti.normalize_modem_id(self._pending_modem_id)
        track = self._track(self._pending_modem_id)
        # The ping truth needs no position, so a frozen leader position still calibrates.
        if self.auto_calibrate and self.ping_sampler is not None:
            self._fold_ping_sample(modem_id, delta_us, stamp_s)
        if track.stale:
            self.logger.debug(f"[{modem_id}] range suppressed: leader position is frozen/stale.")
            return None
        offset_us, offset_src = self._resolve_offset(
            self._pending_modem_id, delta_us, track, own_modem, own_depth_m, own_hacc_m)
        rng = ti.delta_to_range_m(delta_us, offset_us, self.sound_velocity)
        if not (0.0 < rng <= self.max_range_m):
            self.logger.warning(
                f"[{modem_id}] dropping unphysical range {rng:.3f} m "
                f"(delta={delta_us} us, offset={offset_us:.0f} us [{offset_src.value}]) "
                f"— timing transient on TX or RX stick.")
            return None
        self.logger.info(
            f"[{modem_id}] delta={delta_us} us, offset={offset_us:.0f} us "
            f"({offset_src.value}), c={self.sound_velocity} m/s -> range={rng:.3f} m")
        return modem_id, float(rng)

    def ping_command(self, now_s: float) -> tuple[str, float] | None:
        """The ``$P`` for the leader of the last paired delta, and when to send it; None when not now.

        Asked after every paired ``#I``, also one whose range was held back:
        a configured offset far enough off gives unphysical ranges, and the
        ping is what corrects it. None with GPS truth or auto-cal off.
        """
        if not self.auto_calibrate or self.ping_sampler is None or self._pending_modem_id is None:
            return None
        modem_id = ti.normalize_modem_id(self._pending_modem_id)
        locked = self.offset_calibrator.offset_for(modem_id)[1] is OffsetSource.AUTO_LOCKED
        return self.ping_sampler.ping_command(modem_id, now_s, locked)

    def _fold_ping_sample(self, modem_id: str, delta_us: float, stamp_s: float) -> None:
        """Hand the delta to the ping sampler; fold the offset sample it gives back, if any."""
        offset_now_us, _ = self.offset_calibrator.offset_for(modem_id)
        offset_sample_us = self.ping_sampler.on_delta(
            modem_id, delta_us, stamp_s, offset_now_us, self.sound_velocity)
        if offset_sample_us is not None:
            calibrated_offset_us(
                self.offset_calibrator, self.logger, f'leader {modem_id}', self.own_modem_id,
                modem_id, offset_sample_us, CalibrationTruth.PING, own_hacc_m=None)

    def _track(self, modem_id: str) -> _LeaderTrack:
        return self._leaders.setdefault(ti.normalize_modem_id(modem_id), _LeaderTrack())

    def _resolve_offset(
        self,
        modem_id: str,
        delta_us: float,
        leader: _LeaderTrack,
        own_modem: Callable[[], tuple[float, float] | None],
        own_depth_m: float | None,
        own_hacc_m: float | None,
    ) -> tuple[float, OffsetSource]:
        """Feed this delta to the calibrator if both modem positions are known, then return its offset.

        The true range is the slant between the two modems: the horizontal
        distance and the difference of their depths. Either end may be
        submerged (a LoLo leading or following); a depth that is None is 0,
        a vehicle at the surface.
        """
        leader_pos = leader.last_pos
        c = self.sound_velocity
        _, source = self.offset_calibrator.offset_for(modem_id)
        # Ask tf only when the sample can be used: a locked pair takes no more.
        wants_sample = (self.auto_calibrate and self.ping_sampler is None and leader_pos is not None
                        and c > 0.0 and source is not OffsetSource.AUTO_LOCKED)
        own = own_modem() if wants_sample else None
        if own is not None:
            depth_difference_m = (leader.last_depth_m or 0.0) - (own_depth_m or 0.0)
            slant = math.hypot(geodesic_m(*own, *leader_pos), depth_difference_m)
            return calibrated_offset_us(
                self.offset_calibrator, self.logger, f'leader {ti.normalize_modem_id(modem_id)}',
                self.own_modem_id, modem_id, delta_us - slant / c * 1e6, CalibrationTruth.GPS, own_hacc_m)
        return self.offset_calibrator.offset_for(modem_id)

    # ------------------------------------------------------ holdover experiment

    def start_holdover(self) -> str | None:
        """The first $ZIGNOREPPSAFTER command to send, or None with the experiment off.

        Clears any earlier deadline first, so a restart counts N seconds from now.
        """
        if self.ignore_pps_after_s <= 0:
            self.holdover_phase = IgnorePpsPhase.IDLE
            return None
        self.holdover_phase = IgnorePpsPhase.CLEAR
        self.logger.warning(
            f"Holdover experiment: clearing PPS-ignore, then arming "
            f"{self.ignore_pps_after_s} s from now (OCXO free-run after that).")
        return _ignore_pps_command(0)

    def holdover_retry(self) -> str | None:
        """The command to send again while its ack is missing, or None when nothing is waiting."""
        if self.holdover_phase is IgnorePpsPhase.CLEAR:
            self.logger.warning("No #IGNOREPPSAFTER,0 yet; retrying clear.")
            return _ignore_pps_command(0)
        if self.holdover_phase is IgnorePpsPhase.ARM:
            self.logger.warning(f"No #IGNOREPPSAFTER,{self.ignore_pps_after_s} yet; retrying arm.")
            return _ignore_pps_command(self.ignore_pps_after_s)
        return None

    @staticmethod
    def is_holdover_ack(line: str) -> bool:
        """True for a ``#IGNOREPPSAFTER,<n>`` line, which ``on_holdover_ack`` consumes."""
        return line.startswith(_IGNORE_PPS_ACK)

    def on_holdover_ack(self, line: str) -> str | None:
        """Advance clear -> arm -> done on an ack; the command to send next, or None."""
        payload = line.split(',', 1)[1].strip()
        if payload == 'ERROR' or self.ignore_pps_after_s <= 0:
            self.logger.warning(f"Ignore-PPS ACK unexpected: {line}")
            return None
        try:
            value = int(payload)
        except ValueError:
            self.logger.warning(f"Ignore-PPS ACK parse failed: {line}")
            return None
        if self.holdover_phase is IgnorePpsPhase.CLEAR and value == 0:
            self.holdover_phase = IgnorePpsPhase.ARM
            self.logger.info("PPS-ignore cleared (#IGNOREPPSAFTER,0); arming countdown.")
            return _ignore_pps_command(self.ignore_pps_after_s)
        if self.holdover_phase is IgnorePpsPhase.ARM and value == self.ignore_pps_after_s:
            self.holdover_phase = IgnorePpsPhase.DONE
            self.logger.warning(
                f"Holdover armed: Teensy will ignore PPS in {self.ignore_pps_after_s} s from now.")
            return None
        self.logger.info(f"Ignore-PPS status: {line}")
        return None
