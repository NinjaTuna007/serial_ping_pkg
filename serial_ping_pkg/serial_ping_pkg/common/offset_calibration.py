"""Per-modem-pair OWTT offset auto-calibration from GPS truth.

An OWTT range is ``(delta_us - offset_us) * 1e-6 * c``. ``offset_us`` is the
fixed latency of the modem pair (TX/RX processing on both ends). When both
ends know their GPS position, the true range gives one offset sample:
``delta_us - true_range_m / c * 1e6``. The calibrator keeps a running median of
those samples per modem pair and locks it after ``min_samples``. Until a pair
has a sample, the configured offset is used.

With a stability gate (``stable_window_s`` and ``max_spread_m``) a pair locks
only once its GPS-truth ranges have covered the last ``stable_window_s``
seconds and stayed within ``max_spread_m`` of each other. On HIL 2026-11-30
the follower locked within ~12 s on a float fix and every range after read
+8.3 m; the gate holds the lock back while the fix still moves. It does not
catch a fix that is biased and steady (that HIL's float range only moved
~0.6 m), and that run's per-sample true ranges were not kept, so 0.5 m and
30 s are a guess until the next HIL. The gate also assumes the pair holds
still while it calibrates: a moving pair never locks, and its range then
follows the GPS range through the provisional median. The samples kept are
the window's plus the last one at or before its start (that one shows the
window is covered, however old it is), and the median is over those.

Pure: no ROS, no clock. The caller does the geometry (what the true range
is); ``calibrated_offset_us`` folds one sample in and says what happened.
"""

import statistics
from dataclasses import dataclass, field
from enum import Enum

from serial_ping_pkg.common.node_logger import NodeLogger


class OffsetSource(Enum):
    """Where an offset came from. The value is the ``offset_src`` string in the MQTT report."""

    CONFIG = 'config'
    AUTO_PROVISIONAL = 'auto-provisional'
    AUTO_LOCKED = 'auto-locked'


@dataclass
class _Sample:
    time_s: float
    true_range_m: float
    offset_us: float


@dataclass
class _PairCalibration:
    samples: list[_Sample] = field(default_factory=list)
    locked: bool = False


class OffsetCalibrator:
    """Running-median offset per modem pair, keyed by the other end's modem id."""

    def __init__(
        self,
        configured_offset_us: float,
        min_samples: int,
        stable_window_s: float | None,
        max_spread_m: float | None,
    ) -> None:
        """Fall back to ``configured_offset_us``; lock each pair after ``min_samples`` samples.

        ``stable_window_s`` and ``max_spread_m`` are the stability gate: both
        set, or both None for no gate (lock on ``min_samples`` alone).
        """
        if min_samples < 1:
            raise ValueError(f'OffsetCalibrator: min_samples={min_samples}, need at least 1')
        if (stable_window_s is None) != (max_spread_m is None):
            raise ValueError(
                'OffsetCalibrator: set both stable_window_s and max_spread_m, or neither '
                f'(got {stable_window_s}, {max_spread_m})')
        if stable_window_s is not None and (stable_window_s <= 0.0 or max_spread_m < 0.0):
            raise ValueError(
                f'OffsetCalibrator: stable_window_s={stable_window_s} must be > 0 and '
                f'max_spread_m={max_spread_m} >= 0')
        self.configured_offset_us = configured_offset_us
        self.min_samples = min_samples
        self.stable_window_s = stable_window_s
        self.max_spread_m = max_spread_m
        self._pairs: dict[str, _PairCalibration] = {}

    def add_sample(
        self,
        modem_id: str,
        delta_us: float,
        true_range_m: float,
        sound_velocity_mps: float,
        now_s: float,
    ) -> bool:
        """Fold one GPS-truth range, taken at ``now_s`` (s, the caller's clock), into ``modem_id``'s median.

        Returns True only for the sample that locks the pair, so the caller
        logs the lock once. A locked pair ignores further samples: the offset
        is a hardware constant, and GPS noise after lock would only make the
        ranges wander.
        """
        if sound_velocity_mps <= 0.0:
            raise ValueError(f'OffsetCalibrator: sound_velocity_mps={sound_velocity_mps} must be > 0')
        pair = self._pairs.setdefault(modem_id, _PairCalibration())
        if pair.locked:
            return False
        offset_us = float(delta_us) - true_range_m / sound_velocity_mps * 1e6
        pair.samples.append(_Sample(now_s, true_range_m, offset_us))
        if self.stable_window_s is None:
            pair.locked = len(pair.samples) >= self.min_samples
            return pair.locked
        window_start_s = now_s - self.stable_window_s
        # Keep one sample at or before the window's start, so the kept ones
        # show whether the window has been covered; it joins the median too.
        while len(pair.samples) > 1 and pair.samples[1].time_s <= window_start_s:
            pair.samples.pop(0)
        ranges_m = [sample.true_range_m for sample in pair.samples]
        pair.locked = (
            len(pair.samples) >= self.min_samples
            and pair.samples[0].time_s <= window_start_s
            and max(ranges_m) - min(ranges_m) <= self.max_spread_m)
        return pair.locked

    def offset_for(self, modem_id: str) -> tuple[float, OffsetSource]:
        """Return the offset (us) to use for ``modem_id`` now, and where it came from."""
        pair = self._pairs.get(modem_id)
        if pair is None or not pair.samples:
            return self.configured_offset_us, OffsetSource.CONFIG
        source = OffsetSource.AUTO_LOCKED if pair.locked else OffsetSource.AUTO_PROVISIONAL
        return statistics.median(sample.offset_us for sample in pair.samples), source

    def sample_count(self, modem_id: str) -> int:
        """Return how many samples ``modem_id`` holds (0 if none yet)."""
        pair = self._pairs.get(modem_id)
        return len(pair.samples) if pair is not None else 0


def calibrated_offset_us(
    calibrator: OffsetCalibrator,
    logger: NodeLogger,
    label: str,
    own_modem_id: str,
    modem_id: str,
    delta_us: float,
    true_range_m: float,
    sound_velocity_mps: float,
    now_s: float,
) -> tuple[float, OffsetSource]:
    """Fold one GPS-truth sample into ``calibrator`` and return the offset to use now.

    ``label`` names the far end in the log (e.g. "beacon 101", "leader 007").
    Logs the lock once, and the provisional offset while the pair is still
    collecting.
    """
    locked_now = calibrator.add_sample(modem_id, delta_us, true_range_m, sound_velocity_mps, now_s)
    offset_us, source = calibrator.offset_for(modem_id)
    count = calibrator.sample_count(modem_id)
    if locked_now:
        logger.info(
            f"Auto-calibrated offset for pair (self {own_modem_id} <-> {label}): "
            f"{offset_us:.0f} us from {count} GPS-truth samples "
            f"(configured was {calibrator.configured_offset_us:.0f} us). Locked.")
    elif count < calibrator.min_samples:
        logger.info(
            f"Calibrating offset for {label}: {count}/{calibrator.min_samples} samples, "
            f"provisional {offset_us:.0f} us (true range {true_range_m:.1f} m).",
            throttle_duration_sec=2.0)
    elif calibrator.stable_window_s is not None:
        # Enough samples, but the true range has not held still long enough.
        logger.info(
            f"Calibrating offset for {label}: provisional {offset_us:.0f} us, not locking until the "
            f"true range stays within {calibrator.max_spread_m} m for {calibrator.stable_window_s:.0f} s "
            f"(now {true_range_m:.1f} m).",
            throttle_duration_sec=2.0)
    return offset_us, source
