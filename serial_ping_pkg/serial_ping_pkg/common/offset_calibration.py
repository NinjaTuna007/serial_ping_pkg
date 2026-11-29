"""Per-modem-pair OWTT offset auto-calibration from GPS truth.

An OWTT range is ``(delta_us - offset_us) * 1e-6 * c``. ``offset_us`` is the
fixed latency of the modem pair (TX/RX processing on both ends). When both
ends know their GPS position, the true range gives one offset sample:
``delta_us - true_range_m / c * 1e6``. The calibrator keeps a running median of
those samples per modem pair and locks it after ``min_samples``. Until a pair
has a sample, the configured offset is used.

Pure: no ROS, no clock. The caller does the geometry (what the true range
is); ``calibrated_offset_us`` folds one sample in and says what happened.
"""

import statistics
from dataclasses import dataclass, field
from enum import Enum


class OffsetSource(Enum):
    """Where an offset came from. The value is the ``offset_src`` string in the MQTT report."""

    CONFIG = 'config'
    AUTO_PROVISIONAL = 'auto-provisional'
    AUTO_LOCKED = 'auto-locked'


@dataclass
class _PairCalibration:
    samples_us: list[float] = field(default_factory=list)
    locked: bool = False


class OffsetCalibrator:
    """Running-median offset per modem pair, keyed by the other end's modem id."""

    def __init__(self, configured_offset_us: float, min_samples: int) -> None:
        """Fall back to ``configured_offset_us``; lock each pair after ``min_samples`` samples."""
        if min_samples < 1:
            raise ValueError(f'OffsetCalibrator: min_samples={min_samples}, need at least 1')
        self.configured_offset_us = configured_offset_us
        self.min_samples = min_samples
        self._pairs: dict[str, _PairCalibration] = {}

    def add_sample(
        self,
        modem_id: str,
        delta_us: float,
        true_range_m: float,
        sound_velocity_mps: float,
    ) -> bool:
        """Fold one GPS-truth range into ``modem_id``'s median.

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
        pair.samples_us.append(float(delta_us) - true_range_m / sound_velocity_mps * 1e6)
        pair.locked = len(pair.samples_us) >= self.min_samples
        return pair.locked

    def offset_for(self, modem_id: str) -> tuple[float, OffsetSource]:
        """Return the offset (us) to use for ``modem_id`` now, and where it came from."""
        pair = self._pairs.get(modem_id)
        if pair is None or not pair.samples_us:
            return self.configured_offset_us, OffsetSource.CONFIG
        source = OffsetSource.AUTO_LOCKED if pair.locked else OffsetSource.AUTO_PROVISIONAL
        return statistics.median(pair.samples_us), source

    def sample_count(self, modem_id: str) -> int:
        """Return how many samples ``modem_id`` holds (0 if none yet)."""
        pair = self._pairs.get(modem_id)
        return len(pair.samples_us) if pair is not None else 0


def calibrated_offset_us(
    calibrator: OffsetCalibrator,
    logger: object,
    label: str,
    own_modem_id: str,
    modem_id: str,
    delta_us: float,
    true_range_m: float,
    sound_velocity_mps: float,
) -> tuple[float, OffsetSource]:
    """Fold one GPS-truth sample into ``calibrator`` and return the offset to use now.

    ``label`` names the far end in the log (e.g. "beacon 101", "leader 007").
    Logs the lock once, and the provisional offset while the pair is still
    collecting; ``logger`` is any object with ``info(msg, **kw)`` that takes
    rclpy's ``throttle_duration_sec`` keyword.
    """
    locked_now = calibrator.add_sample(modem_id, delta_us, true_range_m, sound_velocity_mps)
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
    return offset_us, source
