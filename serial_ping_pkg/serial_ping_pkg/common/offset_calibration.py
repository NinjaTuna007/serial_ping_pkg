"""One OWTT offset for this end, filled from every far modem.

An OWTT range is ``(delta_us - offset_us) * 1e-6 * c``. ``offset_us`` is this
clock against the leaders' shared PPS: the same number for every leader. One
sample comes from one of two truths (``CalibrationTruth``): when both ends
know their GPS position, ``delta_us - true_range_m / c * 1e6``; or, with no
GPS, the delta less the one-way flight the NM3 ping measured
(``tuper_owtt.ping_calibration``). Samples from every far modem go in one
window. The calibrator keeps the last ``min_samples`` of them, uses their
median, and locks once they agree (or as soon as it has them, with no
agreement limit). Until the first sample, the configured offset is used.

The follower gates its samples on two things (the surface unit takes every
sample, as its beacon moves while it seeds):

* ``max_hacc_m``: a sample counts only while this end's own horizontal
  accuracy (hAcc) is under the limit, so a float fix that is metres off but
  steady never calibrates (HIL 2026-11-30: locked +8.3 m on a float fix).
  A sample with no usable accuracy (unknown, or too old) is rejected too.
  Moving is fine: the leader's position comes with its broadcast and the own
  fix is at most a GPS epoch old, so each sample stands on its own.
* ``max_offset_mad_us``: the offset locks only once its last ``min_samples``
  samples agree, 1.4826 * MAD within the limit. The median absorbs wave noise.

Only this end's accuracy is checked: the leader's is not in its broadcast yet.
The ping truth has no hAcc gate: no position goes into it.

Pure: no ROS, no clock. The caller works out the sample (the geometry, or the
ping) and says how accurate its own position is (``horizontal_accuracy_m``);
``calibrated_offset_us`` gates and folds one sample in and says what happened.
"""

import math
import statistics
from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum

from serial_ping_pkg.common.node_logger import NodeLogger


# Seconds an odometry message's accuracy stands for the position now. The
# stick's u-blox runs at several Hz, so 2 s is a few missed epochs.
ODOM_MAX_AGE_S = 2.0
# 1.4826 * MAD is the standard deviation for normally distributed samples.
_MAD_TO_STD = 1.4826
# Seconds between repeats of a "sample turned away" line: the cause (no fix
# yet, a float fix) usually lasts minutes.
_REJECTED_LOG_PERIOD_S = 30.0


class CalibrationTruth(Enum):
    """What an offset sample is measured against. The value is the ``owtt.calib_truth`` word."""

    GPS = 'gps'     # the range between the two GPS positions
    PING = 'ping'   # the NM3 ping's one-way flight


class OffsetSource(Enum):
    """Where an offset came from. The value is the ``offset_src`` string in the MQTT report."""

    CONFIG = 'config'
    AUTO_PROVISIONAL = 'auto-provisional'
    AUTO_LOCKED = 'auto-locked'


def horizontal_accuracy_m(pose_covariance: Sequence[float], age_s: float) -> float | None:
    """Horizontal accuracy (m) from a 6x6 pose covariance, or None when it is not usable.

    ``pose_covariance`` is row-major (x, y, z, roll, pitch, yaw), as in
    nav_msgs/Odometry; hAcc is sqrt(var_x + var_y). ``age_s`` is how old the
    message is. Odometry has no covariance type, so zero x and y variances mean
    unknown (a GNSS driver fills zeros until it has a covariance), and so does a
    negative or non-finite one. A message older than ``ODOM_MAX_AGE_S`` no
    longer says how good the position is now.
    """
    var_x_m2, var_y_m2 = pose_covariance[0], pose_covariance[7]
    if not (math.isfinite(var_x_m2) and math.isfinite(var_y_m2)):
        return None
    if var_x_m2 < 0.0 or var_y_m2 < 0.0 or (var_x_m2 == 0.0 and var_y_m2 == 0.0):
        return None
    if age_s > ODOM_MAX_AGE_S:
        return None
    return math.sqrt(var_x_m2 + var_y_m2)


def _offset_mad_us(offsets_us: Sequence[float]) -> float:
    """1.4826 * the median absolute deviation of the offsets (us)."""
    median_us = statistics.median(offsets_us)
    return _MAD_TO_STD * statistics.median(abs(offset_us - median_us) for offset_us in offsets_us)


@dataclass
class _OffsetWindow:
    # Offsets (us), only the last min_samples: the lock asks whether those agree.
    offsets_us: deque[float]
    locked: bool = False


class OffsetCalibrator:
    """One running-median offset for this end. Every far modem's samples go in it."""

    def __init__(
        self,
        configured_offset_us: float,
        min_samples: int,
        max_hacc_m: float | None,
        max_offset_mad_us: float | None,
    ) -> None:
        """Fall back to ``configured_offset_us``; lock once, after ``min_samples`` samples.

        ``max_hacc_m`` (m) is the hAcc gate ``calibrated_offset_us`` applies:
        a sample counts only while this end's horizontal accuracy is known and
        under it. ``max_offset_mad_us`` (us) locks only once the last
        ``min_samples`` offsets agree to within it (1.4826 * MAD, so most of
        them agreeing is enough). None leaves that check out (the surface unit
        leaves out both).
        """
        if min_samples < 1:
            raise ValueError(f'OffsetCalibrator: min_samples={min_samples}, need at least 1')
        if max_hacc_m is not None and max_hacc_m <= 0.0:
            raise ValueError(f'OffsetCalibrator: max_hacc_m={max_hacc_m} must be > 0')
        if max_offset_mad_us is not None and max_offset_mad_us < 0.0:
            raise ValueError(f'OffsetCalibrator: max_offset_mad_us={max_offset_mad_us} must be >= 0')
        self.configured_offset_us = configured_offset_us
        self.min_samples = min_samples
        self.max_hacc_m = max_hacc_m
        self.max_offset_mad_us = max_offset_mad_us
        self._window = _OffsetWindow(deque(maxlen=self.min_samples))

    def add_sample(self, offset_us: float) -> float | None:
        """Fold one offset sample (us) into the one window, whoever it was measured against.

        Returns the window's 1.4826 * MAD (us) only for the sample that locks,
        so the caller logs the lock once; None otherwise. Once locked, further
        samples are ignored: the offset is this clock against the shared PPS,
        and noise after lock would only make the ranges wander.
        """
        window = self._window
        if window.locked:
            return None
        window.offsets_us.append(float(offset_us))
        if len(window.offsets_us) < self.min_samples:
            return None
        mad_us = _offset_mad_us(window.offsets_us)
        if self.max_offset_mad_us is not None and mad_us > self.max_offset_mad_us:
            return None
        window.locked = True
        return mad_us

    def offset_for(self) -> tuple[float, OffsetSource]:
        """The offset (us) to use for every far modem now, and where it came from."""
        window = self._window
        if not window.offsets_us:
            return self.configured_offset_us, OffsetSource.CONFIG
        source = OffsetSource.AUTO_LOCKED if window.locked else OffsetSource.AUTO_PROVISIONAL
        return statistics.median(window.offsets_us), source

    def sample_count(self) -> int:
        """How many samples the window holds."""
        return len(self._window.offsets_us)


def calibrated_offset_us(
    calibrator: OffsetCalibrator,
    logger: NodeLogger,
    label: str,
    own_modem_id: str,
    offset_sample_us: float,
    truth: CalibrationTruth,
    own_hacc_m: float | None,
) -> tuple[float, OffsetSource]:
    """Gate and fold one offset sample (us) into the one window and return the offset to use now.

    ``label`` names the far end this sample came from (e.g. "beacon 101",
    "leader 007"). ``truth`` is what the sample was measured against.
    ``own_hacc_m`` is this end's horizontal accuracy (m, ``horizontal_accuracy_m``),
    None if unknown; with ``calibrator.max_hacc_m`` set, a sample is taken only
    while it is known and under that. Logs the lock once, a sample the gate
    turns away, the provisional offset while samples are collecting, and a ping
    sample after the lock against the locked offset (drift is logged, never relocked).
    """
    # The hAcc gate is on the GPS truth only: no position goes into a ping sample.
    if (truth is CalibrationTruth.GPS and calibrator.max_hacc_m is not None
            and (own_hacc_m is None or own_hacc_m > calibrator.max_hacc_m)):
        offset_us, source = calibrator.offset_for()
        # One throttle for every leader, and the cause is this end's fix, so no label.
        why = ("No usable own position accuracy" if own_hacc_m is None
               else f"Own hAcc {own_hacc_m:.2f} m is over {calibrator.max_hacc_m} m")
        logger.warning(
            f"{why}: auto-cal paused; this range uses {offset_us:.0f} us ({source.value}).",
            throttle_duration_sec=_REJECTED_LOG_PERIOD_S)
        return offset_us, source
    lock_mad_us = calibrator.add_sample(offset_sample_us)
    offset_us, source = calibrator.offset_for()
    count = calibrator.sample_count()
    if lock_mad_us is not None:
        hacc_note = f", own hAcc {own_hacc_m:.2f} m" if own_hacc_m is not None else ""
        logger.info(
            f"Auto-calibrated offset (self {own_modem_id}): "
            f"{offset_us:.0f} us from the last {count} {truth.value} samples "
            f"(1.4826*MAD {lock_mad_us:.0f} us{hacc_note}; configured was "
            f"{calibrator.configured_offset_us:.0f} us). Locked.")
    elif source is OffsetSource.AUTO_LOCKED:
        # Locked earlier: the sample was not taken, and the lock was logged
        # then. A ping after the lock comes only to watch the pair drift.
        if truth is CalibrationTruth.PING:
            logger.info(
                f"Ping sample for {label}: {offset_sample_us:.0f} us, "
                f"{offset_sample_us - offset_us:+.0f} us from the locked {offset_us:.0f} us (not relocking).")
    elif count < calibrator.min_samples:
        logger.info(
            f"Calibrating offset: {count}/{calibrator.min_samples} samples, "
            f"provisional {offset_us:.0f} us ({label} gave {offset_sample_us:.0f} us).",
            throttle_duration_sec=2.0)
    else:
        # A full window whose offsets still disagree: keep sliding it.
        logger.info(
            f"Calibrating offset: provisional {offset_us:.0f} us, not locking until the "
            f"last {calibrator.min_samples} offsets agree within {calibrator.max_offset_mad_us:.0f} us "
            f"(1.4826*MAD).",
            throttle_duration_sec=2.0)
    return offset_us, source
