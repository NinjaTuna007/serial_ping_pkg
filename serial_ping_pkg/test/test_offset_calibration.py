"""Pure tests for common/offset_calibration.py: per-pair OWTT offset auto-cal."""

import pytest

from serial_ping_pkg.common.offset_calibration import (
    ODOM_MAX_AGE_S,
    CalibrationTruth,
    OffsetCalibrator,
    OffsetSource,
    calibrated_offset_us,
    horizontal_accuracy_m,
)

from odom_covariance import odom_covariance
from recording_logger import RecordingLogger

CONFIGURED_US = 79500.0


def test_unseen_pair_uses_configured_offset() -> None:
    """Before any GPS truth, the configured offset is the answer."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=3, max_hacc_m=None, max_offset_mad_us=None)
    assert cal.offset_for('069') == (CONFIGURED_US, OffsetSource.CONFIG)
    assert cal.sample_count('069') == 0


def test_provisional_then_locked_on_min_samples() -> None:
    """The median is used from the first sample; the min_samples-th sample locks it."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=3, max_hacc_m=None, max_offset_mad_us=None)
    assert cal.add_sample('069', 78000.0) is None
    offset_us, source = cal.offset_for('069')
    assert offset_us == pytest.approx(78000.0)
    assert source is OffsetSource.AUTO_PROVISIONAL
    assert cal.add_sample('069', 78100.0) is None
    assert cal.add_sample('069', 90000.0) is not None
    offset_us, source = cal.offset_for('069')
    # Median of 78000, 78100, 90000: the outlier does not drag it.
    assert offset_us == pytest.approx(78100.0)
    assert source is OffsetSource.AUTO_LOCKED


def test_locked_pair_ignores_further_samples() -> None:
    """After lock, samples neither move the offset nor report a second lock."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=1, max_hacc_m=None, max_offset_mad_us=None)
    assert cal.add_sample('069', 78000.0) is not None
    assert cal.add_sample('069', 50000.0) is None
    assert cal.offset_for('069') == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)
    assert cal.sample_count('069') == 1


def test_even_sample_count_takes_mean_of_middle_two() -> None:
    """Use statistics.median semantics, as the hand-written median had."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=3, max_hacc_m=None, max_offset_mad_us=None)
    cal.add_sample('069', 78000.0)
    cal.add_sample('069', 78200.0)
    assert cal.offset_for('069')[0] == pytest.approx(78100.0)


def test_pairs_are_independent() -> None:
    """Each modem pair has its own offset and lock."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=1, max_hacc_m=None, max_offset_mad_us=None)
    cal.add_sample('069', 78000.0)
    assert cal.offset_for('069') == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)
    assert cal.offset_for('070') == (CONFIGURED_US, OffsetSource.CONFIG)


def test_zero_min_samples_raises() -> None:
    """A pair that locks on no samples has no offset: say so at construction."""
    with pytest.raises(ValueError, match='min_samples'):
        OffsetCalibrator(CONFIGURED_US, min_samples=0, max_hacc_m=None, max_offset_mad_us=None)


def test_source_values_are_the_wire_strings() -> None:
    """Keep the old offset_src strings in the MQTT report."""
    assert [s.value for s in OffsetSource] == ['config', 'auto-provisional', 'auto-locked']


def test_calibrated_offset_logs_provisional_then_the_lock_once() -> None:
    """Sample 1 is provisional and says so; sample 2 locks and says so; later samples say nothing."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=2, max_hacc_m=None, max_offset_mad_us=None)
    log = RecordingLogger()

    def sample(true_offset_us: float) -> tuple[float, OffsetSource]:
        return calibrated_offset_us(cal, log, 'leader 007', '003', '007',
                                    true_offset_us, CalibrationTruth.GPS, None)

    assert sample(78000.0) == (pytest.approx(78000.0), OffsetSource.AUTO_PROVISIONAL)
    assert log.messages() == ['Calibrating offset for leader 007: 1/2 samples, provisional 78000 us '
                              '(this sample 78000 us).']
    assert sample(78200.0) == (pytest.approx(78100.0), OffsetSource.AUTO_LOCKED)
    assert log.messages()[-1] == ('Auto-calibrated offset for pair (self 003 <-> leader 007): 78100 us '
                                  'from the last 2 gps samples (1.4826*MAD 148 us; configured was '
                                  '79500 us). Locked.')
    assert sample(90000.0) == (pytest.approx(78100.0), OffsetSource.AUTO_LOCKED)
    assert len(log.messages()) == 2


def _gated(min_samples: int = 3) -> OffsetCalibrator:
    return OffsetCalibrator(CONFIGURED_US, min_samples=min_samples, max_hacc_m=0.5, max_offset_mad_us=100.0)


def test_locks_once_the_last_samples_agree() -> None:
    """Scattered offsets keep sliding the window; it locks once most of the last min_samples agree.

    MAD is the median deviation, so with 3 samples two that agree are enough,
    and the median then sits on them, not on the odd one out.
    """
    cal = _gated()
    offsets_us = [78000.0, 78400.0, 77600.0, 78010.0, 77990.0]
    locks = [cal.add_sample('069', offset_us) for offset_us in offsets_us]
    assert locks[:4] == [None, None, None, None]
    # 77600, 78010, 77990: median 77990, deviations 390, 20, 0: MAD 20 us, x 1.4826 = 30 us.
    assert locks[4] == pytest.approx(29.652)
    assert cal.offset_for('069') == (pytest.approx(77990.0), OffsetSource.AUTO_LOCKED)
    assert cal.sample_count('069') == 3


def test_scattered_offsets_never_lock() -> None:
    """Offsets 150 us apart, cycling, never agree within 100 us: provisional, however many come."""
    cal = _gated()
    for k in range(20):
        offset_us = 77700.0 + 150.0 * (k % 5)
        assert cal.add_sample('069', offset_us) is None
    assert cal.offset_for('069')[1] is OffsetSource.AUTO_PROVISIONAL


@pytest.mark.parametrize('own_hacc_m, why', [
    (None, 'No usable own position accuracy'),
    (0.51, 'Own hAcc 0.51 m is over 0.5 m'),
    (8.0, 'Own hAcc 8.00 m is over 0.5 m'),
])
def test_hacc_gate_turns_away_unknown_and_poor_accuracy(own_hacc_m: float | None, why: str) -> None:
    """Unknown or float-fix accuracy folds nothing in; the log says why and what the range uses."""
    cal = _gated(min_samples=1)
    log = RecordingLogger()
    offset = calibrated_offset_us(cal, log, 'leader 007', '003', '007',
                                  78000.0, CalibrationTruth.GPS, own_hacc_m)
    assert offset == (CONFIGURED_US, OffsetSource.CONFIG)
    assert cal.sample_count('007') == 0
    assert log.messages('warning') == [f'{why}: auto-cal paused; this range uses 79500 us (config).']


def test_turned_away_sample_reports_the_provisional_offset_it_returns() -> None:
    """After a good sample, a lost fix keeps the provisional median, and the log says that one."""
    cal = _gated(min_samples=3)
    log = RecordingLogger()
    calibrated_offset_us(cal, log, 'leader 007', '003', '007', 78000.0, CalibrationTruth.GPS, 0.1)
    offset = calibrated_offset_us(cal, log, 'leader 007', '003', '007',
                                  78000.0, CalibrationTruth.GPS, None)
    assert offset == (pytest.approx(78000.0), OffsetSource.AUTO_PROVISIONAL)
    assert log.said('warning', 'this range uses 78000 us (auto-provisional)')


@pytest.mark.parametrize('covariance, age_s, why', [
    ([0.0] * 36, 0.1, 'all-zero x/y variance: unknown (u-blox before NAV-COV)'),
    (odom_covariance(0.1)[:7] + [-0.01] + [0.0] * 28, 0.1, 'negative variance'),
    ([float('nan')] + [0.0] * 35, 0.1, 'non-finite variance'),
    (odom_covariance(0.1), ODOM_MAX_AGE_S + 0.5, 'too old'),
])
def test_unusable_odometry_has_no_accuracy(covariance: list[float], age_s: float, why: str) -> None:
    """Each of these is no accuracy at all."""
    assert horizontal_accuracy_m(covariance, age_s) is None, why


def test_horizontal_accuracy_is_the_root_of_the_x_and_y_variances() -> None:
    """sqrt(var_x + var_y), for a fresh message."""
    assert horizontal_accuracy_m(odom_covariance(0.3), 0.5) == pytest.approx(0.3)


def test_good_hacc_locks_and_logs_hacc_and_mad() -> None:
    """hAcc 0.1 m passes; the lock line carries the hAcc and the offsets' MAD."""
    cal = _gated(min_samples=1)
    log = RecordingLogger()
    offset = calibrated_offset_us(cal, log, 'leader 007', '003', '007',
                                  78000.0, CalibrationTruth.GPS, 0.1)
    assert offset == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)
    assert log.said('info', '1.4826*MAD 0 us, own hAcc 0.10 m')


def test_bad_limits_raise() -> None:
    """A gate that can pass nothing, or a negative spread, is a mistake: say so at construction."""
    with pytest.raises(ValueError, match='max_hacc_m'):
        OffsetCalibrator(CONFIGURED_US, min_samples=2, max_hacc_m=0.0, max_offset_mad_us=100.0)
    with pytest.raises(ValueError, match='max_offset_mad_us'):
        OffsetCalibrator(CONFIGURED_US, min_samples=2, max_hacc_m=0.5, max_offset_mad_us=-1.0)


def test_unlocked_full_window_says_why_it_is_not_locking() -> None:
    """Past min_samples but the offsets disagree: the log says what it waits for."""
    cal = _gated(min_samples=2)
    log = RecordingLogger()
    for offset_us in (78000.0, 79000.0):
        calibrated_offset_us(cal, log, 'leader 007', '003', '069',
                             offset_us, CalibrationTruth.GPS, 0.1)
    assert log.said('info', 'not locking until the last 2 offsets agree within 100 us')


def test_a_ping_sample_after_the_lock_logs_the_drift_and_changes_nothing() -> None:
    """Ping samples lock like GPS ones; a later ping is logged against the lock, never folded in."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=2, max_hacc_m=None, max_offset_mad_us=100.0)
    log = RecordingLogger()
    for offset_us in (78000.0, 78040.0):
        calibrated_offset_us(cal, log, 'leader 001', '003', '001', offset_us, CalibrationTruth.PING, None)
    assert log.said('info', 'from the last 2 ping samples')
    offset = calibrated_offset_us(cal, log, 'leader 001', '003', '001', 78300.0, CalibrationTruth.PING, None)
    assert offset == (pytest.approx(78020.0), OffsetSource.AUTO_LOCKED)
    assert log.messages()[-1] == 'Ping sample for leader 001: 78300 us, +280 us from the locked 78020 us (not relocking).'


def test_truth_values_are_the_param_words() -> None:
    assert [truth.value for truth in CalibrationTruth] == ['gps', 'ping']


def test_the_hacc_gate_does_not_hold_back_ping_samples() -> None:
    """A follower with no GPS at all still locks on the ping: no position goes into its samples."""
    cal = _gated(min_samples=1)
    log = RecordingLogger()
    offset = calibrated_offset_us(cal, log, 'leader 001', '003', '001', 78000.0, CalibrationTruth.PING, None)
    assert offset == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)
    assert log.said('info', 'from the last 1 ping samples')
