"""Pure tests for common/offset_calibration.py: per-pair OWTT offset auto-cal."""

import pytest

from serial_ping_pkg.common.offset_calibration import OffsetCalibrator, OffsetSource, calibrated_offset_us

from recording_logger import RecordingLogger

C_MPS = 1500.0
CONFIGURED_US = 79500.0


def _delta_us(offset_us: float, range_m: float) -> float:
    """Return the delta a pair with this true offset measures at this range."""
    return offset_us + range_m / C_MPS * 1e6


def test_unseen_pair_uses_configured_offset() -> None:
    """Before any GPS truth, the configured offset is the answer."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=3, stable_window_s=None, max_spread_m=None)
    assert cal.offset_for('069') == (CONFIGURED_US, OffsetSource.CONFIG)
    assert cal.sample_count('069') == 0


def test_provisional_then_locked_on_min_samples() -> None:
    """The median is used from the first sample; the min_samples-th sample locks it."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=3, stable_window_s=None, max_spread_m=None)
    assert cal.add_sample('069', _delta_us(78000.0, 300.0), 300.0, C_MPS, 0.0) is False
    offset_us, source = cal.offset_for('069')
    assert offset_us == pytest.approx(78000.0)
    assert source is OffsetSource.AUTO_PROVISIONAL
    assert cal.add_sample('069', _delta_us(78100.0, 310.0), 310.0, C_MPS, 0.0) is False
    assert cal.add_sample('069', _delta_us(90000.0, 320.0), 320.0, C_MPS, 0.0) is True
    offset_us, source = cal.offset_for('069')
    # Median of 78000, 78100, 90000: the outlier does not drag it.
    assert offset_us == pytest.approx(78100.0)
    assert source is OffsetSource.AUTO_LOCKED


def test_locked_pair_ignores_further_samples() -> None:
    """After lock, samples neither move the offset nor report a second lock."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=1, stable_window_s=None, max_spread_m=None)
    assert cal.add_sample('069', _delta_us(78000.0, 100.0), 100.0, C_MPS, 0.0) is True
    assert cal.add_sample('069', _delta_us(50000.0, 100.0), 100.0, C_MPS, 0.0) is False
    assert cal.offset_for('069') == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)
    assert cal.sample_count('069') == 1


def test_even_sample_count_takes_mean_of_middle_two() -> None:
    """Use statistics.median semantics, as the hand-written median had."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=3, stable_window_s=None, max_spread_m=None)
    cal.add_sample('069', _delta_us(78000.0, 0.0), 0.0, C_MPS, 0.0)
    cal.add_sample('069', _delta_us(78200.0, 0.0), 0.0, C_MPS, 0.0)
    assert cal.offset_for('069')[0] == pytest.approx(78100.0)


def test_pairs_are_independent() -> None:
    """Each modem pair has its own offset and lock."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=1, stable_window_s=None, max_spread_m=None)
    cal.add_sample('069', _delta_us(78000.0, 50.0), 50.0, C_MPS, 0.0)
    assert cal.offset_for('069') == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)
    assert cal.offset_for('070') == (CONFIGURED_US, OffsetSource.CONFIG)


def test_zero_min_samples_raises() -> None:
    """A pair that locks on no samples has no offset: say so at construction."""
    with pytest.raises(ValueError, match='min_samples'):
        OffsetCalibrator(CONFIGURED_US, min_samples=0, stable_window_s=None, max_spread_m=None)


def test_non_positive_sound_velocity_raises() -> None:
    """Reject c <= 0: no range exists, so the caller must not feed it."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=1, stable_window_s=None, max_spread_m=None)
    with pytest.raises(ValueError, match='sound_velocity'):
        cal.add_sample('069', 80000.0, 10.0, 0.0, 0.0)


def test_source_values_are_the_wire_strings() -> None:
    """Keep the old offset_src strings in the MQTT report."""
    assert [s.value for s in OffsetSource] == ['config', 'auto-provisional', 'auto-locked']


def test_calibrated_offset_logs_provisional_then_the_lock_once() -> None:
    """Sample 1 is provisional and says so; sample 2 locks and says so; later samples say nothing."""
    cal = OffsetCalibrator(CONFIGURED_US, min_samples=2, stable_window_s=None, max_spread_m=None)
    log = RecordingLogger()

    def sample(true_offset_us: float) -> tuple[float, OffsetSource]:
        return calibrated_offset_us(cal, log, 'leader 007', '003', '007',
                                    _delta_us(true_offset_us, 300.0), 300.0, C_MPS, 0.0)

    assert sample(78000.0) == (pytest.approx(78000.0), OffsetSource.AUTO_PROVISIONAL)
    assert log.messages() == ['Calibrating offset for leader 007: 1/2 samples, provisional 78000 us '
                         '(true range 300.0 m).']
    assert sample(78200.0) == (pytest.approx(78100.0), OffsetSource.AUTO_LOCKED)
    assert log.messages()[-1] == ('Auto-calibrated offset for pair (self 003 <-> leader 007): 78100 us '
                             'from 2 GPS-truth samples (configured was 79500 us). Locked.')
    assert sample(90000.0) == (pytest.approx(78100.0), OffsetSource.AUTO_LOCKED)
    assert len(log.messages()) == 2


def _gated(min_samples: int = 2) -> OffsetCalibrator:
    return OffsetCalibrator(CONFIGURED_US, min_samples=min_samples, stable_window_s=30.0, max_spread_m=0.5)


def test_gate_waits_until_the_samples_cover_the_window() -> None:
    """Steady ranges lock only once the kept samples span the whole window."""
    cal = _gated()
    locks = [cal.add_sample('069', _delta_us(78000.0, 300.0), 300.0, C_MPS, t) for t in range(0, 34, 2)]
    # The sample at 30 s is the first with one at or before its window start (0 s).
    assert locks.index(True) == 15
    assert cal.offset_for('069') == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)


def test_gate_holds_off_while_the_true_range_moves() -> None:
    """A true range wandering more than max_spread_m inside the window never locks."""
    cal = _gated()
    for t in range(0, 120, 2):
        true_range_m = 300.0 + (t % 4)  # 300, 302, 300, ...: a 2 m spread
        assert cal.add_sample('069', _delta_us(78000.0, true_range_m), true_range_m, C_MPS, float(t)) is False
    assert cal.offset_for('069')[1] is OffsetSource.AUTO_PROVISIONAL


def test_gate_takes_the_median_of_the_stable_window_only() -> None:
    """An early bad offset (unconverged GPS) has left the window by the time it locks."""
    cal = _gated()
    # The modems are 300 m apart; an unconverged GPS first says 308 m.
    cal.add_sample('069', _delta_us(78000.0, 300.0), 308.0, C_MPS, 0.0)
    locks = {t: cal.add_sample('069', _delta_us(78000.0, 300.0), 300.0, C_MPS, float(t)) for t in range(10, 44, 2)}
    # The 308 m sample keeps the spread over 0.5 m until it leaves the window at 40 s.
    assert [t for t, locked in locks.items() if locked] == [40]
    assert cal.offset_for('069') == (pytest.approx(78000.0), OffsetSource.AUTO_LOCKED)


def test_gate_needs_both_limits() -> None:
    """Half a gate is a mistake: say so at construction."""
    with pytest.raises(ValueError, match='both'):
        OffsetCalibrator(CONFIGURED_US, min_samples=2, stable_window_s=30.0, max_spread_m=None)


def test_gated_pair_says_why_it_is_not_locking() -> None:
    """Past min_samples but not yet stable, the log says what it waits for."""
    cal = _gated()
    log = RecordingLogger()
    for t in (0.0, 2.0, 4.0):
        calibrated_offset_us(cal, log, 'leader 007', '003', '069',
                             _delta_us(78000.0, 300.0), 300.0, C_MPS, t)
    assert log.said('info', 'not locking until the true range stays within 0.5 m for 30 s')
