"""Pure tests for tuper_owtt/owtt_follower.py: pairing, frozen leaders, ranges, offsets, holdover."""

import pytest

from serial_ping_pkg.common.dccl_codec import pack_pose
from serial_ping_pkg.common.geo import offset_latlon
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator, OffsetSource
from serial_ping_pkg.tuper_owtt.owtt_follower import IgnorePpsPhase, OwttFollower
from serial_ping_pkg.tuper_owtt.ping_calibration import PingOffsetSampler
from serial_ping_pkg.common.broadcast_slot import BroadcastSlot
from succorfish_driver.nm3_frame import parse

from recording_logger import RecordingLogger

C_MPS = 1500.0
CONFIGURED_US = 79500.0
TRUE_OFFSET_US = 78000.0
HERE = (59.0, 18.0)
# 500 m away (300 m E, 400 m N): every sample sees a 500 m true range.
THERE = offset_latlon(*HERE, 300.0, 400.0)
DELTA_US = TRUE_OFFSET_US + 500.0 / C_MPS * 1e6



def _ungated() -> OffsetCalibrator:
    """Lock after two samples, with no hAcc or offset-agreement gate."""
    return OffsetCalibrator(CONFIGURED_US, min_samples=2, max_hacc_m=None, max_offset_mad_us=None)

def _follower(log: RecordingLogger, **overrides: object) -> OwttFollower:
    config = dict(
        own_modem_id='003', max_range_m=4500.0, auto_calibrate=True,
        offset_calibrator=_ungated(), sound_velocity=C_MPS,
        ignore_pps_after_s=0, logger=log)
    config.update(overrides)
    return OwttFollower(**config)


def _frame(modem: str, latlon: tuple[float, float], depth: float | None = None) -> bytes:
    body = b'T04|003A|P|' + pack_pose(*latlon, depth=depth)
    return b'#B' + modem.encode() + f'{len(body):02d}'.encode() + body


def test_broadcast_publishes_the_leader_and_pairs_the_next_delta() -> None:
    """A pose broadcast gives the position; the delta after it is that leader's range."""
    follower = _follower(RecordingLogger(), auto_calibrate=False)
    modem, position = follower.on_broadcast(_frame('007', THERE))
    assert modem == '007' and (position.lat, position.lon) == pytest.approx(THERE, abs=1e-7)
    assert position.depth is None
    assert follower.on_delta(CONFIGURED_US + 1e6, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None) == ('007', pytest.approx(C_MPS))


def test_delta_before_any_broadcast_has_no_range_and_says_so() -> None:
    log = RecordingLogger()
    assert _follower(log).on_delta(DELTA_US, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None) is None
    assert log.said('warning', 'no preceding broadcast')


def test_a_broadcast_without_a_pose_still_pairs_the_delta() -> None:
    """ASCII after the envelope is not a position, but the delta still belongs to that modem."""
    log = RecordingLogger()
    follower = _follower(log, auto_calibrate=False)
    assert follower.on_broadcast(b'#B00714T04|003A|P|1,2') is None
    assert log.said('warning', 'No Pose in broadcast from 007')
    assert follower.on_delta(CONFIGURED_US + 1e5, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None)[0] == '007'


def test_frozen_leader_holds_back_position_and_range_until_it_moves() -> None:
    """The third identical position is frozen: no position, no range; a new one resumes both."""
    log = RecordingLogger()
    follower = _follower(log, auto_calibrate=False)
    for k in range(2):
        assert follower.on_broadcast(_frame('007', THERE)) is not None
        assert follower.on_delta(CONFIGURED_US + 1e5, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None) is not None
    assert follower.on_broadcast(_frame('007', THERE)) is None
    assert log.said('warning', 'GPS position frozen')
    assert follower.on_delta(CONFIGURED_US + 1e5, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None) is None
    moved = offset_latlon(*THERE, 1.0, 0.0)
    assert follower.on_broadcast(_frame('007', moved)) is not None
    assert log.said('info', 'position updating again')
    assert follower.on_delta(CONFIGURED_US + 1e5, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None) is not None


def test_unphysical_range_is_dropped_with_a_reason() -> None:
    """Zero/negative or beyond max_range_m: no range, a warning."""
    log = RecordingLogger()
    follower = _follower(log, auto_calibrate=False, max_range_m=1000.0)
    follower.on_broadcast(_frame('007', THERE))
    assert follower.on_delta(CONFIGURED_US - 10.0, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None) is None
    assert follower.on_delta(CONFIGURED_US + 1e6, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None) is None
    assert log.said('warning', 'dropping unphysical range')


def test_auto_cal_locks_and_then_stops_asking_tf() -> None:
    """Two GPS-truth samples lock the offset; tf is not asked for the own modem after that."""
    log = RecordingLogger()
    follower = _follower(log)
    asked = []

    def own_modem() -> tuple[float, float]:
        asked.append(1)
        return HERE

    ranges = []
    for k in range(4):
        follower.on_broadcast(_frame('007', offset_latlon(*THERE, 0.0, 0.01 * k)))
        ranges.append(follower.on_delta(DELTA_US, 0.0, own_modem, own_depth_m=None, own_hacc_m=None)[1])
    assert len(asked) == 2
    assert log.said('info', 'Locked.')
    assert ranges[-1] == pytest.approx(500.0, abs=0.05)


def test_auto_cal_uses_the_slant_range_through_the_leader_depth() -> None:
    """A leader 400 m away horizontally at 300 m depth is 500 m away: the offset locks true."""
    follower = _follower(RecordingLogger())
    flat = offset_latlon(*HERE, 0.0, 400.0)
    for k in range(3):
        follower.on_broadcast(_frame('007', offset_latlon(*flat, 0.0, 0.01 * k), depth=300.0))
        _, range_m = follower.on_delta(DELTA_US, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None)
    assert range_m == pytest.approx(500.0, abs=0.05)


def test_auto_cal_uses_the_slant_range_from_a_submerged_follower() -> None:
    """A follower at 300 m depth and a surface leader 400 m away horizontally are 500 m apart."""
    follower = _follower(RecordingLogger())
    flat = offset_latlon(*HERE, 0.0, 400.0)
    for k in range(3):
        follower.on_broadcast(_frame('007', offset_latlon(*flat, 0.0, 0.01 * k)))
        _, range_m = follower.on_delta(DELTA_US, 0.0, lambda: HERE, own_depth_m=300.0, own_hacc_m=None)
    assert range_m == pytest.approx(500.0, abs=0.05)


def test_without_own_modem_position_the_configured_offset_is_used() -> None:
    """tf has nothing yet: no sample, the configured offset."""
    follower = _follower(RecordingLogger())
    follower.on_broadcast(_frame('007', THERE))
    _, range_m = follower.on_delta(CONFIGURED_US + 1e5, 0.0, lambda: None, own_depth_m=None, own_hacc_m=None)
    assert range_m == pytest.approx(150.0)


def test_holdover_clear_then_arm_then_done() -> None:
    """=0 first, its ack sends =N, N's ack arms it; retries re-send what is waiting."""
    follower = _follower(RecordingLogger(), ignore_pps_after_s=600)
    assert follower.start_holdover() == '$ZIGNOREPPSAFTER=0'
    assert follower.holdover_phase is IgnorePpsPhase.CLEAR
    assert follower.holdover_retry() == '$ZIGNOREPPSAFTER=0'
    assert follower.is_holdover_ack('#IGNOREPPSAFTER,0')
    assert follower.on_holdover_ack('#IGNOREPPSAFTER,0') == '$ZIGNOREPPSAFTER=600'
    assert follower.holdover_phase is IgnorePpsPhase.ARM
    assert follower.holdover_retry() == '$ZIGNOREPPSAFTER=600'
    assert follower.on_holdover_ack('#IGNOREPPSAFTER,7') is None          # status only
    assert follower.holdover_phase is IgnorePpsPhase.ARM
    assert follower.on_holdover_ack('#IGNOREPPSAFTER,600') is None
    assert follower.holdover_phase is IgnorePpsPhase.DONE
    assert follower.holdover_retry() is None


def test_holdover_off_and_bad_acks() -> None:
    """N = 0 sends nothing; ERROR and junk acks change nothing and are logged."""
    log = RecordingLogger()
    off = _follower(log)
    assert off.start_holdover() is None and off.holdover_phase is IgnorePpsPhase.IDLE
    on = _follower(log, ignore_pps_after_s=600)
    on.start_holdover()
    assert on.on_holdover_ack('#IGNOREPPSAFTER,ERROR') is None
    assert on.on_holdover_ack('#IGNOREPPSAFTER,x') is None
    assert on.holdover_phase is IgnorePpsPhase.CLEAR
    assert log.said('warning', 'Ignore-PPS ACK unexpected') and log.said('warning', 'Ignore-PPS ACK parse failed')
    assert not on.is_holdover_ack('#I412000')


def test_auto_cal_waits_for_the_own_hacc_and_takes_samples_while_moving() -> None:
    """A float fix (hAcc 2 m) gives no samples; once hAcc is 0.1 m, a moving pair locks on the true offset."""
    log = RecordingLogger()
    follower = _follower(log, offset_calibrator=OffsetCalibrator(
        CONFIGURED_US, min_samples=3, max_hacc_m=0.5, max_offset_mad_us=100.0))
    sources = []
    for k in range(8):
        # The leader moves 5 m per broadcast; each delta matches its true range.
        leader = offset_latlon(*HERE, 300.0, 400.0 + 5.0 * k)
        true_range_m = (300.0 ** 2 + (400.0 + 5.0 * k) ** 2) ** 0.5
        hacc_m = 2.0 if k < 3 else 0.1
        follower.on_broadcast(_frame('007', leader))
        follower.on_delta(
            TRUE_OFFSET_US + true_range_m / C_MPS * 1e6,
            0.0,
            lambda: HERE,
            own_depth_m=None,
            own_hacc_m=hacc_m,
        )
        sources.append(follower.offset_calibrator.offset_for()[1])
    # Three float broadcasts: configured; then three good ones lock.
    assert sources[:3] == [OffsetSource.CONFIG] * 3
    assert sources[5] is OffsetSource.AUTO_LOCKED
    assert follower.offset_calibrator.offset_for()[0] == pytest.approx(TRUE_OFFSET_US, abs=20.0)  # DCCL lat/lon: ~1 cm
    assert log.said('warning', 'Own hAcc 2.00 m is over 0.5 m')
    assert log.said('info', 'own hAcc 0.10 m')


def test_auto_cal_is_off_without_own_odometry() -> None:
    """With the hAcc gate and no odometry, the follower stays on the configured offset and says why."""
    log = RecordingLogger()
    follower = _follower(log, offset_calibrator=OffsetCalibrator(
        CONFIGURED_US, min_samples=1, max_hacc_m=0.5, max_offset_mad_us=100.0))
    follower.on_broadcast(_frame('007', THERE))
    follower.on_delta(DELTA_US, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None)
    assert follower.offset_calibrator.offset_for() == (CONFIGURED_US, OffsetSource.CONFIG)
    assert log.said('warning', 'No usable own position accuracy')


@pytest.mark.parametrize('configured_us', [CONFIGURED_US, 400000.0])
def test_ping_truth_locks_with_no_own_position_and_frozen_leader(configured_us: float) -> None:
    """With a ping sampler the follower locks on the true offset while tf never answers.

    Leader 001 keys every 4 s at 100 m, standing still (its position freezes after three
    broadcasts, so its ranges are held back); follower 003 is the only one that pings, so every slot is its turn, and
    the modem answers at once. A configured offset of 400 ms makes every range negative
    and dropped: the ping still runs, since it is what corrects that.
    """
    log = RecordingLogger()
    sampler = PingOffsetSampler(BroadcastSlot(interval_s=4, offset_s=0.0), '003', ('003',), log)
    follower = _follower(log, ping_sampler=sampler, offset_calibrator=OffsetCalibrator(
        configured_us, min_samples=2, max_hacc_m=0.5, max_offset_mad_us=100.0))
    flight_us = 100.0 / C_MPS * 1e6
    for index in range(450_000_000, 450_000_020):
        follower.on_broadcast(_frame('001', THERE))
        stamp_s = index * 4.0 + 0.7 + flight_us * 1e-6
        follower.on_delta(TRUE_OFFSET_US + flight_us, stamp_s, lambda: None, own_depth_m=None, own_hacc_m=None)
        ping = follower.ping_command(stamp_s)
        if ping is not None:
            sampler.on_range_reply(parse(f'#R001T{round(flight_us / 31.25):05d}'), ping[1] + 0.35)
    assert follower.offset_calibrator.offset_for() == (pytest.approx(TRUE_OFFSET_US, abs=20.0), OffsetSource.AUTO_LOCKED)
    assert log.said('info', 'from the last 2 ping samples')
    assert not log.said('warning', 'auto-cal paused')


def test_gps_truth_never_pings() -> None:
    follower = _follower(RecordingLogger())
    follower.on_broadcast(_frame('007', THERE))
    follower.on_delta(DELTA_US, 0.0, lambda: HERE, own_depth_m=None, own_hacc_m=None)
    assert follower.ping_command(0.0) is None
