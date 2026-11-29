"""Pure tests for tuper_owtt/owtt_follower.py: pairing, frozen leaders, ranges, offsets, holdover."""

import pytest

from serial_ping_pkg.common.dccl_codec import pack_pose
from serial_ping_pkg.common.geo import offset_latlon
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator
from serial_ping_pkg.tuper_owtt.owtt_follower import IgnorePpsPhase, OwttFollower

C_MPS = 1500.0
CONFIGURED_US = 79500.0
TRUE_OFFSET_US = 78000.0
HERE = (59.0, 18.0)
# 500 m away (300 m E, 400 m N): every sample sees a 500 m true range.
THERE = offset_latlon(*HERE, 300.0, 400.0)
DELTA_US = TRUE_OFFSET_US + 500.0 / C_MPS * 1e6


class _Log:
    """Stands in for the node's logger; keeps (level, message) and takes rclpy's throttle keyword."""

    def __init__(self) -> None:
        """Start with nothing said."""
        self.lines: list[tuple[str, str]] = []

    def __getattr__(self, level: str):
        """debug / info / warn / error all record; throttle_duration_sec is ignored."""
        def log(message: str, throttle_duration_sec: float = 0.0) -> None:
            self.lines.append((level, message))
        return log

    def said(self, level: str, text: str) -> bool:
        """True when some ``level`` line contains ``text``."""
        return any(lv == level and text in message for lv, message in self.lines)


def _follower(log: _Log, **overrides: object) -> OwttFollower:
    config = dict(
        own_modem_id='003', max_range_m=4500.0, auto_calibrate=True,
        offset_calibrator=OffsetCalibrator(CONFIGURED_US, min_samples=2), sound_velocity=C_MPS,
        ignore_pps_after_s=0, logger=log)
    config.update(overrides)
    return OwttFollower(**config)


def _frame(modem: str, latlon: tuple[float, float]) -> bytes:
    body = b'T04|003A|P|' + pack_pose(*latlon)
    return b'#B' + modem.encode() + f'{len(body):02d}'.encode() + body


def test_broadcast_publishes_the_leader_and_pairs_the_next_delta() -> None:
    """A pose broadcast gives the position; the delta after it is that leader's range."""
    follower = _follower(_Log(), auto_calibrate=False)
    modem, lat, lon = follower.on_broadcast(_frame('007', THERE))
    assert modem == '007' and (lat, lon) == pytest.approx(THERE, abs=1e-7)
    assert follower.on_delta(CONFIGURED_US + 1e6, lambda: HERE) == ('007', pytest.approx(C_MPS))


def test_delta_before_any_broadcast_has_no_range_and_says_so() -> None:
    log = _Log()
    assert _follower(log).on_delta(DELTA_US, lambda: HERE) is None
    assert log.said('warn', 'no preceding broadcast')


def test_a_broadcast_without_a_pose_still_pairs_the_delta() -> None:
    """ASCII after the envelope is not a position, but the delta still belongs to that modem."""
    log = _Log()
    follower = _follower(log, auto_calibrate=False)
    assert follower.on_broadcast(b'#B00714T04|003A|P|1,2') is None
    assert log.said('warn', 'No Pose in broadcast from 007')
    assert follower.on_delta(CONFIGURED_US + 1e5, lambda: HERE)[0] == '007'


def test_frozen_leader_holds_back_position_and_range_until_it_moves() -> None:
    """The third identical position is frozen: no position, no range; a new one resumes both."""
    log = _Log()
    follower = _follower(log, auto_calibrate=False)
    for k in range(2):
        assert follower.on_broadcast(_frame('007', THERE)) is not None
        assert follower.on_delta(CONFIGURED_US + 1e5, lambda: HERE) is not None
    assert follower.on_broadcast(_frame('007', THERE)) is None
    assert log.said('warn', 'GPS position frozen')
    assert follower.on_delta(CONFIGURED_US + 1e5, lambda: HERE) is None
    moved = offset_latlon(*THERE, 1.0, 0.0)
    assert follower.on_broadcast(_frame('007', moved)) is not None
    assert log.said('info', 'position updating again')
    assert follower.on_delta(CONFIGURED_US + 1e5, lambda: HERE) is not None


def test_unphysical_range_is_dropped_with_a_reason() -> None:
    """Zero/negative or beyond max_range_m: no range, a warning."""
    log = _Log()
    follower = _follower(log, auto_calibrate=False, max_range_m=1000.0)
    follower.on_broadcast(_frame('007', THERE))
    assert follower.on_delta(CONFIGURED_US - 10.0, lambda: HERE) is None
    assert follower.on_delta(CONFIGURED_US + 1e6, lambda: HERE) is None
    assert log.said('warn', 'dropping unphysical range')


def test_auto_cal_locks_and_then_stops_asking_tf() -> None:
    """Two GPS-truth samples lock the offset; tf is not asked for the own modem after that."""
    log = _Log()
    follower = _follower(log)
    asked = []

    def own_modem() -> tuple[float, float]:
        asked.append(1)
        return HERE

    ranges = []
    for k in range(4):
        follower.on_broadcast(_frame('007', offset_latlon(*THERE, 0.0, 0.01 * k)))
        ranges.append(follower.on_delta(DELTA_US, own_modem)[1])
    assert len(asked) == 2
    assert log.said('info', 'Locked.')
    assert ranges[-1] == pytest.approx(500.0, abs=0.05)


def test_without_own_modem_position_the_configured_offset_is_used() -> None:
    """tf has nothing yet: no sample, the configured offset."""
    follower = _follower(_Log())
    follower.on_broadcast(_frame('007', THERE))
    _, range_m = follower.on_delta(CONFIGURED_US + 1e5, lambda: None)
    assert range_m == pytest.approx(150.0)


def test_holdover_clear_then_arm_then_done() -> None:
    """=0 first, its ack sends =N, N's ack arms it; retries re-send what is waiting."""
    follower = _follower(_Log(), ignore_pps_after_s=600)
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
    log = _Log()
    off = _follower(log)
    assert off.start_holdover() is None and off.holdover_phase is IgnorePpsPhase.IDLE
    on = _follower(log, ignore_pps_after_s=600)
    on.start_holdover()
    assert on.on_holdover_ack('#IGNOREPPSAFTER,ERROR') is None
    assert on.on_holdover_ack('#IGNOREPPSAFTER,x') is None
    assert on.holdover_phase is IgnorePpsPhase.CLEAR
    assert log.said('warn', 'Ignore-PPS ACK unexpected') and log.said('warn', 'Ignore-PPS ACK parse failed')
    assert not on.is_holdover_ack('#I412000')
