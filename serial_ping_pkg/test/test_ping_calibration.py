"""Pure tests for tuper_owtt/ping_calibration.py: the bracket, its gates, failures and the ping turn."""

import pytest
from succorfish_driver.nm3_frame import PING_TICK_S, parse

from serial_ping_pkg.common.broadcast_slot import BroadcastSlot
from serial_ping_pkg.tuper_owtt.ping_calibration import DeltaSample, PingOffsetSampler, bracketed_offset_us

from recording_logger import RecordingLogger

C_MPS = 1500.0
TRUE_OFFSET_US = 78000.0
CONFIGURED_US = 79500.0
# One leader keying every 4 s, as stick bringup runs it alone.
INTERVAL_S = 4
# The #I reaches the host this long after the key, plus the flight (HIL 2026-11-30).
I_AFTER_KEY_S = 0.70
# A UTC second on the schedule, slot index 450000000.
T0_S = 1_800_000_000.0
# Exchange timeline as the NM3 runs it, independent of the module's: host to
# TX 17 ms, two 105 ms packets, 8 ms turnaround, 14 ms #R line.
EXCHANGE_FIXED_S = 0.017 + 0.105 + 0.008 + 0.105 + 0.014
# The ping's legs centre this long plus the flight after the host line.
PING_MID_AFTER_SEND_S = 0.017 + (0.105 + 0.008) / 2
# A delta is placed halfway through its flight. Whoever really moved, that is
# off by at most v * tau / 2: 0.9 m/s * 0.167 s at 500 m is 0.15 m, 100 us,
# plus one tick.
WHO_MOVES_TOL_US = 0.9 * (500.0 / C_MPS / 2) / C_MPS * 1e6 + PING_TICK_S * 1e6


def _sampler(
    log: RecordingLogger,
    own_modem_id: str = '003',
    ping_modem_ids: tuple[str, ...] = ('003',),
) -> PingOffsetSampler:
    return PingOffsetSampler(
        BroadcastSlot(interval_s=INTERVAL_S, offset_s=0.0), own_modem_id, ping_modem_ids, log)


class _Leader:
    """Leader 001 at ``range_m`` metres now, the range changing ``rate_mps``."""

    def __init__(self, range_m: float, rate_mps: float) -> None:
        self.range_m = range_m
        self.rate_mps = rate_mps

    def flight_s(self, at_s: float) -> float:
        return (self.range_m + self.rate_mps * (at_s - T0_S)) / C_MPS

    def delta(self, key_s: float, ranged_at: float = 0.5) -> tuple[float, float]:
        """The #I of the broadcast keyed at ``key_s``: (delta_us, stamp_s).

        The range it measures is the one ``ranged_at`` of the way through the
        flight: 0 when only the leader moves, 1 when only the follower does.
        """
        flight_s = self.flight_s(key_s + 0.04)
        for _ in range(5):
            flight_s = self.flight_s(key_s + 0.04 + ranged_at * flight_s)
        return TRUE_OFFSET_US + flight_s * 1e6, key_s + I_AFTER_KEY_S + flight_s

    def reply(self, send_s: float) -> tuple[bytes, float]:
        """The #R for a $P001 sent at ``send_s``, and its stamp."""
        # The ping measures the range at the middle of its two legs.
        flight_s = self.flight_s(send_s + PING_MID_AFTER_SEND_S)
        for _ in range(5):
            flight_s = self.flight_s(send_s + PING_MID_AFTER_SEND_S + flight_s)
        ticks = round(flight_s / PING_TICK_S)
        return f'#R001T{ticks:05d}'.encode(), send_s + EXCHANGE_FIXED_S + 2 * flight_s


def _heard_before(sampler: PingOffsetSampler, leader: _Leader, key_s: float) -> None:
    """The leader's broadcast one period before ``key_s``: a ping waits until the period is known."""
    sampler.on_delta('001', *leader.delta(key_s - INTERVAL_S), CONFIGURED_US, C_MPS)


def _ping_round(sampler: PingOffsetSampler, leader: _Leader, key_s: float) -> float | None:
    """One broadcast heard, the ping it allows answered, and the next broadcast: the sample that closes."""
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    assert sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS) is None
    command, send_s = sampler.ping_command(stamp_s, locked=False)
    assert command == '$P001'
    frame, reply_s = leader.reply(send_s)
    sampler.on_range_reply(parse(frame), reply_s)
    delta_us, stamp_s = leader.delta(key_s + INTERVAL_S)
    return sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)


def _turn_key_s(after_s: float = T0_S) -> float:
    """The first key at or after ``after_s``. One follower's list is just itself, so every slot is its turn."""
    index = int(after_s // INTERVAL_S)
    if index * INTERVAL_S < after_s:
        index += 1
    return float(index * INTERVAL_S)


def test_bracketed_offset_interpolates_to_the_ping() -> None:
    """A quarter of the way along the bracket: a quarter of the delta change, minus the ping's flight."""
    before, after = DeltaSample(10.0, 78100.0), DeltaSample(14.0, 78500.0)
    assert bracketed_offset_us(before, after, 11.0, 200.0) == pytest.approx(78000.0)


@pytest.mark.parametrize('range_m, rate_mps', [(100.0, 0.0), (100.0, 0.9), (30.0, -0.9), (500.0, 0.5)])
def test_a_moving_leader_gives_the_true_offset(range_m: float, rate_mps: float) -> None:
    """Range rate under 1 m/s at 30–500 m: the sample is the true offset within one tick (31 us)."""
    sampler = _sampler(RecordingLogger())
    offset_us = _ping_round(sampler, _Leader(range_m, rate_mps), _turn_key_s())
    assert offset_us == pytest.approx(TRUE_OFFSET_US, abs=PING_TICK_S * 1e6)


@pytest.mark.parametrize('ranged_at', [0.0, 1.0])
def test_who_moves_is_off_by_at_most_half_the_flight(ranged_at: float) -> None:
    """A delta is placed halfway through its flight: at 500 m and 0.9 m/s that is at most 0.9 * 0.167 s = 100 us."""
    leader = _Leader(500.0, 0.9)
    sampler = _sampler(RecordingLogger())
    key_s = _turn_key_s()
    sampler.on_delta('001', *leader.delta(key_s - INTERVAL_S, ranged_at), CONFIGURED_US, C_MPS)
    delta_us, stamp_s = leader.delta(key_s, ranged_at)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    _, send_s = sampler.ping_command(stamp_s, locked=False)
    frame, reply_s = leader.reply(send_s)
    sampler.on_range_reply(parse(frame), reply_s)
    delta_us, stamp_s = leader.delta(key_s + INTERVAL_S, ranged_at)
    offset_us = sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    assert offset_us == pytest.approx(TRUE_OFFSET_US, abs=WHO_MOVES_TOL_US)


def test_the_range_rate_gate_drops_a_fast_bracket_and_says_so() -> None:
    log = RecordingLogger()
    assert _ping_round(_sampler(log), _Leader(100.0, 1.5), _turn_key_s()) is None
    assert log.said('info', 'range changing 1.50 m/s, over 1.0 m/s')


def _answered_ping(sampler: PingOffsetSampler, leader: _Leader, key_s: float) -> None:
    for k in (-1, 0):
        sampler.on_delta('001', *leader.delta(key_s + k * INTERVAL_S), CONFIGURED_US, C_MPS)
    _, stamp_s = leader.delta(key_s)
    _, send_s = sampler.ping_command(stamp_s, locked=False)
    frame, reply_s = leader.reply(send_s)
    sampler.on_range_reply(parse(frame), reply_s)


def test_the_key_after_the_deaf_window_still_closes() -> None:
    """Two periods on is the first key after the modem's 4 s #TO. The sample counts."""
    sampler = _sampler(RecordingLogger())
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _answered_ping(sampler, leader, key_s)
    assert sampler.on_delta('001', *leader.delta(key_s + 2 * INTERVAL_S), CONFIGURED_US, C_MPS) is not None


def test_a_later_key_is_a_missed_broadcast() -> None:
    """Three periods on is past that key. The sample is dropped."""
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _answered_ping(sampler, leader, key_s)
    assert sampler.on_delta('001', *leader.delta(key_s + 3 * INTERVAL_S), CONFIGURED_US, C_MPS) is None
    assert log.said('info', 'a missed broadcast')


def test_a_leader_heard_once_is_not_pinged_yet() -> None:
    """One delta gives no period to check a bracket against, so the first turn after startup waits."""
    sampler = _sampler(RecordingLogger())
    delta_us, stamp_s = _Leader(100.0, 0.0).delta(_turn_key_s())
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    assert sampler.ping_command(stamp_s, locked=False) is None


def test_ping_ids_share_the_slots() -> None:
    """003 and 004 on one list take alternate slots and together hit every slot. 003 and 005 do not share one."""
    leader = _Leader(100.0, 0.0)
    first = int(T0_S // INTERVAL_S)

    def turns(own: str, ids: tuple[str, ...]) -> list[int]:
        sampler = _sampler(RecordingLogger(), own, ids)
        for earlier in (first - 2, first - 1):
            sampler.on_delta('001', *leader.delta(float(earlier * INTERVAL_S)), CONFIGURED_US, C_MPS)
        taken = []
        for index in range(first, first + 10):
            delta_us, stamp_s = leader.delta(float(index * INTERVAL_S))
            sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
            if sampler.ping_command(stamp_s, locked=False) is not None:
                taken.append(index % len(ids))
                sampler.on_ping_timeout()
        return taken

    pair = ('003', '004')
    a, b = turns('003', pair), turns('004', pair)
    assert a == [0] * 5 and b == [1] * 5
    odds = ('003', '005')
    assert turns('003', odds) == [0] * 5 and turns('005', odds) == [1] * 5


def test_one_follower_pings_every_slot() -> None:
    sampler = _sampler(RecordingLogger())
    leader = _Leader(100.0, 0.0)
    first = int(T0_S // INTERVAL_S)
    pinged = []
    for index in range(first, first + 4):
        delta_us, stamp_s = leader.delta(float(index * INTERVAL_S))
        sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
        if sampler.ping_command(stamp_s, locked=False) is not None:
            pinged.append(index)
            sampler.on_ping_timeout()
    # The first slot has no period yet, so it waits. The next three all ping.
    assert pinged == [first + 1, first + 2, first + 3]


def test_the_delta_that_closes_a_ping_does_not_start_another() -> None:
    """An answered ping: the next #I closes it and stays quiet. The one after pings."""
    sampler = _sampler(RecordingLogger())
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    command, send_s = sampler.ping_command(stamp_s, locked=False)
    assert command == '$P001'
    frame, reply_s = leader.reply(send_s)
    sampler.on_range_reply(parse(frame), reply_s)
    delta_us, stamp_s = leader.delta(key_s + INTERVAL_S)
    assert sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS) is not None
    assert sampler.ping_command(stamp_s, locked=False) is None
    delta_us, stamp_s = leader.delta(key_s + 2 * INTERVAL_S)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    assert sampler.ping_command(stamp_s, locked=False) is not None


def test_after_lock_it_pings_one_turn_in_seven() -> None:
    sampler = _sampler(RecordingLogger())
    leader = _Leader(100.0, 0.0)
    pinged = []
    first = int(T0_S // INTERVAL_S)
    for index in range(first, first + 70):
        delta_us, stamp_s = leader.delta(float(index * INTERVAL_S))
        sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
        if sampler.ping_command(stamp_s, locked=True) is not None:
            pinged.append(index)
            sampler.on_ping_timeout()
    assert len(pinged) == 10 and all(index % 7 == 0 for index in pinged)
    two = _sampler(RecordingLogger(), '004', ('003', '004'))
    pinged = []
    for index in range(first, first + 28):
        delta_us, stamp_s = leader.delta(float(index * INTERVAL_S))
        two.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
        if two.ping_command(stamp_s, locked=True) is not None:
            pinged.append(index)
            two.on_ping_timeout()
    assert pinged and all(index % 14 == 1 for index in pinged)


def test_the_ping_waits_out_the_broadcast_and_ends_before_the_next() -> None:
    """An #I heard early in the busy window: the ping goes when it ends, never into the next slot."""
    sampler = _sampler(RecordingLogger())
    key_s = _turn_key_s()
    _heard_before(sampler, _Leader(100.0, 0.0), key_s)
    sampler.on_delta('001', TRUE_OFFSET_US + 66667.0, key_s + 0.2, CONFIGURED_US, C_MPS)
    _, send_s = sampler.ping_command(key_s + 0.2, locked=False)
    # Nothing heard yet: the busy window is the 33-byte holdover pose's, 0.858 s.
    assert send_s == pytest.approx(key_s + 0.858, abs=1e-3)
    # The same #I handled late in the slot: too late for a whole exchange, no ping.
    late = _sampler(RecordingLogger())
    _heard_before(late, _Leader(100.0, 0.0), key_s)
    late.on_delta('001', TRUE_OFFSET_US + 66667.0, key_s + 0.2, CONFIGURED_US, C_MPS)
    assert late.ping_command(key_s + 3.6, locked=False) is None


def test_a_leader_too_far_for_the_slot_is_not_pinged_and_said_once() -> None:
    """At interval 2 a 0.6 s flight leaves no room for the exchange."""
    log = RecordingLogger()
    sampler = PingOffsetSampler(BroadcastSlot(interval_s=2, offset_s=0.0), '003', ('003',), log)
    for index in (900000002, 900000003, 900000008):
        key_s = index * 2.0
        sampler.on_delta('001', CONFIGURED_US + 600000.0, key_s + 1.3, CONFIGURED_US, C_MPS)
        assert sampler.ping_command(key_s + 1.3, locked=False) is None
    assert len([m for m in log.messages('warning') if 'not pinging it' in m]) == 1


def test_a_timeout_gives_no_sample_and_five_say_the_leader_does_not_answer() -> None:
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    for n in range(5):
        delta_us, stamp_s = leader.delta(key_s + n * INTERVAL_S)
        assert sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS) is None
        assert sampler.ping_command(stamp_s, locked=False) is not None
        sampler.on_ping_timeout()
    assert log.said('warning', 'Leader 001 does not answer pings (5 in a row)')


def test_a_reply_from_another_address_is_ignored_and_the_ping_stays_in_flight() -> None:
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    _, send_s = sampler.ping_command(stamp_s, locked=False)
    sampler.on_range_reply(parse(b'#R002T02133'), send_s + 0.38)
    assert log.said('debug', '#R from 002 answers no ping of ours')
    # The right one still counts.
    frame, reply_s = leader.reply(send_s)
    sampler.on_range_reply(parse(frame), reply_s)
    assert sampler.on_delta('001', *leader.delta(key_s + INTERVAL_S), CONFIGURED_US, C_MPS) == pytest.approx(
        TRUE_OFFSET_US, abs=PING_TICK_S * 1e6)


def test_a_timer_that_fires_late_does_not_make_a_prompt_reply_look_late() -> None:
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    _, send_s = sampler.ping_command(stamp_s, locked=False)
    # The slot allowed the send here. The timer wrote the bytes 0.6 s later.
    went_out_s = send_s + 0.6
    sampler.note_sent(went_out_s)
    frame, reply_s = leader.reply(went_out_s)
    sampler.on_range_reply(parse(frame), reply_s)
    assert not log.said('info', 'later than the exchange takes')
    assert sampler.on_delta('001', *leader.delta(key_s + INTERVAL_S), CONFIGURED_US, C_MPS) == pytest.approx(
        TRUE_OFFSET_US, abs=PING_TICK_S * 1e6)


def test_another_modems_echo_does_not_move_our_ping() -> None:
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    _, send_s = sampler.ping_command(stamp_s, locked=False)
    sampler.note_sent(send_s)
    sampler.note_sent(send_s + 1.2, echo='$P099')
    frame, reply_s = leader.reply(send_s + 1.2)
    sampler.on_range_reply(parse(frame), reply_s)
    assert log.said('info', 'later than the exchange takes')


def test_the_echo_stamp_keeps_a_prompt_reply_after_a_queued_write() -> None:
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    _, send_s = sampler.ping_command(stamp_s, locked=False)
    sampler.note_sent(send_s)
    echo_s = send_s + 1.2
    sampler.note_sent(echo_s, echo='$P001')
    frame, reply_s = leader.reply(echo_s)
    sampler.on_range_reply(parse(frame), reply_s)
    assert not log.said('info', 'later than the exchange takes')
    assert sampler.on_delta('001', *leader.delta(key_s + INTERVAL_S), CONFIGURED_US, C_MPS) == pytest.approx(
        TRUE_OFFSET_US, abs=PING_TICK_S * 1e6)


def test_a_late_reply_is_dropped() -> None:
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    _, send_s = sampler.ping_command(stamp_s, locked=False)
    frame, reply_s = leader.reply(send_s)
    sampler.on_range_reply(parse(frame), reply_s + 0.5)
    assert log.said('info', 'later than the exchange takes; dropped')
    assert sampler.on_delta('001', *leader.delta(key_s + INTERVAL_S), CONFIGURED_US, C_MPS) is None


def test_after_a_modem_error_the_next_turn_counts_the_miss_and_pings_again() -> None:
    """The NM3 answers E to a ping it refused, and neither #R nor #TO follows: the next turn moves on."""
    log = RecordingLogger()
    sampler = _sampler(log)
    leader = _Leader(100.0, 0.0)
    key_s = _turn_key_s()
    _heard_before(sampler, leader, key_s)
    delta_us, stamp_s = leader.delta(key_s)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    assert sampler.ping_command(stamp_s, locked=False) is not None
    # No sample from the next delta, and the next own turn pings again.
    assert sampler.on_delta('001', *leader.delta(key_s + INTERVAL_S), CONFIGURED_US, C_MPS) is None
    # The refused ping stays in flight until the 4 s timeout, so the turn after that pings again.
    delta_us, stamp_s = leader.delta(key_s + 2 * INTERVAL_S)
    sampler.on_delta('001', delta_us, stamp_s, CONFIGURED_US, C_MPS)
    assert sampler.ping_command(stamp_s, locked=False) is not None


def test_our_turn_pings_the_known_leaders_in_order() -> None:
    """Two leaders already heard: this gap pings 001, the next gap pings 002."""
    sampler = _sampler(RecordingLogger())
    near = _Leader(100.0, 0.0)
    far = _Leader(80.0, 0.0)
    key_s = _turn_key_s()
    for modem_id, leader in (('001', near), ('002', far)):
        sampler.on_delta(modem_id, *leader.delta(key_s - 2 * INTERVAL_S), CONFIGURED_US, C_MPS)
        sampler.on_delta(modem_id, *leader.delta(key_s - INTERVAL_S), CONFIGURED_US, C_MPS)
    _, stamp_s = near.delta(key_s)
    command, _ = sampler.ping_command(stamp_s, locked=False)
    assert command == '$P001'
    sampler.on_ping_timeout()
    _, stamp_s = near.delta(key_s + INTERVAL_S)
    command, _ = sampler.ping_command(stamp_s, locked=False)
    assert command == '$P002'


def test_empty_ids() -> None:
    with pytest.raises(ValueError, match='empty'):
        PingOffsetSampler(BroadcastSlot(interval_s=4, offset_s=0.0), '003', (), RecordingLogger())


def test_duplicate_ids() -> None:
    with pytest.raises(ValueError, match='duplicate'):
        PingOffsetSampler(
            BroadcastSlot(interval_s=4, offset_s=0.0), '003', ('003', '003'), RecordingLogger())


def test_missing_own_id() -> None:
    with pytest.raises(ValueError, match='not in'):
        PingOffsetSampler(
            BroadcastSlot(interval_s=4, offset_s=0.0), '003', ('004',), RecordingLogger())
