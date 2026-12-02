"""Offset samples for the OWTT follower from the NM3 ping, with no GPS. No ROS.

The follower times each leader broadcast: the Teensy's ``#I`` delta is this
clock's offset plus the one-way flight. In its own slots it pings the leaders
it knows, one at a time, whichever exchange fits before the next broadcast.
The modem answers ``#R<id>T<ticks>``, the one-way flight in ``PING_TICK_S``
counts. So at the ping's time::

    offset_us = delta_us - ticks * PING_TICK_S * 1e6

Both terms are times: no sound speed and no position goes in. The leader
moves between its broadcast and the ping, so the delta is interpolated to the
ping's time from that leader's deltas before and after it (the bracket).
Sound speed only enters the range-rate gate on the bracket.

``PingOffsetSampler`` decides when to ping (this follower's own broadcast
slots, and only if the whole exchange fits before the next broadcast), keeps
the one ping in flight, and closes each bracket. Every leader's samples go
to the one ``OffsetCalibrator``. Time is passed in, in ROS
clock seconds: the driver's frame stamps for ``#I`` and ``#R``, the node clock
for when to send.
"""

import math
from dataclasses import dataclass

from succorfish_driver.nm3_frame import PING_TICK_S, Nm3Frame, build_ping

from serial_ping_pkg.common.broadcast_slot import KEY_LATENCY_S, BroadcastSlot, quiet_at
from serial_ping_pkg.common.node_logger import NodeLogger

# One ping exchange, from the host's $P to the #R line (MRL wiki scope and
# Delphis user guide v4 section 5.2): the modem starts sending 17 ms after the
# host line, the request and the reply packets are 0.105 s each, the far modem
# answers 8 ms after the request ends, and the 13-byte #R line takes 14 ms at
# 9600 baud. HIL 2026-11-30 measured $P echo to #R in 237-240 ms at 0.2 ms flight.
_HOST_TO_TX_S = 0.017
_PING_PACKET_S = 0.105
_REPLY_TURNAROUND_S = 0.008
_RANGE_LINE_S = 0.014
# A reply later than the exchange predicts by more than this is not the
# answer to our ping (a late or foreign #R): it is dropped.
_REPLY_LATE_S = 0.15
# The exchange ends this long before the next broadcast, so the leader's $B
# never meets a modem busy with our ping.
_CLEAR_BEFORE_NEXT_SLOT_S = 0.1
# What the NM3 manual gives for #TO, which the sim uses too: a ping still
# unanswered after this is a miss even if the #TO line was lost.
_PING_TIMEOUT_S = 4.0
# After the offset locks, one of this follower's own turns in this many still
# sends a $P, to log drift. It does not move the lock.
_DRIFT_EVERY_OWN_TURNS = 7
# A bracket whose deltas change faster than this (m/s of range) is dropped:
# the interpolation error grows with the range rate (design table, 1 m/s is
# about 45 us at 100 m).
_MAX_RANGE_RATE_MPS = 1.0
# Misses in a row before the follower says a leader does not answer.
_MISSES_BEFORE_WARNING = 5
# Seconds between repeats of a "bracket dropped" line.
_DROPPED_LOG_PERIOD_S = 30.0


@dataclass(frozen=True)
class DeltaSample:
    """One ``#I`` delta (us) at the time the sound was halfway (ROS clock s)."""

    at_s: float
    delta_us: float


def bracketed_offset_us(before: DeltaSample, after: DeltaSample, ping_at_s: float, flight_us: float) -> float:
    """The offset (us) at ``ping_at_s``: the delta interpolated there, minus the ping's one-way flight (us).

    ``before`` and ``after`` are the same leader's deltas around the ping.
    """
    weight = (ping_at_s - before.at_s) / (after.at_s - before.at_s)
    return before.delta_us + weight * (after.delta_us - before.delta_us) - flight_us


def _ping_exchange_s(flight_s: float) -> float:
    """Seconds from the host's ``$P`` to the ``#R`` line, for a one-way flight of ``flight_s``."""
    return (_HOST_TO_TX_S + _PING_PACKET_S + flight_s + _REPLY_TURNAROUND_S
            + _PING_PACKET_S + flight_s + _RANGE_LINE_S)


def _ping_at_s(reply_s: float, flight_s: float) -> float:
    """When the ping measured the range, from the ``#R`` line's stamp ``reply_s``.

    The request leg is centred ``_HOST_TO_TX_S + flight_s / 2`` after the host
    line; the reply leg leaves a request packet and a turnaround after the
    request arrives, and is centred half a flight later. The ping stands for
    the middle of the two.
    """
    return (reply_s - _RANGE_LINE_S - _PING_PACKET_S - flight_s
            - (_PING_PACKET_S + _REPLY_TURNAROUND_S) / 2)


def _delta_at_s(slot_start_s: float, flight_s: float) -> float:
    """When a broadcast keyed at ``slot_start_s`` was halfway to us.

    The leader is where it was when it keyed, and the follower where it is when
    the sound arrives: halfway is off by at most half the flight.
    """
    return slot_start_s + KEY_LATENCY_S + flight_s / 2


@dataclass
class _LeaderPings:
    """One leader's deltas and the ping answer waiting for its bracket to close."""

    last: DeltaSample | None = None
    last_slot_index: int | None = None
    last_flight_s: float = 0.0
    # The shortest gap seen between two of its deltas: one leader period.
    period_s: float = math.inf
    # The delta before the answered ping, and the ping, until the next delta.
    bracket_start: DeltaSample | None = None
    ping_sent_s: float = 0.0
    ping_at_s: float = 0.0
    ping_flight_us: float = 0.0
    misses: int = 0


@dataclass(frozen=True)
class _PingInFlight:
    modem_id: str
    sent_s: float


class PingOffsetSampler:
    """When to ping which leader, and the offset sample each answered ping gives."""

    def __init__(
        self,
        slot: BroadcastSlot,
        own_modem_id: str,
        ping_modem_ids: tuple[str, ...],
        logger: NodeLogger,
    ) -> None:
        """Ping on ``slot`` when this id's index in ``ping_modem_ids`` is due.

        ``ping_modem_ids`` is every follower that sends ``$P``, this one
        included, the same list on each of them. Sorted, the index is the
        turn: one id pings every slot, and two ids take alternate slots.
        """
        ids = tuple(sorted(ping_modem_ids))
        if not ids:
            raise ValueError(
                'PingOffsetSampler: ping_modem_ids is empty. Pass the modem ids of the '
                'followers that send $P, this one included.')
        if len(ids) != len(set(ids)):
            raise ValueError(f'PingOffsetSampler: ping_modem_ids has a duplicate: {ping_modem_ids}.')
        if own_modem_id not in ids:
            raise ValueError(
                f'PingOffsetSampler: own modem {own_modem_id} is not in ping_modem_ids {ids}.')
        self.slot = slot
        self._ping_ids = ids
        self._own_index = ids.index(own_modem_id)
        self.logger = logger
        self.logger.info(
            f"Ping turns: {','.join(ids)}. This modem {own_modem_id} is index {self._own_index}.")
        self._leaders: dict[str, _LeaderPings] = {}
        # The NM3 tracks one ping at a time. The next one is the next known leader.
        self._in_flight: _PingInFlight | None = None
        self._ping_next = 0
        # The #I that closes a bracket is not a new $P. On a 4 s leader the
        # modem's own #TO is also 4 s, so a ping sent there that goes
        # unanswered is still in flight at the next key and that broadcast is
        # missed. The bench answers the first ping and times out the next one.
        self._hold_ping = False
        self._too_far_warned: set[str] = set()

    def on_delta(
        self,
        modem_id: str,
        delta_us: float,
        stamp_s: float,
        offset_us: float,
        sound_velocity_mps: float,
    ) -> float | None:
        """A ``#I`` from ``modem_id`` stamped ``stamp_s``: the offset sample (us) when it closes a bracket, else None.

        ``offset_us`` is the offset in use now (configured or provisional); it
        only places the delta in time, and a few ms off moves it by a few ms.
        """
        flight_s = (delta_us - offset_us) * 1e-6
        # The #I comes about 0.7 s plus the flight after the key: take the
        # flight off so a long range does not land in the next slot.
        slot_index = self.slot.slot_index(stamp_s - flight_s)
        sample = DeltaSample(_delta_at_s(self.slot.slot_start_s(slot_index), flight_s), delta_us)
        leader = self._leaders.setdefault(modem_id, _LeaderPings())
        offset_sample_us = None
        if leader.bracket_start is not None:
            # Before the period learns this gap: a bracket with a missed #I
            # must be judged against the period without it. This #I closes
            # that ping; it does not start another.
            closing_key_s = self.slot.slot_start_s(slot_index) + KEY_LATENCY_S
            offset_sample_us = self._close_bracket(
                modem_id, leader, sample, closing_key_s, sound_velocity_mps)
            self._hold_ping = True
        if leader.last is not None and sample.at_s > leader.last.at_s:
            leader.period_s = min(leader.period_s, sample.at_s - leader.last.at_s)
        leader.last = sample
        leader.last_slot_index = slot_index
        leader.last_flight_s = flight_s
        return offset_sample_us

    def _ready_leaders(self) -> list[str]:
        """Leaders with two deltas already, so a bracket has a period to be checked against."""
        return sorted(
            modem_id for modem_id, leader in self._leaders.items()
            if leader.last_slot_index is not None and not math.isinf(leader.period_s))

    def _ping_if_it_fits(self, modem_id: str, now_s: float) -> tuple[str, float] | None:
        """The ``$P`` for ``modem_id`` if the exchange ends before the next broadcast."""
        leader = self._leaders[modem_id]
        quiet_for_s = _ping_exchange_s(leader.last_flight_s) + _CLEAR_BEFORE_NEXT_SLOT_S
        try:
            send_s = quiet_at(self.slot, now_s, quiet_for_s)
        except ValueError as exc:
            # The leader is too far for the exchange to fit between two broadcasts.
            if modem_id not in self._too_far_warned:
                self._too_far_warned.add(modem_id)
                self.logger.warning(
                    f"Leader {modem_id} is {leader.last_flight_s * 1e3:.0f} ms away: {exc}; not pinging it.")
            return None
        if send_s >= self.slot.slot_start_s(self.slot.slot_index(now_s) + 1):
            return None
        # sent_s is the slot time until note_sent. The exchange is measured from
        # the modem's $P echo, which is this time until that echo arrives.
        self._in_flight = _PingInFlight(modem_id, send_s)
        return build_ping(modem_id), send_s

    def ping_command(self, now_s: float, locked: bool) -> tuple[str, float] | None:
        """The next ``$P``, and when to send it; None when not now.

        Only in this follower's turn, with no ping in flight. Before the lock
        that is every ``len(ping_modem_ids)`` slots; after it, every seventh of
        those turns. The leaders we already know are tried in turn, and the
        first whose exchange fits before the next broadcast is the one pinged.
        One ping at a time: the modem tracks one.
        """
        if self._hold_ping:
            self._hold_ping = False
            return None
        if self._in_flight is not None:
            if now_s - self._in_flight.sent_s < _PING_TIMEOUT_S:
                return None
            # Neither #R nor #TO came back. The modem's own #TO is what frees
            # the receiver; this host timer only covers a lost #TO line.
            self._count_miss(self._in_flight.modem_id)
            self._in_flight = None
        # One modulo. Unlocked, stride 1: this id's index in the list. Locked,
        # stride 7: every seventh of those turns, to log drift.
        stride = _DRIFT_EVERY_OWN_TURNS if locked else 1
        if self.slot.slot_index(now_s) % (stride * len(self._ping_ids)) != self._own_index:
            return None
        leaders = self._ready_leaders()
        if not leaders:
            return None
        for step in range(len(leaders)):
            modem_id = leaders[(self._ping_next + step) % len(leaders)]
            command = self._ping_if_it_fits(modem_id, now_s)
            if command is not None:
                self._ping_next = (self._ping_next + step + 1) % len(leaders)
                return command
        return None

    def note_sent(self, now_s: float, echo: str | None = None) -> None:
        """The modem has this ping at ``now_s``.

        The node calls this when it writes, and again with the ``$P`` echo's
        stamp. HIL times the exchange from that echo to the ``#R``. A timer
        that fires late, or a write that sits in a transport queue, must not
        make the echo look like a stranger's reply. ``echo`` set skips a line
        that is not this ping.
        """
        if self._in_flight is None:
            return
        if echo is not None and echo != build_ping(self._in_flight.modem_id):
            return
        self._in_flight = _PingInFlight(self._in_flight.modem_id, now_s)

    def on_range_reply(self, frame: Nm3Frame, stamp_s: float) -> None:
        """An ``#R`` stamped ``stamp_s``: keep it for its leader's next delta, if it answers our ping."""
        in_flight = self._in_flight
        if in_flight is None or frame.source_id != in_flight.modem_id:
            self.logger.debug(f"#R from {frame.source_id} answers no ping of ours; ignored.")
            return
        self._in_flight = None
        flight_s = frame.range_ticks * PING_TICK_S
        late_s = stamp_s - in_flight.sent_s - _ping_exchange_s(flight_s)
        if late_s > _REPLY_LATE_S:
            self.logger.info(
                f"#R from {in_flight.modem_id} came {late_s:.2f} s later than the exchange takes; dropped.")
            self._count_miss(in_flight.modem_id)
            return
        leader = self._leaders[in_flight.modem_id]
        leader.misses = 0
        leader.bracket_start = leader.last
        # Kept until the bracket closes. _in_flight is cleared here, and the
        # closer is allowed through the first key after this time plus the
        # modem's #TO.
        leader.ping_sent_s = in_flight.sent_s
        leader.ping_at_s = _ping_at_s(stamp_s, flight_s)
        leader.ping_flight_us = flight_s * 1e6

    def on_ping_timeout(self) -> None:
        """The NM3's ``#TO``: the ping in flight got no answer."""
        if self._in_flight is not None:
            self._count_miss(self._in_flight.modem_id)
            self._in_flight = None

    def _first_key_after(self, at_s: float) -> float:
        """The first key of ``slot`` strictly after ``at_s``."""
        index = self.slot.slot_index(at_s)
        key_s = self.slot.slot_start_s(index) + KEY_LATENCY_S
        if key_s <= at_s:
            key_s = self.slot.slot_start_s(index + 1) + KEY_LATENCY_S
        return key_s

    def _close_bracket(
        self,
        modem_id: str,
        leader: _LeaderPings,
        after: DeltaSample,
        closing_key_s: float,
        sound_velocity_mps: float,
    ) -> float | None:
        """The offset sample from the waiting ping and the delta that closes it, or None (logged) when a gate drops it."""
        before = leader.bracket_start
        leader.bracket_start = None
        # The modem is deaf until #TO, about 4 s after $P. The closer may be
        # this leader's next key, or the first of his keys after that. A later
        # key has a broadcast missing in between.
        last_key_s = self._first_key_after(leader.ping_sent_s + _PING_TIMEOUT_S)
        if closing_key_s > last_key_s:
            self.logger.info(
                f"Ping sample for leader {modem_id} dropped: the closer is past the "
                f"{_PING_TIMEOUT_S:.0f} s the modem stays deaf, a missed broadcast.",
                throttle_duration_sec=_DROPPED_LOG_PERIOD_S)
            return None
        span_s = after.at_s - before.at_s
        range_rate_mps = sound_velocity_mps * abs(after.delta_us - before.delta_us) * 1e-6 / span_s
        if range_rate_mps > _MAX_RANGE_RATE_MPS:
            self.logger.info(
                f"Ping sample for leader {modem_id} dropped: range changing {range_rate_mps:.2f} m/s, "
                f"over {_MAX_RANGE_RATE_MPS} m/s.",
                throttle_duration_sec=_DROPPED_LOG_PERIOD_S)
            return None
        return bracketed_offset_us(before, after, leader.ping_at_s, leader.ping_flight_us)

    def _count_miss(self, modem_id: str) -> None:
        leader = self._leaders[modem_id]
        leader.misses += 1
        if leader.misses == _MISSES_BEFORE_WARNING:
            self.logger.warning(
                f"Leader {modem_id} does not answer pings ({leader.misses} in a row); "
                f"its offset stays where it is.")
