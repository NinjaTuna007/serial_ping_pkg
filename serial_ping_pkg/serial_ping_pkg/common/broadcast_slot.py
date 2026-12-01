"""When the leader's modem is busy with its scheduled broadcast, and the next time it is not.

The first OWTT leader broadcasts on the UTC seconds where ``second % interval_s
== 0``; a round-robin second leader goes one of its periods after hearing the
first, and stick bringup then passes the combined on-air interval. For about
``busy_s`` after each broadcast starts the leader's NM3 is transmitting: it
drops a ``$B`` from its host and hears nothing on the water, and a follower's
modem is busy hearing it. A node that sends on its own timer (an abort, an ack,
a ``$Y``) waits for ``quiet_at`` so its frame does not land in that window.

``quiet_at`` is pure: the caller passes the time, in UTC seconds (the node
clock). ``declare_broadcast_slot`` reads the schedule from a node's params.
"""

from dataclasses import dataclass

from rclpy.node import Node
from succorfish_driver.nm3_frame import data_packet_duration_s

# HIL2 (2026-11-30), the locked 24-byte leader pose: the modem echoed the key
# about 38 ms after the UTC second, and a host $B started at 0.50–0.62 s was
# dropped while one at 0.73 s was taken. The vendor air time of those 24 bytes
# is 0.605 s, so the key plus 0.10 s past that formula ends the window at
# 0.745 s. A holdover envelope is 9 bytes longer (33 on air); that broadcast
# needs data_packet_duration_s(33) in place of the 24.
_KEY_LATENCY_S = 0.04
_CHANNEL_MARGIN_S = 0.10
_LEADER_PAYLOAD_BYTES = 24


@dataclass(frozen=True)
class BroadcastSlot:
    """The leader's broadcast schedule: busy from ``k * interval_s + offset_s`` for ``busy_s`` (seconds)."""

    interval_s: int
    offset_s: float
    busy_s: float

    def __post_init__(self) -> None:
        """Refuse a schedule that has no quiet time, or no period."""
        if self.interval_s < 1:
            raise ValueError(f'BroadcastSlot: interval_s={self.interval_s}, need at least 1')
        if not 0.0 <= self.busy_s < self.interval_s:
            raise ValueError(
                f'BroadcastSlot: busy_s={self.busy_s} must be >= 0 and under interval_s={self.interval_s}')


def quiet_at(slot: BroadcastSlot, now_s: float, quiet_for_s: float = 0.0) -> float:
    """The earliest time at or after ``now_s`` outside every busy window of ``slot``, with ``quiet_for_s`` before the next.

    ``quiet_for_s`` is how long the sender needs the air (and the modem's
    answer) before the leader broadcasts again. Raises ``ValueError`` when the
    quiet time between broadcasts is shorter than that, so no time would do.
    """
    quiet_between_s = slot.interval_s - slot.busy_s
    if quiet_for_s > quiet_between_s:
        raise ValueError(
            f'quiet_at: a send needs {quiet_for_s:.3f}s but interval_s={slot.interval_s} '
            f'leaves {quiet_between_s:.3f}s after a {slot.busy_s:.3f}s broadcast')
    into_period_s = (now_s - slot.offset_s) % slot.interval_s
    if into_period_s < slot.busy_s:
        return now_s + (slot.busy_s - into_period_s)
    to_next_broadcast_s = slot.interval_s - into_period_s
    if to_next_broadcast_s < quiet_for_s:
        # Too late in this quiet time: go once the next broadcast is over.
        return now_s + to_next_broadcast_s + slot.busy_s
    return now_s


def _default_broadcast_busy_s() -> float:
    """How long the modems stay busy after a locked leader pose starts.

    Key latency, plus the vendor air time of the 24-byte pose, plus a margin
    that clears the last host send HIL2 saw dropped.
    """
    return (
        _KEY_LATENCY_S
        + data_packet_duration_s(_LEADER_PAYLOAD_BYTES)
        + _CHANNEL_MARGIN_S)


def declare_broadcast_slot(node: Node) -> BroadcastSlot:
    """Declare and read ``acoustic.broadcast_interval_s``, ``_offset_s`` and ``_busy_s`` on ``node``.

    Bringup passes the combined on-air interval: 4 s with one leader, 2 s with two.
    ``acoustic.broadcast_busy_s`` defaults to the vendor air time of the locked
    leader pose, plus the key delay and a short margin (see ``_default_broadcast_busy_s``).
    """
    return BroadcastSlot(
        interval_s=node.declare_parameter(
            'acoustic.broadcast_interval_s', 4).get_parameter_value().integer_value,
        offset_s=node.declare_parameter(
            'acoustic.broadcast_offset_s', 0.0).get_parameter_value().double_value,
        busy_s=node.declare_parameter(
            'acoustic.broadcast_busy_s', _default_broadcast_busy_s()).get_parameter_value().double_value)
