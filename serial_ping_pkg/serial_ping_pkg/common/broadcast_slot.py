"""When the leader's modem is busy with its scheduled broadcast, and the next time it is not.

The first OWTT leader broadcasts on the UTC seconds where ``second % interval_s
== 0``; a round-robin second leader goes one of its periods after hearing the
first, and stick bringup then passes the combined on-air interval. While a
broadcast is on the air the leader's NM3 drops a ``$B`` from its host and hears
nothing on the water, and a follower's modem is busy hearing it. A node that
sends on its own timer (an abort, an ack, a ``$Y``) waits for ``quiet_at`` so
its frame does not land in that window.

How long the window is follows the leader frames this node hears: the longest
one heard in the last few broadcasts sets the air time. Until one is heard, the
window is the longest leader pose the firmware sends, so the first sends are
never early. ``quiet_at`` and ``BroadcastSlot.busy_s`` take the time as an
argument, in UTC seconds (the node clock). ``declare_broadcast_slot`` reads the
schedule from a node's params.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from succorfish_driver.nm3_frame import Nm3FrameKind, data_packet_duration_s, parse

from serial_ping_pkg.tuper_owtt.teensy_interface import unwrap_timestamp_envelope

if TYPE_CHECKING:
    # Only declare_broadcast_slot takes a node; the schedule itself stays
    # importable by pure logic with no rclpy.
    from rclpy.node import Node

# HIL2 (2026-11-30), the locked 24-byte leader pose: the modem echoed the key
# about 38 ms after the UTC second, and a host $B started at 0.50–0.62 s was
# dropped while one at 0.73 s was taken. The vendor air time of those 24 bytes
# is 0.605 s, so the key plus 0.10 s past that formula ends the window at
# 0.745 s. The same key delay and margin go on every heard frame length.
KEY_LATENCY_S = 0.04
_CHANNEL_MARGIN_S = 0.10
# The host pushes the pose this long before the key. It is then one epoch old
# when the modem keys, which a payload TTL of 1 still sends, and the position
# on the air has only moved for this long. The check is shorter than that
# window: a send period of a second would otherwise never land inside it.
_POSE_LEAD_S = 0.2
_POSE_CHECK_S = 0.05
# The longest leader pose the firmware sends: the holdover envelope
# T<ss>|<seq:4 hex>|H|<age:8 hex>| is 20 bytes (11 when locked), and the DCCL
# Pose with depth is 13. Its window, 0.858 s, still leaves a 1 s send at
# interval 2. The firmware would carry up to 64 bytes of other $K telemetry;
# a heard frame that long widens the window like any other.
_LEADER_PAYLOAD_BYTES = 33
# A heard frame length sets the window for this many broadcast periods. With
# two round-robin leaders each one is on the air every other period, so a
# leader in holdover still keeps its longer frame in the window.
_HEARD_FOR_PERIODS = 4
# The NM3 length field is two digits.
_PAYLOAD_LENGTHS = 100


def _busy_s_for_payload(payload_bytes: int) -> float:
    """How long the modems stay busy after a leader broadcast of ``payload_bytes`` starts.

    Key latency, plus the vendor air time of the packet, plus a margin that
    clears the last host send HIL2 saw dropped.
    """
    return KEY_LATENCY_S + data_packet_duration_s(payload_bytes) + _CHANNEL_MARGIN_S


@dataclass
class BroadcastSlot:
    """The leader's broadcast schedule, and the leader frame lengths heard on it.

    Broadcasts start at ``k * interval_s + offset_s`` (seconds). Each keeps the
    modems busy for ``busy_s(now_s)``.
    """

    interval_s: int
    offset_s: float
    # When each payload length (index) was last heard as a leader frame, node
    # clock seconds; -inf is never. The frame callback assigns one item and
    # the sender reads them: no item is added or removed, so no lock.
    _heard_s: list[float] = field(
        default_factory=lambda: [-math.inf] * _PAYLOAD_LENGTHS, init=False, repr=False)

    def __post_init__(self) -> None:
        """Refuse a schedule with no period. ``quiet_at`` refuses one with no quiet time."""
        if self.interval_s < 1:
            raise ValueError(f'BroadcastSlot: interval_s={self.interval_s}, need at least 1')

    def note_leader_frame(self, frame: bytes, heard_s: float) -> None:
        """Remember the payload length of ``frame`` when it is a leader's broadcast, heard at ``heard_s``.

        A leader broadcast is a ``#B`` whose payload starts with the timestamp
        envelope. The leader's own modem never hears that ``#B``. It answers
        the Teensy's key with ``$B<nn>``, and that echo is the same length.
        A command or an ack carries no envelope and is ignored. The caller
        does not pass the ``$B<nn>`` echo of a command it just sent: that
        length is the command, not the scheduled pose.
        """
        echo = frame.strip()
        if len(echo) == 4 and echo.startswith(b'$B') and echo[2:4].isdigit():
            self._heard_s[int(echo[2:4])] = heard_s
            return
        heard = parse(frame)
        if heard is None or heard.kind is not Nm3FrameKind.BROADCAST:
            return
        if len(unwrap_timestamp_envelope(heard.payload)) == len(heard.payload):
            return
        self._heard_s[len(heard.payload)] = heard_s

    def slot_index(self, at_s: float) -> int:
        """The number of the broadcast slot that ``at_s`` falls in, counted from ``offset_s``."""
        return math.floor((at_s - self.offset_s) / self.interval_s)

    def slot_start_s(self, index: int) -> float:
        """When slot ``index`` starts: the leader keys ``KEY_LATENCY_S`` after this."""
        return index * self.interval_s + self.offset_s

    def busy_s(self, now_s: float) -> float:
        """How long each broadcast keeps the modems busy, as known at ``now_s``.

        The window of the longest leader frame heard in the last
        ``_HEARD_FOR_PERIODS`` periods; with none heard in that time (at
        startup, or the leader gone quiet), the longest leader pose.
        """
        heard_since_s = now_s - _HEARD_FOR_PERIODS * self.interval_s
        longest = max(
            (payload_bytes for payload_bytes, heard_s in enumerate(self._heard_s)
             if heard_s >= heard_since_s),
            default=_LEADER_PAYLOAD_BYTES)
        return _busy_s_for_payload(longest)


def _due_key_s(now_s: float, interval_s: int) -> float | None:
    """The first leader's key this instant is in the lead of, or None.

    That leader keys on the UTC seconds where ``second % interval_s == 0``.
    The lead is the moment before that second, so the pose is stored in the
    previous epoch and goes out at the key.
    """
    if interval_s < 1:
        raise ValueError(f'interval_s={interval_s}, need at least 1')
    key_s = math.ceil(now_s / interval_s) * interval_s
    if not _in_pose_lead(now_s, key_s):
        return None
    return key_s


def _key_after_predecessor(heard_s: float, period_s: int) -> float:
    """When a round-robin leader keys: ``period_s`` epochs after the epoch it heard its predecessor."""
    if period_s < 1:
        raise ValueError(f'period_s={period_s}, need at least 1')
    return math.floor(heard_s) + period_s


def _in_pose_lead(now_s: float, key_s: float) -> bool:
    """True in the lead before ``key_s``, and not once the key itself has arrived."""
    return key_s - _POSE_LEAD_S <= now_s < key_s


def quiet_at(slot: BroadcastSlot, now_s: float, quiet_for_s: float = 0.0) -> float:
    """The earliest time at or after ``now_s`` outside every busy window of ``slot``, with ``quiet_for_s`` before the next.

    ``quiet_for_s`` is how long the sender needs the air (and the modem's
    answer) before the leader broadcasts again. Raises ``ValueError`` when the
    quiet time between broadcasts is shorter than that, so no time would do:
    at startup for the longest leader pose, later for the frames heard.
    """
    busy_s = slot.busy_s(now_s)
    quiet_between_s = slot.interval_s - busy_s
    if quiet_for_s > quiet_between_s:
        raise ValueError(
            f'quiet_at: a send needs {quiet_for_s:.3f}s but interval_s={slot.interval_s} '
            f'leaves {quiet_between_s:.3f}s after a {busy_s:.3f}s broadcast')
    into_period_s = (now_s - slot.offset_s) % slot.interval_s
    if into_period_s < busy_s:
        return now_s + (busy_s - into_period_s)
    to_next_broadcast_s = slot.interval_s - into_period_s
    if to_next_broadcast_s < quiet_for_s:
        # Too late in this quiet time: go once the next broadcast is over.
        return now_s + to_next_broadcast_s + busy_s
    return now_s


def declare_broadcast_slot(node: Node) -> BroadcastSlot:
    """Declare and read ``acoustic.broadcast_interval_s`` and ``_offset_s`` on ``node``.

    Bringup passes the combined on-air interval: 4 s with one leader, 2 s with
    two. The busy window is not a parameter: it comes from the leader frames
    the node passes to ``note_leader_frame``.
    """
    return BroadcastSlot(
        interval_s=node.declare_parameter(
            'acoustic.broadcast_interval_s', 4).get_parameter_value().integer_value,
        offset_s=node.declare_parameter(
            'acoustic.broadcast_offset_s', 0.0).get_parameter_value().double_value)
