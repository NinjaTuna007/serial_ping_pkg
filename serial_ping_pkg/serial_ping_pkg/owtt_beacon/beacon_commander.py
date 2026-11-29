"""The START/STOP command flow between the inference node and the surface units. No ROS, no MQTT.

A command goes out as a ``BeaconCommandRequest`` on MQTT and is sent again
every ``repeat_s`` until a surface unit relays the beacon's OK as a
``BeaconCommandAck`` for it, or ``timeout_s`` passes. ``BeaconCommander``
holds the one request in flight and decides, from the times it is given,
whether to send it (again) and how long to wait; the node does the sending,
the waiting (woken early by an ack) and the replies.

Times are seconds on the caller's one clock. Messages go to a ``NodeLogger``.

Not thread-safe: acks usually arrive on another thread (MQTT) than the one
that starts, sends and finishes, so callers serialise every call, e.g. with
one lock that is not held while waiting.
"""

from dataclasses import dataclass

from serial_ping_pkg.common.node_logger import NodeLogger
from serial_ping_pkg.owtt_beacon.command_channel import ACK_STATUS_OK, BeaconCommandAck, BeaconCommandRequest


@dataclass
class _InFlight:
    """The request being sent, when to give up on it, and who acked it."""

    request: BeaconCommandRequest
    deadline: float              # s: no more sends from here on
    acked_by: str | None = None  # the unit whose ack closed it


class BeaconCommander:
    """One command in flight: when to send it again, when to give up, which ack closes it."""

    def __init__(self, beacon_name: str, timeout_s: float, repeat_s: float, logger: NodeLogger) -> None:
        """Send to ``beacon_name``'s units every ``repeat_s`` until acked or ``timeout_s`` has passed."""
        self.beacon_name = beacon_name
        self.timeout_s = timeout_s
        self.repeat_s = repeat_s
        self.logger = logger
        self._in_flight: _InFlight | None = None

    def start(self, command: str, request_id: str, now: float) -> None:
        """Begin sending ``command`` (the MQTT word) as ``request_id``; replaces any earlier one."""
        self._in_flight = _InFlight(
            BeaconCommandRequest(command, request_id, beacon=self.beacon_name), now + self.timeout_s)

    def next_send(self, now: float) -> BeaconCommandRequest | None:
        """The request to send now, stamped with ``now``; None once it is acked or timed out."""
        flight = self._in_flight
        if flight is None or flight.acked_by is not None or now >= flight.deadline:
            return None
        # Each send carries the time it was sent.
        flight.request.ts = now
        return flight.request

    def wait_s(self, now: float) -> float:
        """How long to wait after a send before the next one (less near the deadline)."""
        flight = self._in_flight
        if flight is None:
            return 0.0
        return min(self.repeat_s, flight.deadline - now)

    def on_ack(self, ack: BeaconCommandAck) -> bool:
        """True when ``ack`` is an OK for the request in flight; a later matching ack names its unit instead."""
        flight = self._in_flight
        if flight is None:
            return False
        if (ack.request_id == flight.request.request_id
                and ack.command == flight.request.command
                and ack.status == ACK_STATUS_OK):
            flight.acked_by = ack.unit
            self.logger.info(
                f"{flight.request.command} acked by '{ack.unit}' (request {flight.request.request_id}).")
            return True
        return False

    def finish(self) -> str | None:
        """End the request: the unit that acked it, or None if it timed out. Later acks are ignored."""
        flight, self._in_flight = self._in_flight, None
        return None if flight is None else flight.acked_by
