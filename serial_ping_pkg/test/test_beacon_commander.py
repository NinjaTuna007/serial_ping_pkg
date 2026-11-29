"""Pure tests for owtt_beacon/beacon_commander.py: when to send, when to give up, which ack closes."""

import pytest

from serial_ping_pkg.owtt_beacon.beacon_commander import BeaconCommander
from serial_ping_pkg.owtt_beacon.command_channel import ACK_STATUS_OK, BeaconCommandAck


class _Log:
    """Stands in for the node's logger."""

    def __init__(self) -> None:
        """Start with nothing said."""
        self.lines: list[str] = []

    def info(self, message: str, throttle_duration_sec: float = 0.0) -> None:
        """Keep an info line."""
        self.lines.append(message)


def _ack(command: str = 'START', request_id: str = 'r1', unit: str = 'stick_2',
         status: str = ACK_STATUS_OK) -> BeaconCommandAck:
    return BeaconCommandAck(command=command, status=status, unit=unit, beacon='lolo',
                            beacon_modem_id='101', request_id=request_id, stamp=0.0)


def _sends_until_timeout(commander: BeaconCommander, start: float) -> list[float]:
    """Drive the node's loop with no acks: the send times."""
    now, sent = start, []
    while (request := commander.next_send(now)) is not None:
        sent.append(request.ts)
        now += commander.wait_s(now)
    return sent


def test_unacked_command_repeats_then_times_out() -> None:
    """Sends at 0, 1.5, ... 9.0 s; the last wait is cut to the deadline; no unit acked it."""
    commander = BeaconCommander('lolo', timeout_s=10.0, repeat_s=1.5, logger=_Log())
    commander.start('STOP', 'r2', now=100.0)
    assert _sends_until_timeout(commander, 100.0) == pytest.approx(
        [100.0, 101.5, 103.0, 104.5, 106.0, 107.5, 109.0])
    assert commander.wait_s(109.0) == pytest.approx(1.0)
    assert commander.finish() is None


def test_request_carries_command_id_beacon_and_send_time() -> None:
    commander = BeaconCommander('lolo', timeout_s=10.0, repeat_s=1.5, logger=_Log())
    commander.start('START', 'r1', now=5.0)
    request = commander.next_send(5.0)
    assert (request.command, request.request_id, request.beacon, request.ts) == ('START', 'r1', 'lolo', 5.0)
    assert commander.next_send(6.5).ts == 6.5


def test_only_an_ok_for_this_request_and_command_closes_it() -> None:
    """Wrong command, other request, or a non-OK status is no ack; the matching one is, and logged."""
    log = _Log()
    commander = BeaconCommander('lolo', timeout_s=10.0, repeat_s=1.5, logger=log)
    commander.start('START', 'r1', now=0.0)
    assert not commander.on_ack(_ack(command='STOP'))
    assert not commander.on_ack(_ack(request_id='other'))
    assert not commander.on_ack(_ack(status='BUSY'))
    assert commander.next_send(1.5) is not None
    assert commander.on_ack(_ack())
    assert log.lines == ["START acked by 'stick_2' (request r1)."]
    assert commander.next_send(3.0) is None
    assert commander.finish() == 'stick_2'


def test_a_later_matching_ack_names_its_unit() -> None:
    """Two units relay the OK before the request ends: the later one is reported (as before the split)."""
    commander = BeaconCommander('lolo', timeout_s=10.0, repeat_s=1.5, logger=_Log())
    commander.start('START', 'r1', now=0.0)
    commander.on_ack(_ack(unit='stick_2'))
    commander.on_ack(_ack(unit='stick_3'))
    assert commander.finish() == 'stick_3'


def test_acks_with_nothing_in_flight_are_ignored() -> None:
    """Before a start and after finish, nothing is sent and no ack matches."""
    commander = BeaconCommander('lolo', timeout_s=10.0, repeat_s=1.5, logger=_Log())
    assert commander.next_send(0.0) is None and not commander.on_ack(_ack())
    commander.start('START', 'r1', now=0.0)
    commander.finish()
    assert commander.next_send(0.0) is None and not commander.on_ack(_ack())
    assert commander.finish() is None
