"""acoustic_action_node: a cancel cannot recall a command on the air, waits end, health follows the service."""

import pytest

from serial_ping_pkg.common.acoustic_command import CommandCode
from serial_ping_pkg.owtt_beacon import acoustic_action_node as aan
from serial_ping_pkg.owtt_beacon.agent_map import Agent

from full_stack_harness import DRIVER_AVAILABLE, Stack, exe, wait_until
from recording_logger import RecordingLogger

# Waits the test picks, different from the node's defaults so the args are what count.
SERVICE_WAIT_S = 3.0
ANSWER_WAIT_S = 7.0


class _Clock:
    """A node clock the test moves by hand."""

    def __init__(self) -> None:
        self.seconds = 1000.0

    def now(self) -> '_Clock':
        return self

    @property
    def nanoseconds(self) -> int:
        return int(self.seconds * 1e9)


class _Node:
    """Just what AcousticVerb asks of its node: a logger and a clock."""

    def __init__(self) -> None:
        self.log = RecordingLogger()
        self.clock = _Clock()

    def get_logger(self) -> RecordingLogger:
        return self.log

    def get_clock(self) -> _Clock:
        return self.clock


class _Future:
    def __init__(self) -> None:
        self.response = None

    def done(self) -> bool:
        return self.response is not None

    def result(self) -> object:
        return self.response


class _Client:
    """The acoustic_command service client: up or not, and every request sent."""

    def __init__(self, ready: bool = True) -> None:
        self.ready = ready
        self.sent: list[tuple[str, str]] = []
        self.future = _Future()

    def service_is_ready(self) -> bool:
        return self.ready

    def call_async(self, request: object) -> _Future:
        self.sent.append((request.command, request.target))
        return self.future


class _Server:
    """Stands in for GentlerActionServer: keeps the callbacks so the test drives them."""

    def __init__(self, node, name, on_goal, on_cancel, prepare, loop, feedback, loop_frequency) -> None:
        self.on_goal, self.on_cancel, self.prepare, self.loop = on_goal, on_cancel, prepare, loop


@pytest.fixture
def monotonic(monkeypatch: pytest.MonkeyPatch) -> list[float]:
    """The laptop clock the service wait uses, moved by hand."""
    now = [50.0]
    monkeypatch.setattr(aan, 'time', type('FakeTime', (), {'monotonic': staticmethod(lambda: now[0])}), raising=False)
    return now


def _verb(client: _Client) -> tuple[aan.AcousticVerb, _Server, _Node]:
    node = _Node()
    verb = aan.AcousticVerb(node, CommandCode.ABORT, {'sam': Agent('sam', '005')}, client, _Server,
                            service_wait_s=SERVICE_WAIT_S, answer_wait_s=ANSWER_WAIT_S)
    server = verb._server
    assert server.on_goal({'target': 'sam'})
    server.prepare()
    return verb, server, node


def test_cancel_is_refused_once_the_command_is_on_the_air(monotonic: list[float]) -> None:
    """Before: cancel accepted and the goal reported cancelled while the abort went on. Now: refused."""
    client = _Client()
    _verb_, server, node = _verb(client)
    assert server.loop() is None
    assert client.sent == [('abort', '005')]
    assert server.on_cancel() is False
    assert node.log.said('warning', 'cannot be recalled')
    client.future.response = type('Response', (), {'success': True, 'message': 'ack from 005'})()
    assert server.loop() is True


def test_a_cancel_before_sending_stops_the_send(monotonic: list[float]) -> None:
    """Before the service is up a cancel is accepted, and the command is then never sent."""
    client = _Client(ready=False)
    _verb_, server, _node = _verb(client)
    assert server.loop() is None
    assert server.on_cancel() is True
    client.ready = True
    assert server.loop() is None
    assert client.sent == []


def test_gives_up_when_the_service_never_comes_up(monotonic: list[float]) -> None:
    """Before: waited forever. Now: fails after service_wait_s of laptop time, nothing sent."""
    client = _Client(ready=False)
    _verb_, server, node = _verb(client)
    monotonic[0] += SERVICE_WAIT_S - 1.0
    assert server.loop() is None
    monotonic[0] += 2.0
    assert server.loop() is False
    assert client.sent == []
    assert node.log.said('error', 'service not up')


def test_gives_up_when_the_service_never_answers(monotonic: list[float]) -> None:
    """Before: waited forever. Now: fails after answer_wait_s of node-clock time, and says the outcome is unknown."""
    client = _Client()
    _verb_, server, node = _verb(client)
    assert server.loop() is None
    node.clock.seconds += ANSWER_WAIT_S - 1.0
    assert server.loop() is None
    node.clock.seconds += 2.0
    assert server.loop() is False
    assert node.log.said('error', 'whether it went out is unknown')


@pytest.mark.skipif(not DRIVER_AVAILABLE or exe('acoustic_action_node') is None,
                    reason='serial_ping_pkg not built/sourced')
def test_health_is_waiting_until_the_acoustic_command_service_is_up() -> None:
    """Before: READY always. Now: WAITING while acoustic_command is missing, READY once it is up."""
    from smarc_msgs.msg import Topics
    from std_msgs.msg import Int8
    from serial_ping_interfaces.msg import Topics as PackageTopics
    from serial_ping_interfaces.srv import AcousticCommand

    st = Stack()
    st.start_probe()
    health = st.probe.collect(Int8, Topics.VEHICLE_HEALTH_TOPIC)
    st.start_node(exe('acoustic_action_node'))
    saw_waiting = wait_until(lambda: any(m.data == Topics.VEHICLE_HEALTH_WAITING for m in health), timeout=15)
    ready_before = any(m.data == Topics.VEHICLE_HEALTH_READY for m in health)
    st.probe.node.create_service(
        AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE, lambda request, response: response)
    seen = len(health)
    saw_ready = wait_until(
        lambda: any(m.data == Topics.VEHICLE_HEALTH_READY for m in health[seen:]), timeout=15)
    node_out, _ = st.stop()
    assert saw_waiting and not ready_before, f'health before the service: {[m.data for m in health]}\n{node_out}'
    assert saw_ready, f'no READY after the service came up: {[m.data for m in health]}\n{node_out}'
