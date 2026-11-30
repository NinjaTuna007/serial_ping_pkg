"""Acoustic Command (DCCL id 126): accept rules and the abort node on a pty."""

import threading
import time
from collections.abc import Callable
from dataclasses import replace
from typing import Any

import pytest

from serial_ping_interfaces.msg import Topics as PackageTopics
from smarc_msgs.msg import Topics
from succorfish_msgs.msg import Topics as DriverTopics
from serial_ping_pkg.common.acoustic_command import (
    CONFIRM_ALL,
    SEQ_MAX,
    CommandCode,
    CommandFrame,
    next_seq,
    pack_command,
    parse_command,
    parse_target,
    unpack_command,
)
from serial_ping_pkg.common.command_rules import (
    FrameDecision,
    SeqMemory,
    abort_applies,
    ack_matches,
    beacon_verb,
    decide_on_frame,
    enough_applies,
    enough_task_applies,
)
from serial_ping_pkg.common.dccl_codec import crc8_atm, pack_pose
from serial_ping_pkg.common.waraps_signals import current_task_uuid, enough_task_exec_body, enough_tst_body

from full_stack_harness import (  # noqa: E402
    DRIVER_AVAILABLE,
    Stack,
    exe,
    teensy_replies,
    wait_until,
)
from recording_logger import RecordingLogger  # noqa: E402


def _frame(modem, payload):
    mid = f'{int(modem):03d}'.encode('ascii')
    return b'#B' + mid + f'{len(payload):02d}'.encode('ascii') + payload


def _dollar_b(payload):
    return b'$B' + f'{len(payload):02d}'.encode('ascii') + payload


def _payloads(raw):
    """Application bytes of every complete ``$Bnn`` in ``raw``."""
    found = []
    index = 0
    while True:
        at = raw.find(b'$B', index)
        if at < 0 or at + 4 > len(raw):
            break
        size_text = raw[at + 2:at + 4]
        if not size_text.isdigit():
            index = at + 2
            continue
        size = int(size_text)
        blob = raw[at + 4:at + 4 + size]
        if len(blob) < size:
            break
        found.append(blob)
        index = at + 4 + size
    return found


def test_round_trip_and_bad_crc():
    blob = pack_command(CommandFrame(CommandCode.ABORT, dest=7, sender=67, seq=4))
    assert unpack_command(blob) == CommandFrame(CommandCode.ABORT, dest=7, sender=67, seq=4, confirm=0)
    assert blob[-1] == crc8_atm(blob[:-1])
    assert unpack_command(blob[:-1] + bytes([blob[-1] ^ 0xFF])) is None
    assert unpack_command(pack_pose(59.0, 18.0)) is None
    assert unpack_command(b'START') is None


def test_command_codes_are_the_wire_numbers():
    """DCCL Command.code on the air: changing a number breaks every deployed modem."""
    assert {code.name: int(code) for code in CommandCode} == {
        'ABORT': 1,
        'ABORT_ALL': 2,
        'START_TELEMETRY': 3,
        'STOP_TELEMETRY': 4,
        'OK': 5,
        'ENOUGH': 6,
        'ENOUGH_TASK': 7,
    }


def test_parse_command_takes_member_names_and_aliases_but_not_ok():
    """Lowercase member names, the panic and MQTT short words; OK is an ack, never a request."""
    for code in CommandCode:
        expected = None if code is CommandCode.OK else code
        assert parse_command(code.name.lower()) is expected
    assert parse_command('panic') is None
    assert parse_command('all') is None
    assert parse_command('STOP') is CommandCode.STOP_TELEMETRY
    assert parse_command(None) is None
    assert parse_command('') is None


def test_unknown_code_on_the_air_is_not_a_command():
    """A Command with a code outside CommandCode unpacks to None."""
    from serial_ping_pkg.common import dccl_acoustic_pb2 as pb
    from serial_ping_pkg.common.dccl_codec import pack
    blob = pack(pb.Command(code=9, dest=7, sender=67, seq=1, confirm=0))
    assert unpack_command(blob) is None


def test_command_bytes_are_unchanged():
    """DCCL bytes of known frames, captured from the code before CommandFrame existed."""
    known = [
        (CommandFrame(CommandCode.ABORT, dest=7, sender=67, seq=4), 'fc71304400000000e4'),
        (CommandFrame(CommandCode.ABORT_ALL, dest=7, sender=7, seq=65535, confirm=CONFIRM_ALL),
         'fc7270f0ff1fa10083'),
        (CommandFrame(CommandCode.OK, dest=67, sender=7, seq=3), 'fc3574300000000017'),
        (CommandFrame(CommandCode.ENOUGH_TASK, dest=255, sender=1, seq=21), 'fcf71f5001000000a2'),
    ]
    for frame, wire_hex in known:
        assert pack_command(frame).hex() == wire_hex
        assert unpack_command(bytes.fromhex(wire_hex)) == frame


def test_next_seq_counts_up_and_wraps_to_one() -> None:
    """1, 2, ... SEQ_MAX, then 1 again: 0 is never a sequence number."""
    assert next_seq(1) == 2
    assert next_seq(SEQ_MAX - 1) == SEQ_MAX
    assert next_seq(SEQ_MAX) == 1
    assert next_seq(0) == 1


def test_parse_target_rejects_empty_and_zero():
    assert parse_target('007') == 7
    assert parse_target('7') == 7
    assert parse_target('all') is None
    assert parse_target('') is None
    assert parse_target('0') is None
    assert parse_target('000') is None
    assert parse_target('256') is None


def test_stop_telemetry_round_trip_and_addressing():
    blob = pack_command(CommandFrame(CommandCode.STOP_TELEMETRY, dest=101, sender=7, seq=8))
    cmd = unpack_command(blob)
    assert cmd == CommandFrame(CommandCode.STOP_TELEMETRY, dest=101, sender=7, seq=8, confirm=0)
    assert beacon_verb(cmd, 101, 7) is CommandCode.STOP_TELEMETRY
    assert beacon_verb(cmd, 5, 7) is None
    assert beacon_verb(replace(cmd, confirm=CONFIRM_ALL), 101, 7) is None
    start = replace(cmd, code=CommandCode.START_TELEMETRY)
    assert beacon_verb(start, 101, 7) is CommandCode.START_TELEMETRY
    assert parse_command('stop_telemetry') == CommandCode.STOP_TELEMETRY
    assert parse_command('STOP-TELEMETRY') == CommandCode.STOP_TELEMETRY
    assert parse_command('start_telemetry') == CommandCode.START_TELEMETRY
    assert parse_command('abort_all') == CommandCode.ABORT_ALL
    assert parse_command('nope') is None


def test_abort_rules():
    own = 7
    targeted = CommandFrame(CommandCode.ABORT, dest=7, sender=67, seq=1, confirm=0)
    other = replace(targeted, dest=5)
    panic = CommandFrame(CommandCode.ABORT_ALL, dest=67, sender=67, seq=2, confirm=CONFIRM_ALL)
    assert abort_applies(targeted, own)
    assert not abort_applies(other, own)
    assert abort_applies(panic, own)
    assert not abort_applies(replace(panic, sender=own), own)
    assert not abort_applies(replace(panic, confirm=0), own)
    assert not abort_applies(replace(targeted, confirm=CONFIRM_ALL), own)


def test_enough_is_addressed_and_not_an_abort():
    blob = pack_command(CommandFrame(CommandCode.ENOUGH, dest=7, sender=67, seq=4))
    cmd = unpack_command(blob)
    assert cmd == CommandFrame(CommandCode.ENOUGH, dest=7, sender=67, seq=4, confirm=0)
    assert enough_applies(cmd, 7)
    assert not enough_applies(cmd, 5)
    assert not enough_applies(replace(cmd, confirm=CONFIRM_ALL), 7)
    assert not abort_applies(cmd, 7)
    body = enough_tst_body('lolo')
    assert body == {
        'receiver': 'lolo',
        'signal': '$enough',
        'unit': '/lolo',
        'command': 'signal-unit',
        'sender': 'acoustic',
    }
    assert 'task-uuid' not in body and 'tst-uuid' not in body
    with pytest.raises(ValueError, match='empty'):
        enough_tst_body('/')
    assert parse_command('enough') == CommandCode.ENOUGH
    assert parse_command('ENOUGH') == CommandCode.ENOUGH


def test_enough_task_targets_only_the_running_task():
    blob = pack_command(CommandFrame(CommandCode.ENOUGH_TASK, dest=7, sender=67, seq=8))
    cmd = unpack_command(blob)
    assert cmd.code == CommandCode.ENOUGH_TASK
    assert enough_task_applies(cmd, 7)
    assert not enough_task_applies(cmd, 5)
    assert not enough_applies(cmd, 7)
    tasks = (
        '[{"task-uuid": "one", "status": "running"},'
        '{"task-uuid": "two", "status": "started"}]'
    )
    assert current_task_uuid(tasks) == 'one'
    assert current_task_uuid('[]') is None
    assert current_task_uuid('not-json') is None
    body = enough_task_exec_body('one')
    assert body == {
        'command': 'signal-task',
        'signal': '$enough',
        'task-uuid': 'one',
        'sender': 'acoustic',
    }
    assert parse_command('enough_task') == CommandCode.ENOUGH_TASK
    assert parse_command('enough-task') == CommandCode.ENOUGH_TASK


def test_ack_matches_seq_and_sender():
    ok = CommandFrame(CommandCode.OK, dest=67, sender=7, seq=3, confirm=0)
    assert ack_matches(ok, envelope_id=7, seq=3, own_id=67, expect_sender=7)
    assert not ack_matches(ok, envelope_id=7, seq=4, own_id=67, expect_sender=7)
    assert not ack_matches(ok, envelope_id=7, seq=3, own_id=67, expect_sender=5)
    assert not ack_matches(ok, envelope_id=9, seq=3, own_id=67, expect_sender=7)


def _decide(cmd: CommandFrame, seqs: SeqMemory, log: RecordingLogger, **overrides: object) -> FrameDecision | None:
    """decide_on_frame for modem 005 that lets 007 and 009 command it and 009 switch telemetry."""
    rules: dict[str, object] = {'handle_telemetry': True, 'allowed_senders': [7, 9], 'telemetry_senders': [9]}
    rules.update(overrides)
    return decide_on_frame(cmd, 5, seqs=seqs, logger=log, **rules)


def test_decide_on_frame_acts_once_per_seq_and_acks_repeats() -> None:
    """Act the first time, not for the same (sender, seq), again for a new seq; ack every time."""
    seqs, log = SeqMemory(), RecordingLogger()
    abort = CommandFrame(CommandCode.ABORT, dest=5, sender=7, seq=40)
    assert _decide(abort, seqs, log) == FrameDecision(act=True, ack=True)
    assert _decide(abort, seqs, log) == FrameDecision(act=False, ack=True)
    assert _decide(replace(abort, seq=41), seqs, log) == FrameDecision(act=True, ack=True)
    assert log.lines == []


def test_decide_on_frame_ignores_frames_not_for_this_modem() -> None:
    """Other dest, a non-zero confirm, an OK, our own panic: None, and the seq is not burnt."""
    seqs, log = SeqMemory(), RecordingLogger()
    abort = CommandFrame(CommandCode.ABORT, dest=6, sender=7, seq=40)
    assert _decide(abort, seqs, log) is None
    assert _decide(replace(abort, dest=5, confirm=1), seqs, log) is None
    assert _decide(CommandFrame(CommandCode.OK, dest=5, sender=7, seq=40), seqs, log) is None
    assert _decide(CommandFrame(CommandCode.ABORT_ALL, dest=5, sender=5, seq=40, confirm=CONFIRM_ALL),
                   seqs, log) is None
    assert decide_on_frame(replace(abort, dest=5), None, handle_telemetry=True, allowed_senders=[],
                           telemetry_senders=[], seqs=seqs, logger=log) is None
    assert _decide(replace(abort, dest=5), seqs, log) == FrameDecision(act=True, ack=True)


def test_decide_on_frame_never_acks_a_panic_shout() -> None:
    """ABORT_ALL from someone else is acted on once and never acked, a repeat neither."""
    seqs, log = SeqMemory(), RecordingLogger()
    shout = CommandFrame(CommandCode.ABORT_ALL, dest=7, sender=7, seq=12, confirm=CONFIRM_ALL)
    assert _decide(shout, seqs, log) == FrameDecision(act=True, ack=False)
    assert _decide(shout, seqs, log) == FrameDecision(act=False, ack=False)


def test_decide_on_frame_checks_the_sender_against_the_right_list() -> None:
    """Commands use allowed_senders, telemetry its own list; a refusal is logged."""
    seqs, log = SeqMemory(), RecordingLogger()
    assert _decide(CommandFrame(CommandCode.ENOUGH, dest=5, sender=11, seq=1), seqs, log) is None
    assert log.messages() == ['Ignoring ENOUGH from 011 (not allowed).']
    stop = CommandFrame(CommandCode.STOP_TELEMETRY, dest=5, sender=7, seq=2)
    assert _decide(stop, seqs, log) is None
    assert log.said('info', 'Ignoring STOP_TELEMETRY from 007 (not allowed).')
    assert _decide(replace(stop, sender=9), seqs, log) == FrameDecision(act=True, ack=True)
    assert _decide(replace(stop, sender=9, seq=3), seqs, log, handle_telemetry=False) is None
    assert _decide(CommandFrame(CommandCode.ENOUGH_TASK, dest=5, sender=11, seq=4), seqs, log,
                   allowed_senders=[]) == FrameDecision(act=True, ack=True)


_skip = pytest.mark.skipif(
    not DRIVER_AVAILABLE, reason="succorfish_driver not built/sourced")


# How long a test waits for acoustic_cmd_node on the graph: on its driver
# topics before the warm-up, and matched with each probe subscription.
_GRAPH_TIMEOUT_S = 15.0
# How long _inject_until_heard keeps trying; how long what it has heard must
# stay unchanged before it returns, so acts from earlier tries still in flight
# are counted; and the most it waits for that.
_HEAR_TIMEOUT_S = 8.0
_SETTLE_S = 0.5
_SETTLE_MAX_S = 3.0
# Seqs a test uses after _inject_until_heard sit this far above its first_seq,
# well clear of the fresh seq each try takes (at most ~30 in _HEAR_TIMEOUT_S).
_LATER_SEQ_OFFSET = 1000


def _start_cmd(responder=teensy_replies, **params):
    args = [
        '-p', 'robot_name:=lolo',
        '-p', 'own_modem_id:=007',
        '-p', 'ack_timeout_s:=0.6',
        '-p', 'max_attempts:=3',
        '-p', 'panic_shouts:=3',
        '-p', 'panic_gap_s:=0.2',
    ]
    for key, value in params.items():
        args.extend(['-p', f'{key}:={value}'])
    st = Stack(responder=responder, profile='teensy').start_driver()
    st.start_probe()
    st.start_node(exe('acoustic_cmd_node'), args)
    # Wait for the node's driver subscription and publisher to be on the graph
    # before the warm-up: under load the node can take longer to start than
    # the warm-up's injection window, and frames injected before then are lost.
    graph = st.probe.node
    joined = wait_until(lambda: graph.count_subscribers(DriverTopics.RX_BYTES_TOPIC) > 0
                        and graph.count_publishers(DriverTopics.TX_BYTES_TOPIC) > 0,
                        timeout=_GRAPH_TIMEOUT_S)
    on_air = joined and _wait_until_on_air(st)
    if not on_air:
        node_out, _ = st.stop()
        assert joined, f'acoustic_cmd_node never joined the driver topics; out:\n{node_out}'
        assert on_air, f'acoustic_cmd_node never acked over the driver; out:\n{node_out}'
    return st


def _collect_matched(st: Stack, msg_type: type, topic: str) -> list[Any]:
    """``st.probe.collect_matched``, stopping the stack and showing the node's output if nothing matches."""
    try:
        return st.probe.collect_matched(msg_type, topic, timeout=_GRAPH_TIMEOUT_S)
    except TimeoutError as why:
        node_out, _ = st.stop()
        raise AssertionError(f'{why}; out:\n{node_out}') from why


# The warm-up sender: not 67, so its seqs and acks stay apart from the test's.
_WARM_UP_SENDER = 100


def _wait_until_on_air(st):
    """Prove pty -> driver -> node -> driver -> pty works before a test starts.

    The node acks an ENOUGH_TASK even when no task is running and then does
    nothing else, so this publishes nothing a test counts. Without it, the
    node's first act or ack can go out before the node and driver have
    matched each other and be lost. Every try uses a fresh seq.
    """
    seq = 1
    deadline = time.time() + _HEAR_TIMEOUT_S
    while time.time() < deadline:
        blob = pack_command(CommandFrame(CommandCode.ENOUGH_TASK, dest=7, sender=_WARM_UP_SENDER, seq=seq))
        st.fake.inject(_frame(_WARM_UP_SENDER, blob))
        # Any try's OK will do: a modem that takes nothing makes each ack wait
        # out the echo, so an OK can come out after later tries were injected.
        if wait_until(lambda: any(c.dest == _WARM_UP_SENDER for c in _commands(st) if c), timeout=0.3):
            # An earlier try can still be acked after this one: let those OKs
            # land, or the test would count them as its own traffic.
            _wait_until_quiet(lambda: sum(c.dest == _WARM_UP_SENDER for c in _commands(st)))
            return True
        seq += 1
    return False


def _commands(st, since=0):
    """Every Command the node put on the air, from byte ``since`` of the pty on."""
    return [unpack_command(blob) for blob in _payloads(st.fake.raw_bytes()[since:])]


def _ok_for(seq):
    """The OK this node (007) sends back to modem 67 for ``seq``."""
    return _dollar_b(pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=seq)))


def _wait_until_quiet(size: Callable[[], int]) -> None:
    """Return once ``size()`` has not changed for _SETTLE_S, or after _SETTLE_MAX_S."""
    end = time.time() + _SETTLE_MAX_S
    count, since = size(), time.time()
    while time.time() < end:
        time.sleep(0.05)
        if size() != count:
            count, since = size(), time.time()
        elif time.time() - since >= _SETTLE_S:
            return


def _inject_until_heard(st, frame_for_seq, heard, first_seq, acked=True, each_try=None):
    """Inject ``frame_for_seq(seq)`` from modem 67 until the probe has heard the node act.

    The node acts once per (sender, seq) and only re-acks a repeat. If its
    first publish went out before the probe's subscription matched, repeating
    that seq would never publish again, so every try uses a fresh seq. Returns
    the seq of the try that was heard (and, with ``acked``, whose OK is on the
    air), or None on timeout.

    Assumes an act lands within _SETTLE_S of the one before it: the caller
    counts what was heard once nothing new has arrived for _SETTLE_S (at most
    _SETTLE_MAX_S), so a later arrival would look like an extra act.
    """
    seq = first_seq
    deadline = time.time() + _HEAR_TIMEOUT_S
    while time.time() < deadline:
        if each_try is not None:
            each_try()
        st.fake.inject(_frame(67, frame_for_seq(seq)))
        if wait_until(
                lambda: len(heard) >= 1 and (not acked or _ok_for(seq) in st.fake.raw_bytes()),
                timeout=0.3):
            # Let any act from an earlier try that was still in flight land
            # before the caller counts what was heard.
            _wait_until_quiet(lambda: len(heard))
            return seq
        seq += 1
    return None


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_targeted_abort_acks_and_publishes():
    """An abort for this modem publishes Empty and answers with OK, once per seq."""
    from std_msgs.msg import Empty

    st = _start_cmd()
    aborts = _collect_matched(st, Empty, Topics.ABORT_TOPIC)

    def abort(seq):
        return pack_command(CommandFrame(CommandCode.ABORT, dest=7, sender=67, seq=seq))

    first_seq = 9
    seq = _inject_until_heard(st, abort, aborts, first_seq=first_seq)
    heard = len(aborts)
    # A repeat of the same seq acks again and does not publish a second abort.
    if seq is not None:
        st.fake.inject(_frame(67, abort(seq)))
        wait_until(lambda: st.fake.raw_bytes().count(_ok_for(seq)) >= 2, timeout=4)
    # Someone else's abort is ignored.
    other_seq = first_seq + _LATER_SEQ_OFFSET
    other = pack_command(CommandFrame(CommandCode.ABORT, dest=5, sender=67, seq=other_seq))
    st.fake.inject(_frame(67, other))
    time.sleep(0.4)
    node_out, _ = st.stop()
    assert seq is not None, node_out
    assert st.fake.raw_bytes().count(_ok_for(seq)) == 2, node_out
    assert len(aborts) == heard, f'heard {heard} by seq {seq}\n{node_out}'
    assert _ok_for(other_seq) not in st.fake.raw_bytes()


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_panic_from_someone_else_aborts_without_ack():
    """Another modem's ABORT_ALL aborts this vehicle with no ack; our own shout and a bad confirm do not."""
    from std_msgs.msg import Empty

    st = _start_cmd()
    start = len(st.fake.raw_bytes())   # after the warm-up's own ack
    aborts = _collect_matched(st, Empty, Topics.ABORT_TOPIC)

    def shout(seq):
        return pack_command(CommandFrame(
            CommandCode.ABORT_ALL, dest=67, sender=67, seq=seq, confirm=CONFIRM_ALL))

    first_seq = 2
    seq = _inject_until_heard(st, shout, aborts, first_seq=first_seq, acked=False)
    heard = len(aborts)
    # Our own shout must not abort us.
    mine = pack_command(CommandFrame(
        CommandCode.ABORT_ALL, dest=7, sender=7, seq=first_seq + _LATER_SEQ_OFFSET,
        confirm=CONFIRM_ALL))
    st.fake.inject(_frame(7, mine))
    bad = pack_command(CommandFrame(
        CommandCode.ABORT_ALL, dest=7, sender=67, seq=first_seq + _LATER_SEQ_OFFSET + 1, confirm=0))
    st.fake.inject(_frame(67, bad))
    time.sleep(0.8)
    node_out, _ = st.stop()
    assert seq is not None, node_out
    assert len(aborts) == heard
    assert not any(
        cmd and cmd.code == CommandCode.OK for cmd in _commands(st, since=start))


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_service_targeted_succeeds_on_ack_and_retries():
    from serial_ping_interfaces.srv import AcousticCommand

    st = _start_cmd()
    time.sleep(1.0)
    client = st.probe.node.create_client(
        AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE)
    assert wait_until(client.service_is_ready, timeout=8)

    def watch():
        answered = set()
        while not stop_watch.is_set():
            for blob in _payloads(st.fake.raw_bytes()):
                cmd = unpack_command(blob)
                if (cmd is None or cmd.code != CommandCode.ABORT
                        or cmd.seq in answered):
                    continue
                answered.add(cmd.seq)
                if len(answered) == 1:
                    continue
                ok = pack_command(CommandFrame(
                    CommandCode.OK, dest=cmd.sender, sender=cmd.dest, seq=cmd.seq))
                st.fake.inject(_frame(cmd.dest, ok))
                return
            time.sleep(0.05)

    stop_watch = threading.Event()
    thread = threading.Thread(target=watch, daemon=True)
    thread.start()
    request = AcousticCommand.Request()
    request.command = 'abort'
    request.target = '005'
    future = client.call_async(request)
    assert wait_until(lambda: future.done(), timeout=8)
    stop_watch.set()
    thread.join(timeout=1)
    result = future.result()
    wire = _commands(st)
    node_out, _ = st.stop()
    assert result is not None and result.success, f'{result}\n{node_out}'
    aborts = [c for c in wire if c and c.code == CommandCode.ABORT]
    assert len(aborts) >= 2, wire
    assert aborts[0].seq != aborts[1].seq
    assert 'ack from 005' in result.message


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_service_gives_up_without_ack_and_panic_does_not_self_abort():
    from std_msgs.msg import Empty
    from serial_ping_interfaces.srv import AcousticCommand

    st = _start_cmd()
    aborts = _collect_matched(st, Empty, Topics.ABORT_TOPIC)
    client = st.probe.node.create_client(
        AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE)
    assert wait_until(client.service_is_ready, timeout=8)

    missed = AcousticCommand.Request()
    missed.command = 'abort'
    missed.target = '005'
    fut = client.call_async(missed)
    assert wait_until(lambda: fut.done(), timeout=8)
    missed_result = fut.result()

    empty = AcousticCommand.Request()
    empty.command = 'abort'
    empty.target = ''
    fut = client.call_async(empty)
    assert wait_until(lambda: fut.done(), timeout=4)
    empty_result = fut.result()

    panic = AcousticCommand.Request()
    panic.command = 'abort_all'
    fut = client.call_async(panic)
    assert wait_until(lambda: fut.done(), timeout=8)
    panic_result = fut.result()
    time.sleep(0.3)
    wire = _commands(st)
    node_out, _ = st.stop()

    assert missed_result is not None and not missed_result.success, node_out
    assert empty_result is not None and not empty_result.success
    assert missed_result.message == 'no ack from 005 after 3 attempts; modem took 3 of 3', missed_result
    assert panic_result is not None and panic_result.success, panic_result
    assert panic_result.message == 'modem took 3 of 3 ABORT_ALL shouts from 007; no ack expected'
    shouts = [c for c in wire if c and c.code == CommandCode.ABORT_ALL]
    assert len(shouts) == 3, wire
    assert all(c.confirm == CONFIRM_ALL and c.sender == 7 for c in shouts)
    assert len({c.seq for c in shouts}) == 3
    assert len(aborts) == 0


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_service_says_when_the_modem_takes_nothing():
    """A modem that never echoes $B<nn> (busy all along): the panic fails and the abort is resent at once."""
    from serial_ping_interfaces.srv import AcousticCommand

    def busy_modem(line: str) -> list[str]:
        return [] if line.startswith('$B') else teensy_replies(line)

    st = _start_cmd(responder=busy_modem)
    client = st.probe.node.create_client(
        AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE)
    assert wait_until(client.service_is_ready, timeout=8)
    results = []
    for command, target in (('abort', '005'), ('abort_all', '')):
        fut = client.call_async(AcousticCommand.Request(command=command, target=target))
        assert wait_until(lambda: fut.done(), timeout=12)
        results.append(fut.result())
    node_out, _ = st.stop()

    abort, panic = results
    assert abort.message == 'no ack from 005 after 3 attempts; modem took 0 of 3', node_out
    assert not abort.success
    assert panic.message == 'modem took 0 of 3 ABORT_ALL shouts from 007; no ack expected', node_out
    assert not panic.success
    # Every attempt the modem did not take is logged as such and sent again.
    assert node_out.count('Modem did not take seq') == 3, node_out


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_abort_for_own_modem_is_local_and_not_transmitted():
    """Aborting this modem acts here and puts nothing on air.

    allowed_senders leaves out this modem on purpose: the operator is on this
    box, so the air-side sender gate does not apply.
    """
    from std_msgs.msg import Empty
    from serial_ping_interfaces.srv import AcousticCommand

    st = _start_cmd(allowed_senders=f'"{_WARM_UP_SENDER}"')
    start = len(st.fake.raw_bytes())   # after the warm-up's own ack
    aborts = _collect_matched(st, Empty, Topics.ABORT_TOPIC)
    client = st.probe.node.create_client(
        AcousticCommand, PackageTopics.ACOUSTIC_COMMAND_SERVICE)
    assert wait_until(client.service_is_ready, timeout=8)

    own = AcousticCommand.Request()
    own.command = 'abort'
    own.target = '007'
    fut = client.call_async(own)
    assert wait_until(lambda: fut.done(), timeout=8)
    result = fut.result()
    wait_until(lambda: len(aborts) >= 1, timeout=3)
    wire = _commands(st, since=start)
    node_out, _ = st.stop()

    assert result is not None and result.success, node_out
    assert len(aborts) == 1
    assert wire == [], wire


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_stop_telemetry_acks_and_service_waits():
    """STOP_TELEMETRY addressed here is acked; the service waits for that OK."""
    from std_msgs.msg import String
    from serial_ping_interfaces.srv import AcousticCommand

    st = _start_cmd(handle_telemetry='true')
    verbs = _collect_matched(st, String, PackageTopics.ACOUSTIC_TELEMETRY_TOPIC)

    def stop_telemetry(seq):
        return pack_command(CommandFrame(CommandCode.STOP_TELEMETRY, dest=7, sender=67, seq=seq))

    first_seq = 11
    seq = _inject_until_heard(st, stop_telemetry, verbs, first_seq=first_seq)
    other_seq = first_seq + _LATER_SEQ_OFFSET
    other = pack_command(CommandFrame(CommandCode.STOP_TELEMETRY, dest=5, sender=67, seq=other_seq))
    st.fake.inject(_frame(67, other))
    time.sleep(0.3)

    client = st.probe.node.create_client(AcousticCommand, '/acoustic_command')
    assert wait_until(client.service_is_ready, timeout=8)

    def watch():
        answered = set()
        while not stop_watch.is_set():
            for sent in _payloads(st.fake.raw_bytes()):
                cmd = unpack_command(sent)
                if (cmd is None or cmd.code != CommandCode.STOP_TELEMETRY
                        or cmd.seq in answered):
                    continue
                answered.add(cmd.seq)
                reply = pack_command(CommandFrame(
                    CommandCode.OK, dest=cmd.sender, sender=cmd.dest, seq=cmd.seq))
                st.fake.inject(_frame(cmd.dest, reply))
                return
            time.sleep(0.05)

    stop_watch = threading.Event()
    thread = threading.Thread(target=watch, daemon=True)
    thread.start()
    request = AcousticCommand.Request()
    request.command = 'stop_telemetry'
    request.target = '005'
    future = client.call_async(request)
    assert wait_until(lambda: future.done(), timeout=8)
    stop_watch.set()
    thread.join(timeout=1)
    result = future.result()
    node_out, _ = st.stop()
    assert seq is not None and _ok_for(seq) in st.fake.raw_bytes(), node_out
    assert verbs and all(msg.data == 'STOP_TELEMETRY' for msg in verbs), verbs
    assert _ok_for(other_seq) not in st.fake.raw_bytes()
    assert result is not None and result.success, f'{result}\n{node_out}'
    assert 'ack from 005' in result.message
    assert 'STOP_TELEMETRY' in result.message


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_stop_telemetry_is_ignored_without_the_telemetry_flag():
    """Without handle_telemetry, a STOP_TELEMETRY for this modem gets no ack and no publish.

    An acked abort goes first, so the telemetry frame reaches a node that is
    already listening, and the probe is already matched on acoustic_telemetry.
    """
    from std_msgs.msg import Empty, String

    st = _start_cmd()
    aborts = _collect_matched(st, Empty, Topics.ABORT_TOPIC)
    verbs = _collect_matched(st, String, PackageTopics.ACOUSTIC_TELEMETRY_TOPIC)

    def abort(seq):
        return pack_command(CommandFrame(CommandCode.ABORT, dest=7, sender=67, seq=seq))

    first_seq = 6
    listening = _inject_until_heard(st, abort, aborts, first_seq=first_seq)
    telemetry_seq = first_seq + _LATER_SEQ_OFFSET
    blob = pack_command(CommandFrame(CommandCode.STOP_TELEMETRY, dest=7, sender=67, seq=telemetry_seq))
    st.fake.inject(_frame(67, blob))
    time.sleep(0.6)
    node_out, _ = st.stop()
    assert listening is not None, node_out
    assert _ok_for(telemetry_seq) not in st.fake.raw_bytes(), node_out
    assert verbs == []


def _repeat_then_other_modem(st, frame_for_seq, seq, other):
    """Repeat ``seq`` (re-acked, not re-acted), then send ``other``, addressed elsewhere."""
    st.fake.inject(_frame(67, frame_for_seq(seq)))
    wait_until(lambda: st.fake.raw_bytes().count(_ok_for(seq)) >= 2, timeout=4)
    st.fake.inject(_frame(67, other))
    time.sleep(0.5)


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_enough_publishes_tst_signal_and_acks():
    """ENOUGH for this modem is a tst signal-unit $enough that waraps_officer accepts; it does not abort."""
    import json

    from std_msgs.msg import Empty, String

    commands = pytest.importorskip(
        'waraps_officer.commands', reason='smarc2 waraps_officer (the tst command parser) not built')

    st = _start_cmd()
    aborts = _collect_matched(st, Empty, Topics.ABORT_TOPIC)
    enoughs = _collect_matched(st, String, Topics.WARA_PS_TST_COMMAND_TOPIC)

    def enough(seq):
        return pack_command(CommandFrame(CommandCode.ENOUGH, dest=7, sender=67, seq=seq))

    first_seq = 11
    other_seq = first_seq + _LATER_SEQ_OFFSET
    seq = _inject_until_heard(st, enough, enoughs, first_seq=first_seq)
    assert seq is not None
    heard = len(enoughs)
    _repeat_then_other_modem(
        st, enough, seq, pack_command(CommandFrame(CommandCode.ENOUGH, dest=5, sender=67, seq=other_seq)))
    node_out, _ = st.stop()
    raw = st.fake.raw_bytes()
    # Acked once and again for the repeat; the frame for modem 5 gets no ack.
    assert raw.count(_ok_for(seq)) == 2, node_out
    assert _ok_for(other_seq) not in raw
    # The repeat and the other modem's frame publish nothing; each try that
    # was heard is its own seq, so no com-uuid appears twice.
    assert len(enoughs) == heard, node_out
    uuids = [json.loads(msg.data)['com-uuid'] for msg in enoughs]
    assert len(set(uuids)) == len(uuids), uuids
    assert len(aborts) == 0
    body = json.loads(enoughs[-1].data)
    assert body['unit'] == '/lolo'
    assert 'task-uuid' not in body and 'tst-uuid' not in body
    parsed = commands.parse_tst(body)
    assert isinstance(parsed, commands.SignalUnit), parsed
    assert parsed.signal == '$enough'
    assert parsed.com_uuid == f'acoustic-enough-067-{seq}'


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_enough_task_signals_only_the_running_task():
    """ENOUGH_TASK is a signal-task $enough for the first executing task, as waraps_officer reads it."""
    import json

    from std_msgs.msg import Empty, String

    commands = pytest.importorskip(
        'waraps_officer.commands', reason='smarc2 waraps_officer (the exec command parser) not built')

    st = _start_cmd()
    aborts = _collect_matched(st, Empty, Topics.ABORT_TOPIC)
    signals = _collect_matched(st, String, Topics.WARA_PS_EXEC_COMMAND_TOPIC)
    pub = st.probe.node.create_publisher(String, Topics.WARA_PS_SENSOR_EXECUTING_TASKS_TOPIC, 10)
    listed = String()
    listed.data = json.dumps([
        {'task-uuid': 'one', 'status': 'running'},
        {'task-uuid': 'two', 'status': 'started'},
    ])
    assert wait_until(lambda: pub.get_subscription_count() > 0, timeout=_GRAPH_TIMEOUT_S)
    for _ in range(8):
        pub.publish(listed)
        time.sleep(0.05)

    def enough_task(seq):
        return pack_command(CommandFrame(CommandCode.ENOUGH_TASK, dest=7, sender=67, seq=seq))

    # The executing-task list is re-published each try: the node may not have
    # matched it yet either.
    first_seq = 21
    other_seq = first_seq + _LATER_SEQ_OFFSET
    seq = _inject_until_heard(
        st, enough_task, signals, first_seq=first_seq, each_try=lambda: pub.publish(listed))
    assert seq is not None
    heard = len(signals)
    _repeat_then_other_modem(
        st, enough_task, seq,
        pack_command(CommandFrame(CommandCode.ENOUGH_TASK, dest=5, sender=67, seq=other_seq)))
    node_out, _ = st.stop()
    raw = st.fake.raw_bytes()
    assert raw.count(_ok_for(seq)) == 2, node_out
    assert _ok_for(other_seq) not in raw
    assert len(signals) == heard, node_out
    uuids = [json.loads(msg.data)['com-uuid'] for msg in signals]
    assert len(set(uuids)) == len(uuids), uuids
    assert len(aborts) == 0
    body = json.loads(signals[-1].data)
    parsed = commands.parse_exec_command(body)
    assert isinstance(parsed, commands.SignalTask), parsed
    # Only the running task; 'two' stays queued.
    assert parsed.task_uuid == 'one'
    assert parsed.signal == '$enough'
    assert parsed.com_uuid == f'acoustic-enough-task-067-{seq}'


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_enough_service_waits_for_ok():
    from serial_ping_interfaces.srv import AcousticCommand

    st = _start_cmd()
    time.sleep(1.0)
    client = st.probe.node.create_client(AcousticCommand, '/acoustic_command')
    assert wait_until(client.service_is_ready, timeout=8)

    def watch():
        answered = set()
        while not stop_watch.is_set():
            for sent in _payloads(st.fake.raw_bytes()):
                cmd = unpack_command(sent)
                if (cmd is None or cmd.code != CommandCode.ENOUGH
                        or cmd.seq in answered):
                    continue
                answered.add(cmd.seq)
                reply = pack_command(CommandFrame(
                    CommandCode.OK, dest=cmd.sender, sender=cmd.dest, seq=cmd.seq))
                st.fake.inject(_frame(cmd.dest, reply))
                return
            time.sleep(0.05)

    stop_watch = threading.Event()
    thread = threading.Thread(target=watch, daemon=True)
    thread.start()
    request = AcousticCommand.Request()
    request.command = 'enough'
    request.target = '005'
    future = client.call_async(request)
    assert wait_until(lambda: future.done(), timeout=8)
    stop_watch.set()
    thread.join(timeout=1)
    result = future.result()
    node_out, _ = st.stop()
    sent = [c for c in _commands(st) if c and c.code == CommandCode.ENOUGH]
    assert sent and sent[0].dest == 5, node_out
    assert result is not None and result.success, f'{result}\n{node_out}'
    assert 'ENOUGH' in result.message
