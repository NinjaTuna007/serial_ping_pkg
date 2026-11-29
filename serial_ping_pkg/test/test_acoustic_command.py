"""Acoustic Command (DCCL id 126): accept rules and the abort node on a pty."""

import threading
import time
from dataclasses import replace

import pytest

from serial_ping_interfaces.msg import Topics as PackageTopics
from smarc_msgs.msg import Topics
from serial_ping_pkg.common.acoustic_command import (
    CONFIRM_ALL,
    CommandCode,
    CommandFrame,
    abort_applies,
    ack_matches,
    beacon_verb,
    current_task_uuid,
    enough_applies,
    enough_task_applies,
    enough_task_exec_body,
    enough_tst_body,
    pack_command,
    parse_command,
    parse_target,
    unpack_command,
)
from serial_ping_pkg.common.dccl_codec import _ensure_dccl, crc8_atm, pack_pose

_ensure_dccl()

from full_stack_harness import (  # noqa: E402
    DRIVER_AVAILABLE,
    Stack,
    exe,
    teensy_responder,
    wait_until,
)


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


_skip = pytest.mark.skipif(
    not DRIVER_AVAILABLE, reason="succorfish_driver not built/sourced")


def _start_cmd(**params):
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
    st = Stack(responder=teensy_responder, profile='teensy').start_driver()
    st.start_probe()
    st.start_node(exe('acoustic_cmd_node'), args)
    return st


def _commands(st):
    return [unpack_command(blob) for blob in _payloads(st.fake.raw_bytes())]


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_targeted_abort_acks_and_publishes():
    """An abort for this modem publishes Empty and answers with OK."""
    from std_msgs.msg import Empty

    st = _start_cmd()
    aborts = st.probe.collect(Empty, Topics.ABORT_TOPIC)
    time.sleep(0.5)
    blob = pack_command(CommandFrame(CommandCode.ABORT, dest=7, sender=67, seq=9))
    ok = pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=9))
    # The first frames can be published before the rx subscription matches.
    deadline = time.time() + 8
    while time.time() < deadline and not (
            _dollar_b(ok) in st.fake.raw_bytes() and len(aborts) >= 1):
        st.fake.inject(_frame(67, blob))
        time.sleep(0.3)
    saw = _dollar_b(ok) in st.fake.raw_bytes()
    got_abort = len(aborts) >= 1
    # A repeat of the same seq acks again and does not publish a second abort.
    st.fake.inject(_frame(67, blob))
    wait_until(
        lambda: st.fake.raw_bytes().count(_dollar_b(ok)) >= 2, timeout=4)
    # Someone else's abort is ignored.
    other = pack_command(CommandFrame(CommandCode.ABORT, dest=5, sender=67, seq=10))
    st.fake.inject(_frame(67, other))
    time.sleep(0.4)
    node_out, _ = st.stop()
    assert saw and got_abort, node_out
    assert len(aborts) == 1


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_panic_from_someone_else_aborts_without_ack():
    from std_msgs.msg import Empty

    st = _start_cmd()
    aborts = st.probe.collect(Empty, Topics.ABORT_TOPIC)
    time.sleep(0.5)
    blob = pack_command(CommandFrame(
        CommandCode.ABORT_ALL, dest=67, sender=67, seq=2, confirm=CONFIRM_ALL))
    deadline = time.time() + 8
    while time.time() < deadline and len(aborts) < 1:
        st.fake.inject(_frame(67, blob))
        time.sleep(0.3)
    # Our own shout must not abort us.
    mine = pack_command(CommandFrame(
        CommandCode.ABORT_ALL, dest=7, sender=7, seq=3, confirm=CONFIRM_ALL))
    st.fake.inject(_frame(7, mine))
    bad = pack_command(CommandFrame(CommandCode.ABORT_ALL, dest=7, sender=67, seq=4, confirm=0))
    st.fake.inject(_frame(67, bad))
    got = wait_until(lambda: len(aborts) == 1, timeout=4)
    time.sleep(0.4)
    node_out, _ = st.stop()
    assert got, node_out
    assert len(aborts) == 1
    assert not any(
        cmd and cmd.code == CommandCode.OK for cmd in _commands(st))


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
    aborts = st.probe.collect(Empty, Topics.ABORT_TOPIC)
    time.sleep(1.0)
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
    assert panic_result is not None and panic_result.success, panic_result
    assert 'no ack expected' in panic_result.message
    shouts = [c for c in wire if c and c.code == CommandCode.ABORT_ALL]
    assert len(shouts) == 3, wire
    assert all(c.confirm == CONFIRM_ALL and c.sender == 7 for c in shouts)
    assert len({c.seq for c in shouts}) == 3
    assert len(aborts) == 0


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_abort_for_own_modem_is_local_and_not_transmitted():
    """Aborting this modem acts here and puts nothing on air.

    allowed_senders leaves out this modem on purpose: the operator is on this
    box, so the air-side sender gate does not apply.
    """
    from std_msgs.msg import Empty
    from serial_ping_interfaces.srv import AcousticCommand

    st = _start_cmd(allowed_senders='"100"')
    aborts = st.probe.collect(Empty, Topics.ABORT_TOPIC)
    time.sleep(1.0)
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
    wire = _commands(st)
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
    verbs = st.probe.collect(String, PackageTopics.ACOUSTIC_TELEMETRY_TOPIC)
    time.sleep(0.5)
    blob = pack_command(CommandFrame(CommandCode.STOP_TELEMETRY, dest=7, sender=67, seq=11))
    ok = pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=11))
    deadline = time.time() + 8
    while time.time() < deadline and not (
            _dollar_b(ok) in st.fake.raw_bytes() and len(verbs) >= 1):
        st.fake.inject(_frame(67, blob))
        time.sleep(0.3)
    other = pack_command(CommandFrame(CommandCode.STOP_TELEMETRY, dest=5, sender=67, seq=12))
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
    assert _dollar_b(ok) in st.fake.raw_bytes(), node_out
    assert verbs and all(msg.data == 'STOP_TELEMETRY' for msg in verbs), verbs
    stray = pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=12))
    assert _dollar_b(stray) not in st.fake.raw_bytes()
    assert result is not None and result.success, f'{result}\n{node_out}'
    assert 'ack from 005' in result.message
    assert 'STOP_TELEMETRY' in result.message


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_stop_telemetry_is_ignored_without_the_telemetry_flag():
    st = _start_cmd()
    time.sleep(0.5)
    blob = pack_command(CommandFrame(CommandCode.STOP_TELEMETRY, dest=7, sender=67, seq=6))
    st.fake.inject(_frame(67, blob))
    time.sleep(0.6)
    node_out, _ = st.stop()
    assert not any(
        cmd and cmd.code == CommandCode.OK for cmd in _commands(st)), node_out


def _send_until_acked(st, blob, ok, published):
    """Inject ``blob`` from modem 67 until its OK is on the air and something was published."""
    deadline = time.time() + 8
    while time.time() < deadline and not (
            _dollar_b(ok) in st.fake.raw_bytes() and len(published) >= 1):
        st.fake.inject(_frame(67, blob))
        time.sleep(0.3)


def _repeat_then_other_modem(st, blob, ok, other):
    """Repeat ``blob`` (re-acked, not re-acted), then send ``other``, addressed elsewhere."""
    st.fake.inject(_frame(67, blob))
    wait_until(lambda: st.fake.raw_bytes().count(_dollar_b(ok)) >= 2, timeout=4)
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
    aborts = st.probe.collect(Empty, Topics.ABORT_TOPIC)
    enoughs = st.probe.collect(String, Topics.WARA_PS_TST_COMMAND_TOPIC)
    time.sleep(0.8)
    blob = pack_command(CommandFrame(CommandCode.ENOUGH, dest=7, sender=67, seq=11))
    ok = pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=11))
    _send_until_acked(st, blob, ok, enoughs)
    _repeat_then_other_modem(
        st, blob, ok, pack_command(CommandFrame(CommandCode.ENOUGH, dest=5, sender=67, seq=12)))
    node_out, _ = st.stop()
    raw = st.fake.raw_bytes()
    # Acked once and again for the repeat; the frame for modem 5 gets no ack.
    assert raw.count(_dollar_b(ok)) == 2, node_out
    assert _dollar_b(pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=12))) not in raw
    assert len(enoughs) == 1, node_out
    assert len(aborts) == 0
    body = json.loads(enoughs[0].data)
    assert body['unit'] == '/lolo'
    assert 'task-uuid' not in body and 'tst-uuid' not in body
    parsed = commands.parse_tst(body)
    assert isinstance(parsed, commands.SignalUnit), parsed
    assert parsed.signal == '$enough'
    assert parsed.com_uuid == 'acoustic-enough-067-11'


@_skip
@pytest.mark.skipif(exe('acoustic_cmd_node') is None, reason="node not built")
def test_enough_task_signals_only_the_running_task():
    """ENOUGH_TASK is a signal-task $enough for the first executing task, as waraps_officer reads it."""
    import json

    from std_msgs.msg import Empty, String

    commands = pytest.importorskip(
        'waraps_officer.commands', reason='smarc2 waraps_officer (the exec command parser) not built')

    st = _start_cmd()
    aborts = st.probe.collect(Empty, Topics.ABORT_TOPIC)
    signals = st.probe.collect(String, Topics.WARA_PS_EXEC_COMMAND_TOPIC)
    pub = st.probe.node.create_publisher(String, Topics.WARA_PS_SENSOR_EXECUTING_TASKS_TOPIC, 10)
    listed = String()
    listed.data = json.dumps([
        {'task-uuid': 'one', 'status': 'running'},
        {'task-uuid': 'two', 'status': 'started'},
    ])
    time.sleep(0.6)
    for _ in range(8):
        pub.publish(listed)
        time.sleep(0.05)
    blob = pack_command(CommandFrame(CommandCode.ENOUGH_TASK, dest=7, sender=67, seq=21))
    ok = pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=21))
    deadline = time.time() + 8
    while time.time() < deadline and not (
            _dollar_b(ok) in st.fake.raw_bytes() and len(signals) >= 1):
        st.fake.inject(_frame(67, blob))
        pub.publish(listed)
        time.sleep(0.3)
    _repeat_then_other_modem(
        st, blob, ok, pack_command(CommandFrame(CommandCode.ENOUGH_TASK, dest=5, sender=67, seq=22)))
    node_out, _ = st.stop()
    raw = st.fake.raw_bytes()
    assert raw.count(_dollar_b(ok)) == 2, node_out
    assert _dollar_b(pack_command(CommandFrame(CommandCode.OK, dest=67, sender=7, seq=22))) not in raw
    assert len(signals) == 1, node_out
    assert len(aborts) == 0
    body = json.loads(signals[0].data)
    parsed = commands.parse_exec_command(body)
    assert isinstance(parsed, commands.SignalTask), parsed
    # Only the running task; 'two' stays queued.
    assert parsed.task_uuid == 'one'
    assert parsed.signal == '$enough'
    assert parsed.com_uuid == 'acoustic-enough-task-067-21'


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
