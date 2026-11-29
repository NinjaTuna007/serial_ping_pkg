"""DCCL ``Command`` (id 126) plus the accept rules for it.

The on-air frame is ``pack_command`` bytes inside a one-shot ``$B`` broadcast.
CRC-8 lives in ``dccl_codec``; a frame that fails it never becomes a ``CommandFrame``.

``code`` values (``CommandCode``):

* ``1`` ABORT — act only when ``dest`` is this modem and ``confirm`` is 0
* ``2`` ABORT_ALL — panic, only when ``confirm`` is ``0xA11``. The
  sender does not abort; it is the control center.
* ``3`` START_TELEMETRY — beacon begins telemetry; ``dest`` is the beacon
* ``4`` STOP_TELEMETRY — beacon stops telemetry; ``dest`` is the beacon
* ``5`` OK — ack of a targeted abort, enough, or telemetry start/stop.
  Panic does not get an ack. ``dest`` is whoever sent the command.
* ``6`` ENOUGH — act only when ``dest`` is this modem and ``confirm`` is 0.
  Clears the current WARAPS mission. It does not raise the emergency flag.
* ``7`` ENOUGH_TASK — same address rules. Enoughs only the task the
  vehicle is running. The rest of the queue stays.

Modem ``000`` is not a wildcard. A missing or zero target is not a panic.
"""

from dataclasses import dataclass
from enum import IntEnum

from serial_ping_pkg.tuper_owtt import teensy_interface as ti


class CommandCode(IntEnum):
    """DCCL ``Command.code``. The numbers are the wire format: never renumber.

    The lowercase member name is the word for the ``acoustic_command`` service
    and the WARA-PS action (``acoustic_<word>``).
    """

    ABORT = 1
    ABORT_ALL = 2
    START_TELEMETRY = 3
    STOP_TELEMETRY = 4
    OK = 5
    ENOUGH = 6
    ENOUGH_TASK = 7


# Codes an operator or an action can ask for. OK is only ever an ack.
REQUEST_CODES = tuple(code for code in CommandCode if code is not CommandCode.OK)

# Words that are not member names: the START / STOP that the inference node
# and Foxglove put in MQTT requests. ABORT_ALL has no short alias on purpose:
# a fleet-wide panic is asked for by its full name only.
_WORD_ALIASES = {
    'START': CommandCode.START_TELEMETRY,
    'STOP': CommandCode.STOP_TELEMETRY,
}

CONFIRM_ALL = 0xA11


@dataclass(frozen=True)
class CommandFrame:
    """One DCCL ``Command`` as it goes on the air.

    ``dest``, ``sender`` are modem ids 0-255, ``seq`` 0-65535 per sender, and
    ``confirm`` is 0, or ``CONFIRM_ALL`` on an ``ABORT_ALL`` shout.
    """

    code: CommandCode
    dest: int
    sender: int
    seq: int
    confirm: int = 0


def modem_int(value):
    """Modem address as 1–255, or ``None`` when it is missing, 0, or not an id."""
    if value is None or isinstance(value, bool):
        return None
    mid = ti.normalize_modem_id(value)
    if len(mid) != 3 or not mid.isdigit():
        return None
    number = int(mid)
    if number < 1 or number > 255:
        return None
    return number


def parse_command(text: str | None) -> CommandCode | None:
    """Service, action or MQTT word to the code it requests, or None when it is not one.

    Case and ``-`` / ``_`` do not matter. ``OK`` is an ack, not a request.
    """
    key = '' if text is None else str(text).strip().upper().replace('-', '_')
    code = _WORD_ALIASES.get(key) or CommandCode.__members__.get(key)
    return code if code in REQUEST_CODES else None


def parse_target(text: str | None) -> int | None:
    """One modem id 1-255, or None for "do not transmit".

    None covers empty, ``0``, ``000``, ``all`` and anything else that is not
    an id: ``abort_all`` needs no target and is handled before this.
    """
    return modem_int('' if text is None else str(text).strip())


def pack_command(frame: CommandFrame) -> bytes:
    """Encode ``frame`` as a DCCL ``Command`` plus CRC-8. Raises ``ValueError`` on a bad field."""
    from serial_ping_pkg.common.dccl_codec import _ensure_dccl, pack
    _ensure_dccl()
    from serial_ping_pkg.common import dccl_acoustic_pb2 as pb

    code = CommandCode(frame.code)
    for name, value, limit in (
            ('dest', frame.dest, 255), ('sender', frame.sender, 255),
            ('seq', frame.seq, 65535), ('confirm', frame.confirm, 65535)):
        if value < 0 or value > limit:
            raise ValueError(f'{name} {value} out of range')
    msg = pb.Command(
        code=int(code), dest=frame.dest, sender=frame.sender, seq=frame.seq,
        confirm=frame.confirm)
    return pack(msg)


def unpack_command(blob: bytes | bytearray | memoryview | str) -> CommandFrame | None:
    """Return the ``CommandFrame`` in ``blob``, or ``None`` when it is not a valid ``Command``.

    A code outside ``CommandCode`` is not a valid command.
    """
    if isinstance(blob, str):
        try:
            raw = blob.encode('latin-1')
        except UnicodeEncodeError:
            return None
    elif isinstance(blob, (bytes, bytearray, memoryview)):
        raw = bytes(blob)
    else:
        return None
    try:
        from serial_ping_pkg.common.dccl_codec import _ensure_dccl, unpack
        _ensure_dccl()
        msg = unpack(raw)
    except Exception:
        return None
    name = getattr(getattr(msg, 'DESCRIPTOR', None), 'name', None)
    if name != 'Command':
        return None
    try:
        return CommandFrame(
            code=CommandCode(int(msg.code)),
            dest=int(msg.dest),
            sender=int(msg.sender),
            seq=int(msg.seq),
            confirm=int(msg.confirm),
        )
    except (AttributeError, TypeError, ValueError):
        return None


def sender_allowed(sender, allow):
    """Empty allow-list accepts anyone. Otherwise ``sender`` must be listed."""
    if not allow:
        return True
    allowed = set()
    for item in allow:
        number = modem_int(item)
        if number is not None:
            allowed.add(number)
    return int(sender) in allowed


def ack_matches(
    cmd: CommandFrame,
    envelope_id: int | str,
    seq: int,
    own_id: int | str,
    expect_sender: int | None = None,
) -> bool:
    """True when this OK closes a targeted command we sent.

    ``seq`` must match, ``dest`` must be us, and the payload sender must be
    the modem that transmitted the frame. ``expect_sender`` limits whose ack
    counts (the modem we told to abort).
    """
    own = modem_int(own_id)
    if not is_beacon_ok(cmd, envelope_id) or own is None:
        return False
    if cmd.dest != own or cmd.seq != int(seq):
        return False
    if expect_sender is not None and cmd.sender != int(expect_sender):
        return False
    return True


def enough_applies(cmd: CommandFrame | None, own_id: int | str) -> bool:
    """True when this vehicle should enough its current WARAPS mission."""
    own = modem_int(own_id)
    if own is None or cmd is None:
        return False
    return (cmd.code is CommandCode.ENOUGH and cmd.confirm == 0
            and cmd.dest == own)


def enough_tst_body(unit_name: str) -> dict:
    """JSON object the MQTT bridge would deliver for a tst ``$enough``.

    Same shape as the QGIS ``signal-unit`` on ``tst/command``. No tst uuid:
    wasp enoughs every task this vehicle is running and leaves the emergency
    flag down. Raises ``ValueError`` for an empty unit: a signal to no unit
    reaches nobody.
    """
    name = str(unit_name).strip().strip('/')
    if not name:
        raise ValueError(f'enough_tst_body: unit name {unit_name!r} is empty; pass the robot_name')
    return {
        'receiver': name,
        'signal': '$enough',
        'unit': f'/{name}',
        'command': 'signal-unit',
        'sender': 'acoustic',
    }


def enough_task_applies(cmd: CommandFrame | None, own_id: int | str) -> bool:
    """True when this vehicle should enough only the task it is running."""
    own = modem_int(own_id)
    if own is None or cmd is None:
        return False
    return (cmd.code is CommandCode.ENOUGH_TASK and cmd.confirm == 0
            and cmd.dest == own)


def current_task_uuid(payload):
    """First ``task-uuid`` in a WARA-PS executing-tasks document.

    The task handler publishes that list with the running task first.
    """
    import json
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return None
    tasks = data
    if isinstance(data, dict):
        tasks = data.get('tasks-executing', data.get('tasks_executing'))
    if not isinstance(tasks, list) or not tasks:
        return None
    first = tasks[0]
    if not isinstance(first, dict):
        return None
    task_uuid = first.get('task-uuid')
    if not task_uuid:
        return None
    return str(task_uuid)


def enough_task_exec_body(task_uuid):
    """``signal-task`` ``$enough`` for one task. The rest of the queue stays."""
    return {
        'command': 'signal-task',
        'signal': '$enough',
        'task-uuid': str(task_uuid),
        'sender': 'acoustic',
    }


def abort_applies(cmd: CommandFrame | None, own_id: int | str) -> bool:
    """True when this vehicle should publish the SMARC abort for ``cmd``.

    ``ABORT_ALL`` stops every other modem. The sender is the control center
    and stays up, even if this process is the one that transmitted the frame.
    """
    own = modem_int(own_id)
    if own is None or cmd is None:
        return False
    if cmd.code is CommandCode.ABORT and cmd.confirm == 0 and cmd.dest == own:
        return True
    if (cmd.code is CommandCode.ABORT_ALL and cmd.confirm == CONFIRM_ALL
            and cmd.sender != own):
        return True
    return False


def beacon_verb(cmd: CommandFrame | None, own_id: int | str, envelope_id: int | str) -> CommandCode | None:
    """``START_TELEMETRY`` or ``STOP_TELEMETRY`` when this beacon should act.

    ``dest`` must be this beacon, ``sender`` must be the modem that actually
    transmitted the frame, and ``confirm`` must be 0. Anything else is ``None``.
    """
    own = modem_int(own_id)
    envelope = modem_int(envelope_id)
    if cmd is None or own is None or envelope is None:
        return None
    if cmd.sender != envelope or cmd.dest != own or cmd.confirm != 0:
        return None
    if cmd.code in (CommandCode.START_TELEMETRY, CommandCode.STOP_TELEMETRY):
        return cmd.code
    return None


def is_beacon_ok(cmd: CommandFrame | None, envelope_id: int | str) -> bool:
    """True for an OK whose payload sender is the modem that sent the frame."""
    envelope = modem_int(envelope_id)
    if cmd is None or envelope is None:
        return False
    return (cmd.code is CommandCode.OK and cmd.confirm == 0
            and cmd.sender == envelope)


class SeqMemory:
    """Remember the last command sequence acted on for each sender.

    A repeated ``seq`` from the same sender is a modem retry or a replay.
    Frames that do not apply to this vehicle are not recorded, so a command
    aimed at someone else does not burn the sequence.
    """

    def __init__(self):
        self._last = {}

    def already_acted(self, sender, seq):
        return self._last.get(int(sender)) == int(seq)

    def remember(self, sender, seq):
        self._last[int(sender)] = int(seq)
