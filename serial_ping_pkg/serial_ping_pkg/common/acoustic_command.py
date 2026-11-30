"""DCCL ``Command`` (id 126): the codes, the frame and its wire packing.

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
Who acts on and acks a heard frame is ``command_rules``.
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

# The beacon's telemetry on/off codes; the beacon reads their names on acoustic_telemetry.
TELEMETRY_CODES = (CommandCode.START_TELEMETRY, CommandCode.STOP_TELEMETRY)

# Words that are not member names: the START / STOP that the inference node
# and Foxglove put in MQTT requests. ABORT_ALL has no short alias on purpose:
# a fleet-wide panic is asked for by its full name only.
_WORD_ALIASES = {
    'START': CommandCode.START_TELEMETRY,
    'STOP': CommandCode.STOP_TELEMETRY,
}

CONFIRM_ALL = 0xA11

# Field ranges in the DCCL Command (dccl_acoustic.proto): modem ids are one byte,
# seq and confirm two bytes.
_MODEM_ID_MAX = 255
# A sender's command sequence runs 1..SEQ_MAX and wraps; 0 is never sent.
SEQ_MAX = 0xFFFF
_CONFIRM_MAX = 0xFFFF


@dataclass(frozen=True)
class CommandFrame:
    """One DCCL ``Command`` as it goes on the air.

    ``dest``, ``sender`` are modem ids 0-255, ``seq`` 1..SEQ_MAX per sender, and
    ``confirm`` is 0, or ``CONFIRM_ALL`` on an ``ABORT_ALL`` shout.
    """

    code: CommandCode
    dest: int
    sender: int
    seq: int
    confirm: int = 0


def next_seq(seq: int) -> int:
    """The sequence number after ``seq``: 1..SEQ_MAX, wrapping past SEQ_MAX back to 1, never 0."""
    return 1 if seq >= SEQ_MAX else seq + 1


def modem_int(value: int | str | None) -> int | None:
    """Modem address as 1–255, or ``None`` when it is missing, 0, or not an id."""
    if value is None or isinstance(value, bool):
        return None
    mid = ti.normalize_modem_id(value)
    if len(mid) != 3 or not mid.isdigit():
        return None
    number = int(mid)
    if number < 1 or number > _MODEM_ID_MAX:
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
            ('dest', frame.dest, _MODEM_ID_MAX), ('sender', frame.sender, _MODEM_ID_MAX),
            ('seq', frame.seq, SEQ_MAX), ('confirm', frame.confirm, _CONFIRM_MAX)):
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
