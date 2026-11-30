"""Who acts on a heard acoustic ``Command``, who acks it, and which repeats are duplicates.

``acoustic_command`` is the wire format; these are the rules a receiver
applies to a decoded ``CommandFrame``. ``decide_on_frame`` is the whole accept
decision of ``acoustic_cmd_node``; the other rules are shared with the
surface unit (``is_beacon_ok``) and the tests.
"""

from collections.abc import Iterable
from dataclasses import dataclass

from serial_ping_pkg.common.acoustic_command import CONFIRM_ALL, CommandCode, CommandFrame, modem_int
from serial_ping_pkg.common.node_logger import NodeLogger


@dataclass(frozen=True)
class FrameDecision:
    """What a receiver does with a heard command that is addressed to it."""

    act: bool   # first time this (sender, seq) is heard: do what it asks
    ack: bool   # answer with an OK; also for a repeat, as the first OK may have been lost


def sender_allowed(sender: int, allow: Iterable[int | str]) -> bool:
    """Empty allow-list accepts anyone. Otherwise ``sender`` must be listed."""
    if not allow:
        return True
    allowed: set[int] = set()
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


def enough_task_applies(cmd: CommandFrame | None, own_id: int | str) -> bool:
    """True when this vehicle should enough only the task it is running."""
    own = modem_int(own_id)
    if own is None or cmd is None:
        return False
    return (cmd.code is CommandCode.ENOUGH_TASK and cmd.confirm == 0
            and cmd.dest == own)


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

    def __init__(self) -> None:
        """Remember nothing yet."""
        self._last: dict[int, int] = {}   # sender -> last seq acted on

    def already_acted(self, sender: int, seq: int) -> bool:
        """True when ``seq`` is the last one acted on from ``sender``."""
        return self._last.get(int(sender)) == int(seq)

    def remember(self, sender: int, seq: int) -> None:
        """Record ``seq`` as the last one acted on from ``sender``."""
        self._last[int(sender)] = int(seq)


def decide_on_frame(
    cmd: CommandFrame,
    own_id: int | None,
    *,
    handle_telemetry: bool,
    allowed_senders: list[int],
    telemetry_senders: list[int],
    seqs: SeqMemory,
    logger: NodeLogger,
) -> FrameDecision | None:
    """What to do with a heard command, or None when it is not ours.

    ``cmd`` is a request (not an OK) whose payload sender already matched the
    modem that transmitted it. None: not addressed to this modem with the right
    confirm, a telemetry command where ``handle_telemetry`` is off, or a sender
    not on its allow-list (logged); nothing is done and nothing is acked.
    Otherwise ``act`` is True the first time the (sender, seq) is heard, which
    is then remembered in ``seqs``; a modem duplicate is not acted on again.
    ``ack`` is True for every command but ABORT_ALL, a shout that is never acked.
    Not thread-safe: callers serialise access to ``seqs``.
    """
    if own_id is None:
        return None
    code = cmd.code
    if code in (CommandCode.ABORT, CommandCode.ABORT_ALL):
        applies, allow = abort_applies(cmd, own_id), allowed_senders
    elif code is CommandCode.ENOUGH:
        applies, allow = enough_applies(cmd, own_id), allowed_senders
    elif code is CommandCode.ENOUGH_TASK:
        applies, allow = enough_task_applies(cmd, own_id), allowed_senders
    elif beacon_verb(cmd, own_id, cmd.sender) is not None:
        # Telemetry has its own allow-list: who may switch the beacon on and off.
        applies, allow = handle_telemetry, telemetry_senders
    else:
        return None
    if not applies:
        return None
    if not sender_allowed(cmd.sender, allow):
        logger.info(f"Ignoring {code.name} from {cmd.sender:03d} (not allowed).", throttle_duration_sec=5.0)
        return None
    fresh = not seqs.already_acted(cmd.sender, cmd.seq)
    if fresh:
        seqs.remember(cmd.sender, cmd.seq)
    return FrameDecision(act=fresh, ack=code is not CommandCode.ABORT_ALL)
