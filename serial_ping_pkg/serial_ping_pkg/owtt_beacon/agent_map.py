"""Modem address to WARA-PS agent.

The acoustic header carries a modem id. Which vehicle a frame is from is the
beacon, ``beacon.name`` on ``beacon.modem_id``, not the payload and not which
stick heard it.
"""

from dataclasses import dataclass

from serial_ping_pkg.common.acoustic_command import CommandCode, modem_int
from serial_ping_pkg.tuper_owtt import teensy_interface as ti

# The beacon every owtt_beacon node assumes when nothing names it: LoLo and
# its field modem. The beacon's own modem, the surface units' and action
# node's beacon row, and the fake world's must agree, or a bare run stops
# hearing the beacon. A bench beacon passes its own id.
DEFAULT_BEACON_NAME = 'lolo'
DEFAULT_BEACON_MODEM_ID = '007'


@dataclass(frozen=True)
class Agent:
    """An underwater agent the sticks can command, by its acoustic modem id."""

    name: str
    modem_id: str   # three digits, e.g. '007'; any spelling of a modem id is normalised

    def __post_init__(self) -> None:
        number = modem_int(self.modem_id)
        if number is None:
            raise ValueError(f'{self.name}: {self.modem_id!r} is not a modem id (1..255)')
        object.__setattr__(self, 'modem_id', ti.normalize_modem_id(number))


def resolve_acoustic_goal(
    command: CommandCode,
    goal: object,
    beacon: Agent | None,
) -> str:
    """The ``AcousticCommand`` target for a WARA-PS action goal: a modem id, or '' for ``ABORT_ALL``.

    ``target`` in the goal may be the beacon's name or a modem id. Raises
    ``ValueError`` saying why when the goal names no target or an unknown agent.
    """
    if command is CommandCode.ABORT_ALL:
        # A shout to every modem: the service ignores the target.
        return ''
    if not isinstance(goal, dict):
        raise ValueError('goal must be a JSON object')
    target = goal.get('target')
    if target in (None, ''):
        raise ValueError('target agent is required')

    number = modem_int(target)
    if number is not None:
        return f'{number:03d}'
    if beacon is None or str(target) != beacon.name:
        raise ValueError(f'unknown agent {target}')
    return beacon.modem_id
