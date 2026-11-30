"""Modem address to WARA-PS agent.

The acoustic header carries a modem id. LoLo versus SAM is this table, not
the behavior-tree string in the payload and not which stick heard the ping.
``beacon.name`` / ``beacon.modem_id`` always overwrite the entry of that
name, so an existing launch arg still retargets the one beacon.
"""

from collections.abc import Iterable

from serial_ping_pkg.common.acoustic_command import (
    REQUEST_CODES,
    CommandCode,
    modem_int,
    parse_command,
)
from serial_ping_pkg.tuper_owtt import teensy_interface as ti

# The beacon every owtt_beacon node assumes when nothing names it: LoLo and
# its field modem. The beacon's own modem, the surface units' and action
# node's beacon row, and the fake world's must agree, or a bare run stops
# hearing the beacon. A bench beacon passes its own id.
DEFAULT_BEACON_NAME = 'lolo'
DEFAULT_BEACON_MODEM_ID = '007'


class Agent:
    def __init__(self, name: str, modem_id: str, domain: str = 'subsurface', realsim: str = 'real',
                 commands: Iterable[CommandCode] | None = None, mqtt_name: str = '') -> None:
        """``commands`` are what a stick may send this agent; None allows every request."""
        self.name = str(name)
        self.modem_id = modem_id
        self.domain = domain or 'subsurface'
        self.realsim = realsim or 'real'
        self.commands = set(commands) if commands else set(REQUEST_CODES)
        self.mqtt_name = mqtt_name or ''


def _modem(value: int | str | None) -> str:
    """Three-digit modem id, or '' when ``value`` is missing or not an id."""
    if value in (None, ''):
        return ''
    number = modem_int(value)
    if number is None:
        return ''
    return ti.normalize_modem_id(number)


def _command_codes(name: str, words: str | list | None) -> list[CommandCode] | None:
    """The yaml ``commands`` of agent ``name`` (list or comma string) as codes; None if unset."""
    if isinstance(words, str):
        words = [part.strip() for part in words.split(',') if part.strip()]
    if not words:
        return None
    codes = []
    for word in words:
        code = parse_command(word)
        if code is None:
            raise ValueError(
                f'agents.{name}.commands: {word!r} is not a command; use '
                + ', '.join(known.name.lower() for known in REQUEST_CODES))
        codes.append(code)
    return codes


def _one(name: str, spec: dict | None) -> Agent | None:
    """The ``Agent`` for one yaml row, or None when it has no usable modem id."""
    spec = spec or {}
    modem_id = _modem(spec.get('modem_id'))
    if not modem_id:
        return None
    commands = _command_codes(name, spec.get('commands'))
    return Agent(
        name=name,
        modem_id=modem_id,
        domain=spec.get('domain') or 'subsurface',
        realsim=spec.get('realsim') or 'real',
        commands=commands,
        mqtt_name=spec.get('mqtt_name') or '',
    )


def build_agent_tables(
    config: dict | None,
    beacon_name: str | None = None,
    beacon_modem_id: int | str | None = None,
) -> tuple[dict[str, Agent], dict[str, Agent]]:
    """Return ``(by_name, by_modem)``.

    A launch override of the beacon modem replaces the yaml row for
    ``beacon_name``. Two names that share a modem keep the later row.
    """
    by_name: dict[str, Agent] = {}
    raw = {}
    if isinstance(config, dict):
        raw = config.get('agents') or {}
    if isinstance(raw, dict):
        for name, spec in raw.items():
            agent = _one(name, spec)
            if agent is not None:
                by_name[agent.name] = agent

    overlay = _modem(beacon_modem_id)
    if beacon_name and overlay:
        previous = by_name.get(beacon_name)
        by_name[beacon_name] = Agent(
            name=beacon_name,
            modem_id=overlay,
            domain=previous.domain if previous else 'subsurface',
            realsim=previous.realsim if previous else 'real',
            commands=previous.commands if previous else None,
            mqtt_name=previous.mqtt_name if previous else '',
        )

    by_modem: dict[str, Agent] = {}
    for agent in by_name.values():
        by_modem[agent.modem_id] = agent
    return by_name, by_modem


def resolve_acoustic_goal(
    command: CommandCode,
    goal: object,
    agents_by_name: dict[str, Agent],
) -> str:
    """The ``AcousticCommand`` target for a WARA-PS action goal: a modem id, or '' for ``ABORT_ALL``.

    ``target`` in the goal may be an agent name or a modem id. Raises
    ``ValueError`` saying why when the goal names no target, an unknown agent,
    or one that does not accept ``command``.
    """
    if command is CommandCode.ABORT_ALL:
        # A shout to every modem: the service ignores the target.
        return ''
    if not isinstance(goal, dict):
        raise ValueError('goal must be a JSON object')
    target = goal.get('target', goal.get('target_modem'))
    if target in (None, ''):
        raise ValueError('target agent is required')

    number = modem_int(target)
    if number is not None:
        modem_id = f'{number:03d}'
        for agent in agents_by_name.values():
            if agent.modem_id == modem_id and command not in agent.commands:
                raise ValueError(f'{agent.name} does not accept {command.name.lower()}')
        return modem_id

    name = str(target)
    agent = agents_by_name.get(name)
    if agent is None:
        raise ValueError(f'unknown agent {name}')
    if command not in agent.commands:
        raise ValueError(f'{name} does not accept {command.name.lower()}')
    return agent.modem_id
