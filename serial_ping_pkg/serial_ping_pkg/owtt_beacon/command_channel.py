"""The MQTT command channel between the inference node and the surface units.

The inference node (or a Foxglove panel) publishes a ``BeaconCommandRequest``
on ``<prefix>/<beacon>/cmd``. The commander stick transmits it to the beacon
acoustically, and whichever unit hears the beacon's OK publishes a
``BeaconCommandAck`` on ``<prefix>/<beacon>/cmd_ack``. The request is
re-published until acked, so ``request_id`` ties the two together.

``command`` is the MQTT word (``START``, ``STOP``, ``ABORT``, ...), not a
``CommandCode``: the ack echoes it back exactly, and ``parse_command`` turns
it into a code where one is needed.
"""

import json
from dataclasses import asdict, dataclass, fields

# The only status a unit sends: it relays an ack only after hearing the OK.
ACK_STATUS_OK = 'OK'


@dataclass
class BeaconCommandRequest:
    """Ask the commander stick to transmit ``command`` to the beacon."""

    command: str
    request_id: str
    # The inference node sends both; a hand-made request from a Foxglove
    # panel may carry only command and request_id, so they may be None.
    beacon: str | None = None
    ts: float | None = None   # s, the sender's node clock

    def to_json(self) -> str:
        """The MQTT payload."""
        return json.dumps(asdict(self))

    @classmethod
    def from_dict(cls, data: dict) -> 'BeaconCommandRequest':
        """Build from a parsed payload. Raises ``ValueError`` without command or request_id."""
        if not isinstance(data, dict):
            raise ValueError(f'command request is not a JSON object: {data!r}')
        if data.get('command') in (None, '') or data.get('request_id') is None:
            raise ValueError(f'command request needs command and request_id: {data!r}')
        return cls(
            command=str(data['command']).upper(),
            request_id=str(data['request_id']),
            beacon=data.get('beacon'),
            ts=data.get('ts'),
        )


@dataclass
class BeaconCommandAck:
    """A surface unit heard the beacon's OK for ``request_id``."""

    command: str
    status: str
    unit: str
    beacon: str
    beacon_modem_id: str          # the modem that sent the OK
    request_id: str
    stamp: float                  # s, the acking unit's clock

    def to_json(self) -> str:
        """The MQTT payload."""
        return json.dumps(asdict(self))

    @classmethod
    def from_dict(cls, data: dict) -> 'BeaconCommandAck':
        """Build from a parsed payload. Raises ``ValueError`` when a key is missing."""
        if not isinstance(data, dict):
            raise ValueError(f'command ack is not a JSON object: {data!r}')
        names = [field.name for field in fields(cls)]
        missing = [name for name in names if name not in data]
        if missing:
            raise ValueError(f'command ack misses {missing}')
        values = {name: data[name] for name in names}
        values['command'] = str(values['command']).upper()
        return cls(**values)
