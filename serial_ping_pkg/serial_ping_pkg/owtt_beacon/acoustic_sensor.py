"""One stick sensor for every underwater agent that stick can hear.

The document is a ``std_msgs/String`` of JSON on
``Topics.WARA_PS_SENSOR_ACOUSTIC_TOPIC`` (``waraps/sensor/acoustic``).
The bridge forwards that one topic. Each contact names the agent, so a new
vehicle is another entry, not another yaml line.
"""

import hashlib
import json
import re
from collections.abc import Callable, Iterable
from dataclasses import dataclass, fields
from enum import Enum

from serial_ping_pkg.common.offset_calibration import OffsetSource
from serial_ping_pkg.owtt_beacon.agent_map import Agent

DOCUMENT_TYPE = 'AcousticContacts'

# MQTT subscriptions: every stick's acoustic document, and every agent's heartbeat.
STICK_ACOUSTIC_SUBSCRIPTION = '+/unit/surface/+/+/sensor/acoustic'
HEARTBEAT_SUBSCRIPTION = '+/unit/+/+/+/heartbeat'

# Hex digits kept of a payload's SHA-1: 48 bits, so two different broadcasts
# inside one cluster window never share an id, while a log line stays short.
_CLUSTER_ID_HEX_DIGITS = 12


class SoundVelocitySource(Enum):
    """Where a range's sound velocity came from. The value is ``sound_velocity_src`` on MQTT."""

    BEACON = 'beacon'   # the beacon's in-situ value, sent in its telemetry
    LOCAL = 'local'     # the surface unit's own sound velocity topic or default


_STICK_TOPIC = re.compile(
    r'([^/]+)/unit/(air|surface|subsurface|command)/(real|simulation|command)/([^/]+)(/.*)$'
)


def cluster_id(modem_id: str, telemetry: dict | None) -> str:
    """Stable id for one decoded payload. The same broadcast hashes the same on every stick."""
    body = json.dumps(telemetry or {}, sort_keys=True, separators=(',', ':'), default=str)
    digest = hashlib.sha1(f'{modem_id}|{body}'.encode('utf-8')).hexdigest()
    return digest[:_CLUSTER_ID_HEX_DIGITS]


@dataclass
class RangeReport:
    """One surface unit's OWTT range to one beacon.

    ``to_json`` is the MQTT ``<prefix>/<beacon>/range/<unit>`` payload; the
    field names are its keys, in this order. ``make_contact`` is the same
    report as an entry of the ``waraps/sensor/acoustic`` document.
    """

    surface_unit: str
    beacon: str
    beacon_modem_id: str
    stamp: float                      # s, the surface unit's node clock
    unit_lat: float | None            # None until the unit has its own GPS
    unit_lon: float | None
    range_m: float
    delta_us: float
    offset_us: float
    offset_src: OffsetSource | None   # None from a contact, which does not carry it
    sound_velocity: float             # m/s
    sound_velocity_src: SoundVelocitySource | None    # None from a contact
    telemetry: dict                   # decoded beacon telemetry, keys as the beacon sent them

    def to_json(self) -> str:
        """The MQTT range payload."""
        payload = {field.name: getattr(self, field.name) for field in fields(self)}
        # The two sources go on the wire as their string values.
        for name in ('offset_src', 'sound_velocity_src'):
            source = payload[name]
            payload[name] = None if source is None else source.value
        return json.dumps(payload)

    @classmethod
    def from_json(cls, text: str) -> 'RangeReport':
        """Parse an MQTT range payload. Raises ``ValueError`` when it is not JSON or not a report."""
        try:
            data = json.loads(text)
        except (TypeError, ValueError) as e:
            raise ValueError(f'range report is not JSON: {e}') from e
        return cls.from_dict(data)

    @classmethod
    def from_dict(cls, data: dict) -> 'RangeReport':
        """Build from a parsed MQTT range payload. Raises ``ValueError`` on a missing key or bad source."""
        if not isinstance(data, dict):
            raise ValueError(f'range report is not a JSON object: {data!r}')
        missing = [field.name for field in fields(cls) if field.name not in data]
        if missing:
            raise ValueError(f'range report misses {missing}')
        values = {field.name: data[field.name] for field in fields(cls)}
        offset_src = values['offset_src']
        values['offset_src'] = None if offset_src is None else OffsetSource(offset_src)
        velocity_src = values['sound_velocity_src']
        values['sound_velocity_src'] = None if velocity_src is None else SoundVelocitySource(velocity_src)
        values['telemetry'] = values['telemetry'] or {}
        return cls(**values)


def make_contact(report: RangeReport) -> dict:
    """``report`` as one entry of the ``AcousticContacts`` document."""
    return {
        'agent': report.beacon,
        'modem_id': report.beacon_modem_id,
        'surface_unit': report.surface_unit,
        'stamp': report.stamp,
        'unit_lat': report.unit_lat,
        'unit_lon': report.unit_lon,
        'range_m': report.range_m,
        'delta_us': report.delta_us,
        'offset_us': report.offset_us,
        'sound_velocity': report.sound_velocity,
        'cluster': cluster_id(report.beacon_modem_id, report.telemetry),
        'telemetry': report.telemetry,
    }


def acoustic_document(contacts: Iterable[dict]) -> dict:
    """The ``AcousticContacts`` document holding ``contacts`` (entries from ``make_contact``)."""
    return {'type': DOCUMENT_TYPE, 'contacts': list(contacts)}


def report_from_contact(contact: dict) -> RangeReport:
    """The RangeReport inside one contact; the inverse of ``make_contact``.

    Raises ``ValueError`` when the contact misses a key. A contact does not
    carry where the offset or the sound velocity came from.
    """
    try:
        return RangeReport(
            surface_unit=contact['surface_unit'],
            beacon=contact['agent'],
            beacon_modem_id=contact['modem_id'],
            stamp=contact['stamp'],
            unit_lat=contact['unit_lat'],
            unit_lon=contact['unit_lon'],
            range_m=contact['range_m'],
            delta_us=contact['delta_us'],
            offset_us=contact['offset_us'],
            offset_src=None,
            sound_velocity=contact['sound_velocity'],
            sound_velocity_src=None,
            telemetry=contact['telemetry'] or {},
        )
    except KeyError as e:
        raise ValueError(f'acoustic contact misses {e}') from e


def expand_mqtt_reports(
    payload: str,
    beacon_name: str,
    warn: Callable[[str], None],
) -> list[RangeReport] | None:
    """Range reports for ``beacon_name`` inside one MQTT payload.

    A stick ``AcousticContacts`` document can carry several agents. One
    malformed contact in it is skipped and reported through ``warn``; the
    other contacts still count. A ``<prefix>/<beacon>/range/<unit>`` payload
    is one report. ``None`` means the payload was not JSON, or was a single
    report that is malformed.
    """
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return []
    if data.get('type') == DOCUMENT_TYPE:
        reports = []
        for contact in data.get('contacts') or []:
            if not isinstance(contact, dict):
                continue
            if beacon_name and contact.get('agent') not in (None, '', beacon_name):
                continue
            try:
                reports.append(report_from_contact(contact))
            except ValueError as e:
                warn(f'Skipping a malformed acoustic contact: {e}')
        return reports
    beacon = data.get('beacon')
    if beacon_name and beacon not in (None, '', beacon_name):
        return []
    try:
        return [RangeReport.from_dict(data)]
    except ValueError:
        return None


def vehicle_namespace(stick_topic: str | None, surface_unit: str, agent: Agent | None) -> str | None:
    """WARA-PS namespace of the underwater agent, copied from the stick topic's user prefix.

    ``tuper/unit/surface/real/totallynotsmarc_stick_2/sensor/acoustic`` and
    agent ``lolo`` become ``tuper/unit/subsurface/real/totallynotsmarc_lolo``.
    ``agent.mqtt_name`` replaces that last segment when the vehicle was
    launched under a different account.
    """
    match = _STICK_TOPIC.match(stick_topic or '')
    if match is None or agent is None:
        return None
    context, _domain, realsim, mqtt_agent, _rest = match.groups()
    if agent.mqtt_name:
        segment = agent.mqtt_name
    else:
        prefix = ''
        if surface_unit and mqtt_agent.endswith('_' + surface_unit):
            prefix = mqtt_agent[:-(len(surface_unit))]
        elif surface_unit and mqtt_agent == surface_unit:
            prefix = ''
        else:
            prefix = ''
        segment = f'{prefix}{agent.name}'
    domain = agent.domain or 'subsurface'
    mode = agent.realsim or realsim
    return f'{context}/unit/{domain}/{mode}/{segment}'
