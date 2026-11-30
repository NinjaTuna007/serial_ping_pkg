"""Agent map, stick acoustic sensor, and the one-writer vehicle relay."""

import json

import pytest

from serial_ping_pkg.common.acoustic_command import REQUEST_CODES, CommandCode
from serial_ping_pkg.common.offset_calibration import OffsetSource
from serial_ping_pkg.owtt_beacon.acoustic_sensor import (
    RangeReport,
    SoundVelocitySource,
    acoustic_document,
    cluster_id,
    expand_mqtt_reports,
    make_contact,
    report_from_contact,
    vehicle_namespace,
)
from serial_ping_pkg.owtt_beacon.agent_map import (
    Agent,
    build_agent_tables,
    resolve_acoustic_goal,
)
from serial_ping_pkg.owtt_beacon.contact_relay import ContactRelay, sensor_payloads


def test_beacon_launch_arg_overwrites_the_yaml_modem():
    by_name, by_modem = build_agent_tables(
        {'agents': {'lolo': {'modem_id': '101', 'domain': 'subsurface'}}},
        beacon_name='lolo',
        beacon_modem_id='7',
    )
    assert by_name['lolo'].modem_id == '007'
    assert by_name['lolo'].domain == 'subsurface'
    assert '007' in by_modem
    assert '101' not in by_modem


def test_goal_resolves_an_agent_name_and_rejects_an_unknown_one():
    agents = {
        'lolo': Agent('lolo', '007', commands=[CommandCode.START_TELEMETRY, CommandCode.ABORT]),
    }
    assert resolve_acoustic_goal(CommandCode.START_TELEMETRY, {'target': 'lolo'}, agents) == '007'
    with pytest.raises(ValueError, match='lolo does not accept stop_telemetry'):
        resolve_acoustic_goal(CommandCode.STOP_TELEMETRY, {'target': 'lolo'}, agents)
    assert resolve_acoustic_goal(CommandCode.ABORT_ALL, {}, agents) == ''
    with pytest.raises(ValueError, match='unknown agent sam'):
        resolve_acoustic_goal(CommandCode.ABORT, {'target': 'sam'}, agents)


def test_goal_takes_a_modem_id_and_refuses_a_missing_target() -> None:
    """A modem id resolves as itself unless its agent refuses the command; no target is an error."""
    agents = {'lolo': Agent('lolo', '007', commands=[CommandCode.ABORT])}
    assert resolve_acoustic_goal(CommandCode.ABORT, {'target': 7}, agents) == '007'
    assert resolve_acoustic_goal(CommandCode.ENOUGH, {'target_modem': '012'}, agents) == '012'
    with pytest.raises(ValueError, match='lolo does not accept enough'):
        resolve_acoustic_goal(CommandCode.ENOUGH, {'target': '007'}, agents)
    with pytest.raises(ValueError, match='target agent is required'):
        resolve_acoustic_goal(CommandCode.ABORT, {'target': ''}, agents)
    with pytest.raises(ValueError, match='goal must be a JSON object'):
        resolve_acoustic_goal(CommandCode.ABORT, 'lolo', agents)


def test_yaml_agent_commands_parse_to_codes_and_reject_unknown_words():
    by_name, _by_modem = build_agent_tables(
        {'agents': {'sam': {'modem_id': '005', 'commands': 'abort, enough'}}})
    assert by_name['sam'].commands == {CommandCode.ABORT, CommandCode.ENOUGH}
    assert Agent('lolo', '007').commands == set(REQUEST_CODES)
    with pytest.raises(ValueError, match='not a command'):
        build_agent_tables({'agents': {'sam': {'modem_id': '005', 'commands': ['abort', 'dance']}}})


def _no_warning(problem: str) -> None:
    raise AssertionError(f'unexpected warning: {problem}')


def _report(beacon='lolo', modem_id='007', range_m=40.0, telemetry=None):
    """A surface unit's report as surface_unit_node builds it."""
    return RangeReport(
        surface_unit='stick_2',
        beacon=beacon,
        beacon_modem_id=modem_id,
        stamp=10.0,
        unit_lat=58.82,
        unit_lon=17.63,
        range_m=range_m,
        delta_us=800000.0,
        offset_us=771600.0,
        offset_src=OffsetSource.AUTO_LOCKED,
        sound_velocity=1480.0,
        sound_velocity_src=SoundVelocitySource.BEACON,
        telemetry={'depth': 2.0} if telemetry is None else telemetry,
    )


def test_wire_keys_are_unchanged():
    """MQTT range payload and waraps/sensor/acoustic contact keep their keys, in order."""
    assert list(json.loads(_report().to_json())) == [
        'surface_unit', 'beacon', 'beacon_modem_id', 'stamp', 'unit_lat', 'unit_lon',
        'range_m', 'delta_us', 'offset_us', 'offset_src', 'sound_velocity',
        'sound_velocity_src', 'telemetry',
    ]
    document = json.loads(json.dumps(acoustic_document([make_contact(_report())])))
    assert list(document) == ['type', 'contacts']
    assert document['type'] == 'AcousticContacts'
    assert list(document['contacts'][0]) == [
        'agent', 'modem_id', 'surface_unit', 'stamp', 'unit_lat', 'unit_lon',
        'range_m', 'delta_us', 'offset_us', 'sound_velocity', 'cluster', 'telemetry',
    ]
    wire = json.loads(_report().to_json())
    assert wire['offset_src'] == 'auto-locked'
    assert wire['sound_velocity_src'] == 'beacon'
    assert [source.value for source in SoundVelocitySource] == ['beacon', 'local']


def test_report_round_trips_through_json_and_contact():
    """from_json undoes to_json; a contact keeps everything but the two _src fields."""
    report = _report()
    assert RangeReport.from_json(report.to_json()) == report
    assert RangeReport.from_dict(json.loads(report.to_json())) == report
    from_contact = report_from_contact(make_contact(report))
    assert from_contact.offset_src is None and from_contact.sound_velocity_src is None
    from_contact.offset_src = report.offset_src
    from_contact.sound_velocity_src = report.sound_velocity_src
    assert from_contact == report


def test_malformed_range_payload_is_a_bad_payload():
    """A single range payload missing a key, or not JSON, is None: there is no half report."""
    warnings = []
    assert expand_mqtt_reports(
        json.dumps({'beacon': 'lolo', 'surface_unit': 'stick_2', 'range_m': 3}), 'lolo', warnings.append) is None
    assert expand_mqtt_reports('not json', 'lolo', warnings.append) is None
    assert warnings == []


def test_malformed_contact_is_skipped_with_a_warning():
    """One bad contact in a document is skipped and reported; the good ones still count."""
    good = make_contact(_report(range_m=40.0))
    bad = make_contact(_report(range_m=41.0))
    del bad['range_m']
    warnings = []
    reports = expand_mqtt_reports(json.dumps(acoustic_document([bad, good])), 'lolo', warnings.append)
    assert [report.range_m for report in reports] == [40.0]
    assert len(warnings) == 1 and 'range_m' in warnings[0]


def test_same_payload_clusters_together_and_a_second_agent_is_filtered():
    telem = {'position': {'lat': 58.8, 'lon': 17.6}, 'depth': 2.0, 'speed': 0.4}
    assert cluster_id('007', telem) == cluster_id('007', dict(telem))
    contact = make_contact(_report(telemetry=telem))
    other = make_contact(_report(beacon='sam', modem_id='005', range_m=12.0))
    payload = json.dumps(acoustic_document([contact, other]))
    reports = expand_mqtt_reports(payload, 'lolo', _no_warning)
    assert len(reports) == 1
    assert reports[0].beacon == 'lolo'
    assert reports[0].range_m == 40.0
    single = expand_mqtt_reports(_report(range_m=3.0).to_json(), 'lolo', _no_warning)
    assert single[0].range_m == 3.0
    assert expand_mqtt_reports(_report(beacon='sam').to_json(), 'lolo', _no_warning) == []


def test_sensor_position_altitude_is_minus_depth_or_zero_without_depth():
    """A heard depth of 2.5 m puts the GeoPoint 2.5 m below the surface; no depth leaves altitude 0."""
    with_depth = dict(sensor_payloads({'position': [58.8, 17.6], 'depth': 2.5}))
    assert json.loads(with_depth['sensor/position'])['altitude'] == -2.5
    without = dict(sensor_payloads({'position': {'lat': 58.8, 'lon': 17.6}}))
    assert json.loads(without['sensor/position'])['altitude'] == 0


def test_relay_writes_once_per_broadcast_and_stops_when_the_vehicle_is_alive():
    agent = Agent('lolo', '007')
    relay = ContactRelay({'lolo': agent}, stale_s=10.0, cluster_window_s=1.5)
    topic = 'tuper/unit/surface/real/totallynotsmarc_stick_2/sensor/acoustic'
    telem = {'position': {'lat': 58.8, 'lon': 17.6}, 'depth': 2.5, 'speed': 0.4}
    contact = make_contact(_report(telemetry=telem))
    document = {'type': 'AcousticContacts', 'contacts': [contact]}

    first, warnings = relay.observe(topic, document, now=100.0)
    assert warnings == []
    assert [item[0] for item in first] == [
        'tuper/unit/subsurface/real/totallynotsmarc_lolo/sensor/position',
        'tuper/unit/subsurface/real/totallynotsmarc_lolo/sensor/depth',
        'tuper/unit/subsurface/real/totallynotsmarc_lolo/sensor/speed',
    ]
    position = json.loads(first[0][1])
    assert (position['latitude'], position['longitude'], position['altitude']) == (58.8, 17.6, -2.5)
    again, _warnings = relay.observe(topic, document, now=100.4)
    assert again == []

    other = dict(contact)
    other['cluster'] = 'different'
    _skipped, warnings = relay.observe(
        topic, {'contacts': [other]}, now=101.0)
    assert warnings and 'disagreed' in warnings[0]

    later, _warnings = relay.observe(topic, document, now=104.0)
    assert later

    namespace = vehicle_namespace(topic, 'stick_2', agent)
    assert relay.note_heartbeat(
        namespace + '/heartbeat', json.dumps({'stamp': 200.0}), now=201.0)
    # Not a heartbeat: handed back, and the vehicle is still alive.
    assert not relay.note_heartbeat(topic, json.dumps(document), now=202.0)
    quiet, _warnings = relay.observe(topic, document, now=205.0)
    assert quiet == []
