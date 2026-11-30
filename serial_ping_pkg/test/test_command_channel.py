"""Pure tests for owtt_beacon/command_channel.py: the MQTT command request and ack."""

import json

import pytest

from serial_ping_pkg.owtt_beacon.command_channel import (
    ACK_STATUS_OK,
    BeaconCommandAck,
    BeaconCommandRequest,
    cmd_ack_topic,
    cmd_topic,
    range_subscription,
    range_topic,
)


def _ack(**overrides) -> BeaconCommandAck:
    """An ack as a surface unit sends it."""
    values = dict(command='START', status=ACK_STATUS_OK, unit='stick_2', beacon='lolo',
                  beacon_modem_id='007', request_id='ab12cd34', stamp=12.5)
    values.update(overrides)
    return BeaconCommandAck(**values)


def test_wire_keys_are_unchanged():
    """Keys, in order, as the inference node and the surface unit sent them before the dataclasses."""
    request = BeaconCommandRequest('START', 'ab12cd34', beacon='lolo', ts=10.0)
    assert list(json.loads(request.to_json())) == ['command', 'request_id', 'beacon', 'ts']
    assert list(json.loads(_ack().to_json())) == [
        'command', 'status', 'unit', 'beacon', 'beacon_modem_id', 'request_id', 'stamp',
    ]
    assert json.loads(_ack().to_json())['status'] == 'OK'


def test_round_trip():
    """from_dict undoes to_json for both."""
    request = BeaconCommandRequest('STOP', 'r1', beacon='lolo', ts=3.0)
    assert BeaconCommandRequest.from_dict(json.loads(request.to_json())) == request
    ack = _ack()
    assert BeaconCommandAck.from_dict(json.loads(ack.to_json())) == ack


def test_request_needs_only_command_and_id():
    """A hand-made request (Foxglove) may leave out beacon and ts; the word is uppercased."""
    request = BeaconCommandRequest.from_dict({'command': 'start', 'request_id': 7})
    assert request == BeaconCommandRequest('START', '7')
    for bad in ({'command': 'START'}, {'request_id': 'x'}, {'command': '', 'request_id': 'x'}, ['START']):
        with pytest.raises(ValueError):
            BeaconCommandRequest.from_dict(bad)


def test_ack_missing_a_key_raises():
    """Every ack key is required, so a half ack never closes a request."""
    data = json.loads(_ack().to_json())
    del data['unit']
    with pytest.raises(ValueError, match='unit'):
        BeaconCommandAck.from_dict(data)


def test_beacon_topics_share_one_family():
    assert range_topic('tuper/owtt_beacon', 'lolo', 'stick_2') == 'tuper/owtt_beacon/lolo/range/stick_2'
    assert range_subscription('tuper/owtt_beacon', '+') == 'tuper/owtt_beacon/+/range/+'
    assert cmd_topic('tuper/owtt_beacon', 'lolo') == 'tuper/owtt_beacon/lolo/cmd'
    assert cmd_ack_topic('tuper/owtt_beacon', 'lolo') == 'tuper/owtt_beacon/lolo/cmd_ack'
