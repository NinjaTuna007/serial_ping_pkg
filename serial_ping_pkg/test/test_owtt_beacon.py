"""Pure-logic tests for the owtt_beacon telemetry codec and inference geometry.

Two layers:

* ``beacon_telemetry``: DCCL ``BeaconTelemetry`` plus CRC-8. Tests need
  ``python3-dccl4``, or ``DCCL4_PREFIX`` pointing at its unpacked debs.
* ``inference_node`` helpers; import-guarded for ROS/MQTT. The estimation
  itself is tested in ``test_beacon_estimation.py``.
"""

import time

import pytest

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.owtt_beacon.beacon_telemetry import (
    decode_telemetry,
    encode_telemetry,
    telemetry_fields,
)
from serial_ping_pkg.common.dccl_codec import crc8_atm, pack, pack_pose, unpack
# After dccl_codec: it registers the dccl options this generated module imports.
from serial_ping_pkg.common import dccl_acoustic_pb2 as acoustic_pb2

from full_stack_harness import (
    DRIVER_AVAILABLE,
    Stack,
    exe,
    inject_until,
    teensy_replies,
)


# --------------------------------------------------------------------------- #
# Telemetry codec                                                             #
# --------------------------------------------------------------------------- #

def test_encode_decode_round_trip():
    """DCCL+CRC-8 round-trip recovers the numeric fields within proto grain."""
    payload = encode_telemetry(
        ['position', 'depth', 'svs', 'speed'],
        position=(58.823229, 17.635998), depth=12.3, svs=1481.6, speed=1.2)
    assert isinstance(payload, bytes)
    assert payload[-1] == crc8_atm(payload[:-1])
    out = decode_telemetry(payload)
    assert out['position'][0] == pytest.approx(58.823229, abs=5e-8)
    assert out['position'][1] == pytest.approx(17.635998, abs=5e-8)
    assert out['depth'] == pytest.approx(12.3, abs=5e-3)
    assert out['svs'] == pytest.approx(1481.6, abs=5e-2)
    assert out['speed'] == pytest.approx(1.2, abs=5e-3)
    assert set(out) == {'position', 'depth', 'svs', 'speed'}


def test_an_older_beacons_bt_still_decodes():
    """A frame from a beacon that still sent bt decodes, bt included."""
    msg = acoustic_pb2.BeaconTelemetry()
    msg.depth = 4.0
    msg.bt = 'Chilling'
    assert decode_telemetry(pack(msg)) == {'depth': pytest.approx(4.0), 'bt': 'Chilling'}


def test_dccl_smaller_than_legacy_ascii_pose():
    """Packed pose+svs is denser than the old tagged ASCII string."""
    blob = encode_telemetry(
        ['position', 'depth', 'svs', 'speed'],
        position=(58.823229, 17.635998), depth=12.3, svs=1481.6, speed=1.2)
    ascii_form = 'P58.8232290,17.6359980;D12.30;C1481.6;S1.20'
    assert len(blob) < len(ascii_form)


def test_crc8_mismatch_returns_none():
    """A flipped trailer byte is dropped, not decoded as a plausible lat."""
    blob = encode_telemetry(['speed'], speed=1.0)
    bad = blob[:-1] + bytes([blob[-1] ^ 0xFF])
    assert decode_telemetry(bad) is None


def test_full_packet_keeps_position_and_fits_the_modem():
    """Every field, including position, fits the application the modem carries with the Teensy envelope."""
    from serial_ping_pkg.common.acoustic_command import CommandCode, parse_command
    from serial_ping_pkg.owtt_beacon import beacon_telemetry

    payload = encode_telemetry(
        ['position', 'depth', 'svs', 'speed'],
        position=(58.823229, 17.635998), depth=12.3, svs=1481.6, speed=1.2)
    assert len(payload) <= beacon_telemetry._MAX_APPLICATION_BYTES
    again = encode_telemetry(
        ['position', 'depth', 'svs', 'speed'],
        position=(58.823300, 17.636100), depth=12.4, svs=1481.6, speed=1.2)
    assert 'position' in decode_telemetry(again)
    assert parse_command('enough') is CommandCode.ENOUGH
    assert parse_command('ABORT') is CommandCode.ABORT
    assert parse_command('start') is parse_command('START') is CommandCode.START_TELEMETRY
    assert parse_command('nope') is None


def test_encode_only_enabled_fields():
    """Fields not in the enabled set are omitted even if a value is given."""
    payload = encode_telemetry(['speed'], position=(1.0, 2.0), speed=0.5)
    out = decode_telemetry(payload)
    assert out == {'speed': pytest.approx(0.5)}


def test_telemetry_fields_add_position_only_while_seeding() -> None:
    """Position joins the first position_seed_count broadcasts, once, and never when already enabled."""
    assert telemetry_fields(['depth'], 0, 2) == ['depth', 'position']
    assert telemetry_fields(['depth'], 1, 2) == ['depth', 'position']
    assert telemetry_fields(['depth'], 2, 2) == ['depth']
    assert telemetry_fields(['depth'], 0, 0) == ['depth']
    assert telemetry_fields(['position', 'depth'], 0, 3) == ['position', 'depth']


@pytest.mark.parametrize('depth, on_wire', [(12.5, 12.5), (-0.3, 0.0), (5000.0, 3000.0), (float('nan'), None)])
def test_depth_is_clamped_into_its_dccl_field(depth: float, on_wire: float | None) -> None:
    """Pose and BeaconTelemetry clamp depth to 0..3000 m instead of failing the pack; NaN leaves it out."""
    pose = unpack(pack_pose(59.0, 18.0, depth=depth))
    telemetry = decode_telemetry(encode_telemetry(['depth', 'speed'], depth=depth, speed=0.5))
    if on_wire is None:
        assert not pose.HasField('depth') and 'depth' not in telemetry
    else:
        assert pose.depth == pytest.approx(on_wire) and telemetry['depth'] == pytest.approx(on_wire)


def test_envelope_unwrap_returns_application():
    """The timestamp envelope is peeled; the application bytes are unchanged."""
    from serial_ping_pkg.tuper_owtt import teensy_interface as ti
    app = 'START'
    payload = f'T04|0001|P|{app}'
    frame = f'#B101{len(payload):02d}{payload}'
    modem_id, data = ti.parse_broadcast_payload(frame)
    assert modem_id == '101'
    assert data == app.encode()


def test_a_packet_over_the_modem_limit_raises(monkeypatch: pytest.MonkeyPatch) -> None:
    """Over the application limit the encoder raises and says the size, instead of dropping fields."""
    from serial_ping_pkg.owtt_beacon import beacon_telemetry
    monkeypatch.setattr(beacon_telemetry, '_MAX_APPLICATION_BYTES', 4)
    with pytest.raises(ValueError, match='over the 4-byte'):
        encode_telemetry(['position', 'depth'], position=(1.0, 2.0), depth=3.0)


def test_dccl_mode_rejects_ascii():
    """Tagged ASCII is not a telemetry frame."""
    ascii_bag = 'P58.8232290,17.6359980;D12.30;C1481.6;S1.20;Bmove_to'
    assert decode_telemetry(ascii_bag) is None


def test_pose_message_round_trip():
    """Pose (id 125) packs independently of beacon telemetry."""
    msg = acoustic_pb2.Pose(lat=59.0, lon=18.0, depth=3.25)
    blob = pack(msg)
    got = unpack(blob)
    assert isinstance(got, acoustic_pb2.Pose)
    assert got.lat == pytest.approx(59.0, abs=5e-8)
    assert got.lon == pytest.approx(18.0, abs=5e-8)
    assert got.depth == pytest.approx(3.25, abs=5e-3)


def test_dccl_depth_to_3km():
    """DCCL depth max is 3000 m; 2.5 km round-trips at 1 cm grain."""
    payload = encode_telemetry(['depth'], depth=2500.0)
    out = decode_telemetry(payload)
    assert out['depth'] == pytest.approx(2500.0, abs=5e-3)
    payload = encode_telemetry(['depth'], depth=3000.0)
    out = decode_telemetry(payload)
    assert out['depth'] == pytest.approx(3000.0, abs=5e-3)


# --------------------------------------------------------------------------- #
# Inference geometry (import-guarded)                                         #
# --------------------------------------------------------------------------- #

# Importing inference_node pulls ROS/MQTT deps; if they are missing, skip just
# these tests (not the pure telemetry tests above).
try:
    from serial_ping_pkg.owtt_beacon import inference_node as inference
    _HAS_INFERENCE = True
except Exception:  # pragma: no cover - depends on optional runtime deps
    inference = None
    _HAS_INFERENCE = False

requires_inference = pytest.mark.skipif(
    not _HAS_INFERENCE, reason="inference_node import failed (optional ROS/MQTT deps)")


@requires_inference
def test_safe_token_sanitises_names():
    """Non-token characters become underscores; leading digit is prefixed."""
    assert inference.InferenceNode._safe_token('buoy-1') == 'buoy_1'
    assert inference.InferenceNode._safe_token('1buoy') == '_1buoy'


# --------------------------------------------------------------------------- #
# Full-stack pty integration (Teensy OWTT profile)                           #
#                                                                             #
# fake Teensy <--pty--> succorfish_driver <--ROS--> beacon/surface node.     #
# The fake Teensy ACKs $Y config with #A<id> + #Y,OK; tests then drive START/OK #
# command channel and the telemetry+#I range path.                           #
# --------------------------------------------------------------------------- #

_skip = pytest.mark.skipif(
    not DRIVER_AVAILABLE, reason="succorfish_driver not built/sourced")


@_skip
@pytest.mark.skipif(exe('owtt_beacon_node') is None, reason="node not built")
def test_owtt_beacon_configures_and_acks_start():
    """Beacon: transmitter config on startup, then a START broadcast -> $B OK ack."""
    st = Stack(responder=teensy_replies, profile='teensy').start_driver()
    st.start_node(
        exe('owtt_beacon_node'),
        ['-p', 'teensy.mode:=transmitter',
         '-p', 'teensy.own_modem_id:=101',
         '-p', 'teensy.listen_for_modem_id:=000',
         '-p', 'teensy.broadcast_interval_s:=1'])
    # own_modem_id 101, listen 000, interval 1 -> transmitter config.
    assert st.fake.wait_for_command('$Y101T0001s', timeout=8), \
        f"no transmitter config; got {st.fake.commands()!r}"
    st.start_node(
        exe('acoustic_cmd_node'),
        ['-p', 'robot_name:=beacon', '-p', 'own_modem_id:=101', '-p', 'handle_telemetry:=true'])
    from serial_ping_pkg.common.acoustic_command import CommandCode, CommandFrame, pack_command
    # ASCII START is not a command. The ack comes from acoustic_cmd_node.
    st.fake.inject('#B00705START')
    time.sleep(0.4)
    # Commander 007 starts beacon 101. The ack is a DCCL OK back to 007.
    start = pack_command(CommandFrame(CommandCode.START_TELEMETRY, dest=101, sender=7, seq=4))
    ok = pack_command(CommandFrame(CommandCode.OK, dest=7, sender=101, seq=4))
    needle = b'$B' + f'{len(ok):02d}'.encode('ascii') + ok
    deadline = time.time() + 8
    while time.time() < deadline and needle not in st.fake.raw_bytes():
        st.fake.inject(b'#B007' + f'{len(start):02d}'.encode('ascii') + start)
        time.sleep(0.3)
    saw_ack = needle in st.fake.raw_bytes()
    # A start addressed to someone else must not produce another OK.
    other = pack_command(CommandFrame(CommandCode.START_TELEMETRY, dest=5, sender=7, seq=5))
    st.fake.inject(b'#B007' + f'{len(other):02d}'.encode('ascii') + other)
    time.sleep(0.4)
    node_out, _ = st.stop()
    assert saw_ack, f"beacon did not ack START_TELEMETRY; wire={st.fake.raw_bytes()!r}\n{node_out}"
    stray = pack_command(CommandFrame(CommandCode.OK, dest=7, sender=101, seq=5))
    assert (b'$B' + f'{len(stray):02d}'.encode('ascii') + stray) not in st.fake.raw_bytes()


@_skip
@pytest.mark.skipif(exe('owtt_surface_unit_node') is None, reason="node not built")
def test_owtt_surface_unit_publishes_range():
    """Surface unit: receiver config, then DCCL telemetry + #I delta -> a ROS range."""
    from std_msgs.msg import Float32, String

    st = Stack(responder=teensy_replies, profile='teensy').start_driver()
    st.start_probe()
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_BEACON_RANGE_TOPIC.format(beacon='lolo'))
    telems = st.probe.collect(String, PackageTopics.OWTT_BEACON_TELEMETRY_TOPIC.format(beacon='lolo'))
    st.start_node(
        exe('owtt_surface_unit_node'),
        ['-p', 'mqtt.enabled:=false',
         '-p', "beacon.modem_id:='101'",
         '-p', 'owtt.auto_calibrate:=false',
         '-p', 'owtt.offset_us:=771600.0'])
    assert st.fake.wait_for_command('$Y067R', timeout=8), \
        f"no receiver config; got {st.fake.commands()!r}"
    # The beacon's svs differs from the node's 1500 m/s default, so the range proves it was used.
    blob = encode_telemetry(['svs'], svs=1480.0)     # default DCCL+CRC-8
    frame = b'#B101' + f'{len(blob):02d}'.encode('ascii') + blob
    # The beacon repeats its broadcast, and so does this until both outputs
    # arrive: under load a single pair can land before the probe has matched
    # the node's publishers (runs with every core busy took 10-13 s).
    # (871600-771600)*1e-6*1480 = 148 m.
    ok = inject_until(st.fake, lambda _attempt: [frame, '#I871600'], lambda: telems and ranges, timeout=12)
    node_out, _ = st.stop()
    assert telems, f"surface unit did not decode DCCL telemetry; out:\n{node_out}"
    assert ok, f"surface unit did not publish a range; out:\n{node_out}"
    assert ranges[0].data == pytest.approx(148.0, abs=0.1)
