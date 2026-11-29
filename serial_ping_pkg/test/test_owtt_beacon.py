"""Pure-logic tests for the owtt_beacon telemetry codec and inference geometry.

Two layers:

* ``beacon_telemetry``: DCCL ``BeaconTelemetry`` plus CRC-8. Tests need
  ``python3-dccl4`` (user prefix ``~/.local/opt/dccl4`` is fine).
* ``inference_node`` geometry helpers; import-guarded for ROS/MQTT.
"""

import math
import time

import pytest

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.owtt_beacon.beacon_telemetry import (
    CODEC_DCCL,
    decode_telemetry,
    encode_telemetry,
    normalize_codec,
    sanitize,
)
from serial_ping_pkg.common.dccl_codec import _ensure_dccl, crc8_atm, pack, unpack

_ensure_dccl()
from serial_ping_pkg.common import dccl_acoustic_pb2 as acoustic_pb2

from full_stack_harness import (
    DRIVER_AVAILABLE,
    Stack,
    exe,
    teensy_responder,
    wait_until,
)


# --------------------------------------------------------------------------- #
# Telemetry codec                                                             #
# --------------------------------------------------------------------------- #

def test_sanitize_strips_delimiters():
    """Field/line delimiters are replaced with spaces and the result trimmed."""
    assert sanitize("a;b\nx") == "a b x"


def test_encode_decode_round_trip():
    """DCCL+CRC-8 round-trip recovers the numeric fields within proto grain."""
    payload = encode_telemetry(
        ['position', 'depth', 'svs', 'speed', 'bt'],
        position=(58.823229, 17.635998), depth=12.3, svs=1481.6, speed=1.2, bt='move_to')
    assert isinstance(payload, bytes)
    assert payload[-1] == crc8_atm(payload[:-1])
    out = decode_telemetry(payload)
    assert out['position'][0] == pytest.approx(58.823229, abs=5e-8)
    assert out['position'][1] == pytest.approx(17.635998, abs=5e-8)
    assert out['depth'] == pytest.approx(12.3, abs=5e-3)
    assert out['svs'] == pytest.approx(1481.6, abs=5e-2)
    assert out['speed'] == pytest.approx(1.2, abs=5e-3)
    assert out['bt'] == 'move_to'


def test_normalize_codec_default_and_aliases():
    """Empty/None is DCCL; anything else is rejected."""
    assert normalize_codec(None) == CODEC_DCCL
    assert normalize_codec('DCCL') == CODEC_DCCL
    with pytest.raises(ValueError):
        normalize_codec('ascii')
    with pytest.raises(ValueError):
        normalize_codec('both')


def test_dccl_smaller_than_legacy_ascii_pose():
    """Packed pose+svs+bt is denser than the old tagged ASCII string."""
    blob = encode_telemetry(
        ['position', 'depth', 'svs', 'speed', 'bt'],
        position=(58.823229, 17.635998), depth=12.3, svs=1481.6, speed=1.2, bt='move_to')
    ascii_form = 'P58.8232290,17.6359980;D12.30;C1481.6;S1.20;Bmove_to'
    assert len(blob) < len(ascii_form)


def test_crc8_mismatch_returns_none():
    """A flipped trailer byte is dropped, not decoded as a plausible lat."""
    blob = encode_telemetry(['bt'], bt='hi')
    bad = blob[:-1] + bytes([blob[-1] ^ 0xFF])
    assert decode_telemetry(bad) is None


def test_full_packet_keeps_position_and_fits_the_modem():
    """Every field, including position, fits the 64-byte modem packet."""
    from serial_ping_pkg.common.acoustic_command import CommandCode, parse_command

    payload = encode_telemetry(
        ['position', 'depth', 'svs', 'speed', 'bt'],
        position=(58.823229, 17.635998), depth=12.3, svs=1481.6,
        speed=1.2, bt='Chilling')
    assert len(payload) <= 64
    again = encode_telemetry(
        ['position', 'depth', 'svs', 'speed', 'bt'],
        position=(58.823300, 17.636100), depth=12.4, svs=1481.6,
        speed=1.2, bt='Chilling')
    assert 'position' in decode_telemetry(again)
    assert parse_command('enough') is CommandCode.ENOUGH
    assert parse_command('ABORT') is CommandCode.ABORT
    assert parse_command('start') is parse_command('START') is CommandCode.START_TELEMETRY
    assert parse_command('nope') is None


def test_commander_puts_abort_and_enough_on_the_air():
    """The commander modem sends the same DCCL verbs the beacon already acks."""
    import json

    from serial_ping_pkg.common.acoustic_command import CommandCode, unpack_command
    from serial_ping_pkg.owtt_beacon.surface_unit_node import SurfaceUnitNode

    node = SurfaceUnitNode.__new__(SurfaceUnitNode)
    node.beacon_modem_id = '007'
    node.own_modem_id = '003'
    node._cmd_seq = 0
    node.is_commander = True
    node._acked_request_ids = set()
    node.pending_cmd = None
    sent = []
    node.send_command = sent.append

    class _Log:
        def info(self, *args, **kwargs):
            return None

        def error(self, *args, **kwargs):
            return None

    node.get_logger = lambda: _Log()
    node._on_mqtt('cmd', json.dumps({'command': 'NOPE', 'request_id': 'z'}))
    node._on_mqtt('cmd', json.dumps({'command': 'ENOUGH', 'request_id': 'e1'}))
    node._on_mqtt('cmd', json.dumps({'command': 'ABORT', 'request_id': 'a1'}))
    assert len(sent) == 2

    def _app(raw):
        size = int(raw[2:4])
        return unpack_command(raw[4:4 + size])

    enough, abort = _app(sent[0]), _app(sent[1])
    assert enough.code == CommandCode.ENOUGH and enough.dest == 7 and enough.sender == 3
    assert abort.code == CommandCode.ABORT and abort.dest == 7 and abort.confirm == 0


def test_encode_only_enabled_fields():
    """Fields not in the enabled set are omitted even if a value is given."""
    payload = encode_telemetry(['bt'], position=(1.0, 2.0), bt='hi')
    out = decode_telemetry(payload)
    assert out == {'bt': 'hi'}


def test_envelope_unwrap_returns_application():
    """The timestamp envelope is peeled; the application bytes are unchanged."""
    from serial_ping_pkg.tuper_owtt import teensy_interface as ti
    app = 'START'
    payload = f'T04|0001|P|{app}'
    frame = f'#B101{len(payload):02d}{payload}'
    modem_id, data = ti.parse_broadcast_payload(frame)
    assert modem_id == '101'
    assert data == app


def test_payload_budget_drops_bt_keeps_position():
    """When over budget the free-text bt is sacrificed; position is preserved."""
    payload = encode_telemetry(
        ['position', 'bt'], position=(1.0, 2.0), bt='X' * 16, max_payload_len=20)
    out = decode_telemetry(payload)
    assert out is not None
    assert 'position' in out
    assert 'bt' not in out


def test_dccl_mode_rejects_ascii():
    """Tagged ASCII is not a telemetry frame."""
    ascii_bag = 'P58.8232290,17.6359980;D12.30;C1481.6;S1.20;Bmove_to'
    assert decode_telemetry(ascii_bag) is None
    assert decode_telemetry(ascii_bag, codec=CODEC_DCCL) is None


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
def test_circle_intersections_two_points():
    """Two overlapping circles intersect in two mirrored points."""
    pts = inference.circle_intersections((0.0, 0.0), 5.0, (8.0, 0.0), 5.0)
    xs = sorted((round(x, 6), round(y, 6)) for x, y in pts)
    assert xs == [(4.0, -3.0), (4.0, 3.0)]


@requires_inference
def test_circle_intersections_non_intersecting_fallback():
    """Disjoint circles fall back to the radical foot, duplicated."""
    pts = inference.circle_intersections((0.0, 0.0), 1.0, (10.0, 0.0), 1.0)
    assert pts == [(5.0, 0.0), (5.0, 0.0)]


@requires_inference
def test_circle_intersections_concentric_empty():
    """Concentric circles return no intersection points."""
    assert inference.circle_intersections((0.0, 0.0), 5.0, (0.0, 0.0), 3.0) == []


@requires_inference
def test_multilaterate_recovers_known_point():
    """Noise-free ranges to 3 anchors recover the true point."""
    anchors = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)]
    true = (3.0, 4.0)
    ranges = [math.hypot(a[0] - true[0], a[1] - true[1]) for a in anchors]
    x, y = inference.multilaterate(anchors, ranges, init=(0.0, 0.0))
    assert x == pytest.approx(3.0, abs=1e-3)
    assert y == pytest.approx(4.0, abs=1e-3)


@requires_inference
def test_safe_token_sanitises_names():
    """Non-token characters become underscores; leading digit is prefixed."""
    assert inference.InferenceNode._safe_token('buoy-1') == 'buoy_1'
    assert inference.InferenceNode._safe_token('1buoy') == '_1buoy'


@requires_inference
def test_measurement_time_trusts_the_stamp_only_within_the_skew():
    """The unit's stamp is the measurement time unless it is too far from arrival or turned off."""
    from types import SimpleNamespace

    from serial_ping_pkg.common.offset_calibration import OffsetSource
    from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport, SoundVelocitySource

    class _Log:
        def warn(self, *args, **kwargs):
            return None

    node = SimpleNamespace(use_report_stamp=True, max_clock_skew_s=5.0, get_logger=lambda: _Log())
    report = RangeReport(
        surface_unit='stick_2', beacon='lolo', beacon_modem_id='007', stamp=100.0,
        unit_lat=58.8, unit_lon=17.6, range_m=40.0, delta_us=1.0, offset_us=1.0,
        offset_src=OffsetSource.CONFIG, sound_velocity=1500.0, sound_velocity_src=SoundVelocitySource.LOCAL,
        telemetry={})
    measured = inference.InferenceNode._measurement_time
    assert measured(node, report, 102.0) == 100.0
    assert measured(node, report, 110.0) == 110.0
    node.use_report_stamp = False
    assert measured(node, report, 102.0) == 102.0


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
    st = Stack(responder=teensy_responder, profile='teensy').start_driver()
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

    st = Stack(responder=teensy_responder, profile='teensy').start_driver()
    st.start_probe()
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_BEACON_RANGE_TOPIC.format(beacon='lolo'))
    telems = st.probe.collect(String, PackageTopics.OWTT_BEACON_TELEMETRY_TOPIC.format(beacon='lolo'))
    st.start_node(
        exe('owtt_surface_unit_node'),
        ['-p', 'mqtt.enabled:=false',
         '-p', 'owtt.auto_calibrate:=false',
         '-p', 'owtt.offset_us:=771600.0'])
    assert st.fake.wait_for_command('$Y067R', timeout=8), \
        f"no receiver config; got {st.fake.commands()!r}"
    time.sleep(0.5)
    blob = encode_telemetry(['svs'], svs=1500.0)     # default DCCL+CRC-8
    st.fake.inject(b'#B101' + f'{len(blob):02d}'.encode('ascii') + blob)
    got_tel = wait_until(lambda: len(telems) > 0, timeout=8)
    st.fake.inject('#I871600')                       # (871600-771600)*1e-6*1500 = 150 m
    ok = wait_until(lambda: len(ranges) > 0, timeout=8)
    node_out, _ = st.stop()
    assert got_tel, f"surface unit did not decode DCCL telemetry; out:\n{node_out}"
    assert ok, f"surface unit did not publish a range; out:\n{node_out}"
    assert ranges[0].data == pytest.approx(150.0, rel=1e-2)
