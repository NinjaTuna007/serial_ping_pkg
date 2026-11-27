"""Tests for the tuper_owtt Teensy serial protocol.

Two layers:

* Pure-logic checks of the command builders / parsers in ``teensy_interface``
  (fast, no ROS, no hardware).
* pty-based *full-stack* integration tests: the nodes no longer open a serial
  port, so these launch the ``succorfish_driver`` node bound to a pseudo-serial
  port AND the owtt node, and verify the wire-mode-on-exit guarantee and the
  leader's ``#Y,OK`` config gating travel correctly over the driver's ROS interface
  (TX/RX/SendCommand). They are skipped automatically if the packages are not
  built/sourced.
"""

import signal
import time

import pytest

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.tuper_owtt import teensy_interface as ti

from full_stack_harness import (
    DRIVER_AVAILABLE,
    Stack,
    exe,
    inject_until,
    teensy_responder,
    wait_until,
)


# The follower mutes a leader whose position repeats, so each retry moves it.
LAT_STEP = 1e-5  # degrees, ~1 m


def _leader_frames(modem_id, lat, lon, delta_line, prefix=b''):
    """One leader broadcast (#B with a DCCL pose) and the #I the Teensy adds."""
    from serial_ping_pkg.common.dccl_codec import pack_pose
    payload = prefix + pack_pose(lat, lon)
    return [f'#B{modem_id}{len(payload):02d}'.encode('ascii') + payload, delta_line]


def _sent_latitude(latitude, first, attempts=20):
    """True when ``latitude`` is one of the latitudes inject_until sent."""
    return any(abs(latitude - (first + n * LAT_STEP)) < 5e-8 for n in range(attempts))


# --------------------------------------------------------------------------- #
# Pure protocol logic                                                         #
# --------------------------------------------------------------------------- #

def test_config_command_wire():
    """Wire mode is ``$Y<own_id>W``."""
    assert ti.build_config_command(ti.TeensyMode.WIRE, '007') == '$Y007W'


def test_config_command_receiver():
    """Receiver mode is ``$Y<own_id>R``."""
    assert ti.build_config_command(ti.TeensyMode.RECEIVER, '101') == '$Y101R'


def test_config_command_transmitter_first():
    """Transmitter that goes first listens for 000."""
    cmd = ti.build_config_command(ti.TeensyMode.TRANSMITTER, '042', '000', 1)
    assert cmd == '$Y042T0001s'


def test_config_command_transmitter_wait():
    """Transmitter that waits for modem 007 with a 4-epoch cadence."""
    cmd = ti.build_config_command(ti.TeensyMode.TRANSMITTER, '042', '007', 4)
    assert cmd == '$Y042T0074s'


def test_config_command_zero_pads_ids():
    """Numeric ids are zero-padded to three digits."""
    cmd = ti.build_config_command(ti.TeensyMode.TRANSMITTER, 7, 7, 4)
    assert cmd == '$Y007T0074s'


def test_gps_command():
    """GPS update is ``$G<lat>,<lon>`` at ``ascii_on_air.LATLON_DECIMALS``."""
    assert ti.build_gps_command(59.1, 18.8) == '$G59.1000000,18.8000000'


def test_parse_broadcast_latlon():
    """ASCII lat,lon is not an OWTT position. The payload text is still returned."""
    data = '59.12345678,18.87654321'
    frame = '#B007%02d%s' % (len(data), data)
    assert ti.parse_broadcast_position(frame) is None
    assert ti.parse_broadcast_payload(frame) == ('007', data)


def test_parse_broadcast_timestamped_gps():
    """stick-v1 envelope unwraps ASCII text, but that text is not a position."""
    app = '59.34837037,18.07220699'
    payload = f'T04|003A|P|{app}'
    frame = f'#B002{len(payload):02d}{payload}'
    assert ti.parse_broadcast_position(frame) is None
    modem_id, data = ti.parse_broadcast_payload(frame)
    assert modem_id == '002'
    assert data == app


def test_unwrap_timestamp_envelope_meta():
    """Envelope meta is available; a non-envelope buffer is left alone."""
    payload = 'T04|003A|P|59.1,18.2'
    meta, app = ti.unwrap_timestamp_envelope(payload)
    assert app == '59.1,18.2'
    assert meta == {
        'tx_ss': 4,
        'tx_fraction_us': 0,
        'tx_time_us': 4_000_000,
        'sequence': 0x3A,
        'timing_mode': 'P',
        'holdover_age_s': 0,
    }
    assert ti.unwrap_timestamp_envelope('59.1,18.2') == (None, '59.1,18.2')
    assert ti.unwrap_timestamp_envelope('TEL:P1,2') == (None, 'TEL:P1,2')


def test_unwrap_timestamp_envelope_holdover():
    """holdover field present only when TX is free-running."""
    payload = 'T04|003A|H|0000000B|59.1,18.2'
    meta, app = ti.unwrap_timestamp_envelope(payload)
    assert app == '59.1,18.2'
    assert meta['timing_mode'] == 'H'
    assert meta['holdover_age_s'] == 0xB
    assert meta['tx_ss'] == 4


def test_parse_broadcast_timestamped_telemetry_not_gps():
    """Tagged ASCII after the envelope is not an OWTT position."""
    app = 'P58.8,17.6;D1.0'
    payload = f'T04|0001|H|0000000B|{app}'
    frame = f'#B101{len(payload):02d}{payload}'
    assert ti.parse_broadcast_position(frame) is None
    assert ti.parse_broadcast_payload(frame) == ('101', app)


def test_parse_broadcast_bad_length():
    """A length field that does not match the payload is rejected."""
    assert ti.parse_broadcast_payload('#B00799,18') is None


def test_parse_broadcast_non_broadcast():
    """Non-``#B`` lines are not treated as broadcasts."""
    assert ti.parse_broadcast_payload('#I123') is None


def test_parse_broadcast_bytes_and_binary_application():
    """Length-prefixed frames accept bytes; opaque application stays bytes."""
    gps = '59.1234567,18.7654321'
    payload = f'T04|003A|P|{gps}'
    frame = f'#B007{len(payload):02d}{payload}'.encode('ascii')
    assert ti.parse_broadcast_position(frame) is None
    modem_id, app = ti.parse_broadcast_payload(frame)
    assert modem_id == '007'
    assert app == gps

    blob = b'T04|0001|P|' + b'\xff\x00\x0a\x7f'
    framed = b'#B002' + f'{len(blob):02d}'.encode('ascii') + blob
    assert ti.parse_broadcast_position(framed) is None
    modem_id, app = ti.parse_broadcast_payload(framed)
    assert modem_id == '002'
    assert app == b'\xff\x00\x0a\x7f'


def test_parse_broadcast_position_dccl_pose():
    """Stick GPS on air is DCCL Pose after the envelope."""
    from serial_ping_pkg.common.dccl_codec import pack_pose

    blob = pack_pose(59.34837037, 18.07220699)
    payload = b'T04|003A|P|' + blob
    frame = b'#B002' + f'{len(payload):02d}'.encode('ascii') + payload
    got = ti.parse_broadcast_position(frame)
    assert got is not None
    modem_id, lat, lon = got
    assert modem_id == '002'
    assert lat == pytest.approx(59.34837037, abs=5e-8)
    assert lon == pytest.approx(18.07220699, abs=5e-8)
    assert ti.build_telemetry_command(blob).startswith(b'$K')

    prefixed = b'T04|003A|P|' + b'TEL:' + blob
    prefixed_frame = b'#B002' + f'{len(prefixed):02d}'.encode('ascii') + prefixed
    assert ti.parse_broadcast_position(prefixed_frame) is None

    from serial_ping_pkg.owtt_beacon.beacon_telemetry import encode_telemetry
    telem = encode_telemetry(['position'], position=(59.0, 18.0))
    telem_frame = b'#B101' + f'{len(telem):02d}'.encode('ascii') + telem
    assert ti.parse_broadcast_position(telem_frame) is None


def test_build_broadcast_command_bytes():
    """Binary ``$B`` payloads stay bytes so the caller can write_bytes."""
    raw = b'He\nlo'
    cmd = ti.build_broadcast_command(raw)
    assert cmd == b'$B05He\nlo'
    assert ti.build_broadcast_command('OK') == '$B02OK'


def test_build_telemetry_command_length_prefix():
    """``$K`` uses the same two-digit length prefix as ``$B``."""
    raw = b'He\nlo'
    assert ti.build_telemetry_command(raw) == b'$K05He\nlo'
    assert ti.build_telemetry_command('OK') == '$K02OK'


def test_parse_owtt_delta():
    """An ``#I`` line yields the delta in microseconds."""
    assert ti.parse_owtt_delta('#I123456') == 123456.0


def test_parse_owtt_delta_wrong_prefix():
    """A non-``#I`` line is not parsed as a delta."""
    assert ti.parse_owtt_delta('#B123') is None


def test_delta_to_range():
    """Range is (delta - offset) * 1e-6 * c."""
    assert ti.delta_to_range_m(123456, 6456, 1500.0) == pytest.approx(175.5)


# --------------------------------------------------------------------------- #
# pty-based integration tests                                                 #
# --------------------------------------------------------------------------- #

_skip_owtt = pytest.mark.skipif(
    not DRIVER_AVAILABLE or exe('owtt_follower_node') is None,
    reason="serial_ping_pkg / succorfish_driver not built/sourced")


@_skip_owtt
@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_wire_mode_reset_on_exit(sig):
    """A graceful shutdown leaves the Teensy in wire mode ($Y<id>W) on the wire.

    Full-stack: signal the follower, then tear the whole stack down. The Teensy
    must end up in wire mode by the time everything is gone. Two mechanisms can
    deliver it -- the node's best-effort publish on its way out, and (the
    race-free backstop) the driver replaying the follower's registered shutdown
    command when the driver itself exits. We assert the *end state* (wire mode
    reached the pty), not which path produced it.
    """
    st = Stack(profile='teensy').start_driver()
    st.start_node(exe('owtt_follower_node'))
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0), \
        f"never saw receiver config; got {st.fake.commands()!r}"
    st.node.send_signal(sig)
    node_out, driver_out = st.stop()  # stops node, then driver (replays $Y<id>W)
    saw_wire = any(c.endswith('W') for c in st.fake.commands())
    assert saw_wire, (
        f"no wire-mode reset after shutdown; got {st.fake.commands()!r}\n"
        f"--- node ---\n{node_out}\n--- driver ---\n{driver_out}")


@_skip_owtt
def test_wire_mode_reset_when_driver_exits():
    """The driver replays the node's registered ``$Y<id>W`` on its OWN exit.

    The follower registers wire-mode as the driver's shutdown command at startup.
    Here we kill the *driver* (the node stays up) and assert the wire-mode command
    still reaches the pty -- the race-free guarantee, since the driver is the last
    holder of the open port.
    """
    st = Stack(profile='teensy').start_driver()
    st.start_node(exe('owtt_follower_node'))
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    st.driver.send_signal(signal.SIGINT)  # kill the driver, not the node
    saw_wire = st.fake.wait_for_command(lambda c: c.endswith('W'), timeout=6.0)
    st.stop()
    assert saw_wire, f"driver did not write wire mode on exit; got {st.fake.commands()!r}"


@_skip_owtt
def test_owtt_follower_publishes_position_and_range():
    """Receiver mechanics: a Teensy ``#B``/``#I`` pair -> ROS position + range.

    Inject the leader's relayed broadcast and the OWTT delta the Teensy emits;
    the follower must publish the decoded leader position and the converted range
    (delta_us * 1e-6 * c with the default zero offset).
    """
    from geographic_msgs.msg import GeoPoint
    from std_msgs.msg import Float32
    from serial_ping_pkg.common.dccl_codec import pack_pose

    st = Stack(responder=teensy_responder, profile='teensy').start_driver()
    st.start_probe()
    positions = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='007'))
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='007'))
    st.start_node(exe('owtt_follower_node'),
                  ['-p', 'owtt.offset_us:=0.0'])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    time.sleep(0.5)
    ok = inject_until(st.fake, lambda n: _leader_frames('007', 59.1 + n * LAT_STEP, 18.8,
                                                        '#I150000'),  # 225 m at 1500 m/s
                      lambda: positions and ranges, timeout=8.0)
    node_out, _ = st.stop()
    assert ok, f"no position/range published; out:\n{node_out}"
    assert _sent_latitude(positions[0].latitude, 59.1)
    assert positions[0].longitude == pytest.approx(18.8, abs=5e-8)
    assert ranges[0].data == pytest.approx(225.0, rel=1e-3)


@_skip_owtt
def test_owtt_follower_opens_a_topic_per_modem():
    """A second modem id opens its own latlon and range topics."""
    from geographic_msgs.msg import GeoPoint
    from std_msgs.msg import Float32
    from serial_ping_pkg.common.dccl_codec import pack_pose

    st = Stack(responder=teensy_responder, profile='teensy').start_driver()
    st.start_probe()
    pos_a = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='007'))
    rng_a = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='007'))
    pos_b = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='067'))
    rng_b = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='067'))
    st.start_node(exe('owtt_follower_node'),
                  ['-p', 'owtt.offset_us:=0.0'])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    time.sleep(0.5)

    # #I pairs with the broadcast the node has already handled; the pty keeps
    # each #B ahead of the #I written after it.
    assert inject_until(st.fake, lambda n: _leader_frames('007', 59.1 + n * LAT_STEP, 18.8,
                                                          '#I150000'),
                        lambda: pos_a and rng_a, timeout=8.0)
    ok = inject_until(st.fake, lambda n: _leader_frames('067', 59.2 + n * LAT_STEP, 18.1,
                                                        '#I100000'),  # 150 m
                      lambda: pos_b and rng_b, timeout=8.0)
    node_out, _ = st.stop()
    assert ok, f"second modem did not get its own topics; out:\n{node_out}"
    assert _sent_latitude(pos_a[0].latitude, 59.1)
    assert rng_a[0].data == pytest.approx(225.0, rel=1e-3)
    assert _sent_latitude(pos_b[0].latitude, 59.2)
    assert pos_b[0].longitude == pytest.approx(18.1, abs=5e-8)
    assert rng_b[0].data == pytest.approx(150.0, rel=1e-3)


@_skip_owtt
def test_owtt_follower_publishes_dccl_pose_and_range():
    """Same #B/#I path with host-packed DCCL Pose after the envelope."""
    from geographic_msgs.msg import GeoPoint
    from std_msgs.msg import Float32
    from serial_ping_pkg.common.dccl_codec import pack_pose

    st = Stack(responder=teensy_responder, profile='teensy').start_driver()
    st.start_probe()
    positions = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='007'))
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='007'))
    st.start_node(exe('owtt_follower_node'),
                  ['-p', 'owtt.offset_us:=0.0'])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    time.sleep(0.5)
    inject_until(st.fake, lambda n: _leader_frames('007', 59.1 + n * LAT_STEP, 18.8,
                                                   '#I150000', prefix=b'T04|003A|P|'),
                 lambda: positions and ranges, timeout=8.0)
    got_pos = len(positions) > 0
    got_rng = len(ranges) > 0
    node_out, _ = st.stop()
    assert got_pos, f"no DCCL position published; out:\n{node_out}"
    assert got_rng, f"no range after DCCL pose; out:\n{node_out}"
    assert _sent_latitude(positions[0].latitude, 59.1)
    assert positions[0].longitude == pytest.approx(18.8, abs=5e-8)
    assert ranges[0].data == pytest.approx(225.0, rel=1e-3)


@pytest.mark.skipif(not DRIVER_AVAILABLE or exe('owtt_leader_node') is None,
                    reason="serial_ping_pkg / succorfish_driver not built/sourced")
def test_leader_waits_for_ack():
    """The leader withholds $K until it sees #Y,OK,<id>, then proceeds.

    Full-stack: the leader's config goes leader -> driver -> pty, and the ack we
    inject on the pty flows pty -> driver RX -> leader. A bare #A is not enough.
    """
    st = Stack(profile='teensy').start_driver()
    st.start_node(
        exe('owtt_leader_node'),
        ['-p', "teensy.own_modem_id:='042'",
         '-p', 'teensy.broadcast_interval_s:=4',
         '-p', 'leader.send_period_s:=0.5'])
    assert st.fake.wait_for_command('$Y042T0004s', timeout=6.0), \
        f"never saw transmitter config; got {st.fake.commands()!r}"
    # Before the mode-apply OK, the leader must NOT have started sending pose.
    time.sleep(1.5)
    before_ack = st.fake.commands()
    st.fake.inject('#A042')  # modem address only — must not release $K
    time.sleep(1.0)
    mid = st.fake.commands()
    assert not any(c.startswith('$K') or c.startswith('$G') for c in mid), \
        f"leader sent pose after #A alone: {mid!r}"
    st.fake.inject('#Y,OK,042,T,000,4')
    time.sleep(1.5)  # let the leader process the OK and start
    out, _ = st.stop()
    assert not any(c.startswith('$K') or c.startswith('$G') for c in before_ack), \
        f"leader sent pose before the ack: {before_ack!r}"
    assert 'Teensy config confirmed: #Y,OK,042,T,000,4' in out
