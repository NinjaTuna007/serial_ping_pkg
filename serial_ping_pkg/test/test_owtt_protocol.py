"""Tests for the tuper_owtt Teensy serial protocol.

Two layers:

* Pure-logic checks of the command builders / parsers in ``teensy_interface``
  (fast, no ROS, no hardware).
* pty-based *full-stack* integration tests: the nodes do not open the serial
  port, so these launch the ``succorfish_driver`` node bound to a pseudo-serial
  port AND the owtt node, and verify the wire-mode-on-exit guarantee and the
  leader's ``#Y,OK`` config gating travel correctly over the driver's ROS interface
  (TX/RX/SendCommand). They are skipped automatically if the packages are not
  built/sourced.
"""

from __future__ import annotations

import signal
import time
from typing import TYPE_CHECKING

import pytest

from serial_ping_interfaces.msg import Topics as PackageTopics
from serial_ping_pkg.tuper_owtt import teensy_interface as ti

from full_stack_harness import (
    DRIVER_AVAILABLE,
    RosProbe,
    Stack,
    exe,
    inject_until,
    fake_teensy,
    wait_until,
)

if TYPE_CHECKING:
    from google.protobuf.message import Message
    from rclpy.timer import Timer
    from tf2_ros import StaticTransformBroadcaster


# The follower mutes a leader whose position repeats, so each retry moves it.
LAT_STEP = 1e-5  # degrees, ~1 m

# The OWTT nodes run in their robot's namespace and get robot_name, the tf
# prefix of their modem_link, as a parameter, as the launch files do.
LEADER_ROBOT = 'stick_1'
FOLLOWER_ROBOT = 'stick_3'


def _leader_frames(modem_id: str, lat: float, lon: float, delta_line: str,
                   prefix: bytes = b'', depth: float | None = None) -> list[bytes | str]:
    """One leader broadcast (#B with a DCCL pose, with ``depth`` if given) and the #I the Teensy adds."""
    from serial_ping_pkg.common.dccl_codec import pack_pose
    payload = prefix + pack_pose(lat, lon, depth=depth)
    return [f'#B{modem_id}{len(payload):02d}'.encode('ascii') + payload, delta_line]


def _sent_latitude(latitude: float, first: float, attempts: int = 20) -> bool:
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


@pytest.mark.parametrize('word, expected', [
    ('transmitter', ti.TeensyMode.TRANSMITTER),
    ('WIRE', ti.TeensyMode.WIRE),
    ('receiver', None),
    ('recv', None),
])
def test_teensy_mode_allows_only_the_role_or_wire(word: str, expected: ti.TeensyMode | None):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from serial_ping_pkg.tuper_owtt.owtt_base import WireSafeSerialNode
    # Its own context, so the live-node tests' global rclpy state is untouched.
    context = rclpy.Context()
    rclpy.init(context=context)
    node = Node('teensy_mode_test', context=context,
                parameter_overrides=[Parameter('teensy.mode', value=word)])
    try:
        if expected is None:
            with pytest.raises(ValueError, match="teensy.mode must be 'transmitter' or 'wire'"):
                WireSafeSerialNode.declare_teensy_mode(node, ti.TeensyMode.TRANSMITTER)
        else:
            assert WireSafeSerialNode.declare_teensy_mode(node, ti.TeensyMode.TRANSMITTER) is expected
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)


def _position(frame: str | bytes) -> ti.BroadcastPosition:
    """The leader position in a ``#B`` frame, the way the follower reads it."""
    _modem_id, app = ti.parse_broadcast_payload(frame)
    return ti.pose_from_application(app)


def test_parse_broadcast_latlon():
    """ASCII lat,lon is not an OWTT position. The payload text is still returned."""
    data = '59.12345678,18.87654321'
    frame = '#B007%02d%s' % (len(data), data)
    with pytest.raises(ValueError):
        _position(frame)
    assert ti.parse_broadcast_payload(frame) == ('007', data.encode())


def test_parse_broadcast_timestamped_gps():
    """stick-v1 envelope unwraps ASCII text, but that text is not a position."""
    app = '59.34837037,18.07220699'
    payload = f'T04|003A|P|{app}'
    frame = f'#B002{len(payload):02d}{payload}'
    with pytest.raises(ValueError):
        _position(frame)
    modem_id, data = ti.parse_broadcast_payload(frame)
    assert modem_id == '002'
    assert data == app.encode()


def test_unwrap_timestamp_envelope():
    """The envelope is stripped; a non-envelope or malformed buffer is left alone."""
    assert ti.unwrap_timestamp_envelope(b'T04|003A|P|59.1,18.2') == b'59.1,18.2'
    assert ti.unwrap_timestamp_envelope(b'59.1,18.2') == b'59.1,18.2'
    assert ti.unwrap_timestamp_envelope(b'TEL:P1,2') == b'TEL:P1,2'
    # TX second over 59 and a sequence over 0xFFFF are not envelopes.
    assert ti.unwrap_timestamp_envelope(b'T60|003A|P|x') == b'T60|003A|P|x'
    assert ti.unwrap_timestamp_envelope(b'T04|10000|P|x') == b'T04|10000|P|x'
    # An envelope with nothing after it is not one either.
    assert ti.unwrap_timestamp_envelope(b'T04|003A|P|') == b'T04|003A|P|'


def test_unwrap_timestamp_envelope_holdover():
    """holdover field present only when TX is free-running."""
    assert ti.unwrap_timestamp_envelope(b'T04|003A|H|0000000B|59.1,18.2') == b'59.1,18.2'
    # H without its holdover field is not an envelope.
    assert ti.unwrap_timestamp_envelope(b'T04|003A|H|59.1') == b'T04|003A|H|59.1'
    assert ti.unwrap_timestamp_envelope(b'T04|003A|W|\xff\x00') == b'\xff\x00'


def test_parse_broadcast_timestamped_telemetry_not_gps():
    """Tagged ASCII after the envelope is not an OWTT position."""
    app = 'P58.8,17.6;D1.0'
    payload = f'T04|0001|H|0000000B|{app}'
    frame = f'#B101{len(payload):02d}{payload}'
    with pytest.raises(ValueError):
        _position(frame)
    assert ti.parse_broadcast_payload(frame) == ('101', app.encode())


def test_parse_broadcast_bad_length():
    """A length field that does not match the payload is rejected."""
    assert ti.parse_broadcast_payload('#B00799,18') is None


def test_parse_broadcast_non_broadcast():
    """Non-``#B`` lines are not treated as broadcasts."""
    assert ti.parse_broadcast_payload('#I123') is None


def test_parse_broadcast_bytes_and_binary_application():
    """Length-prefixed frames accept bytes; the application is bytes, ASCII or not."""
    gps = '59.1234567,18.7654321'
    payload = f'T04|003A|P|{gps}'
    frame = f'#B007{len(payload):02d}{payload}'.encode('ascii')
    with pytest.raises(ValueError):
        _position(frame)
    modem_id, app = ti.parse_broadcast_payload(frame)
    assert modem_id == '007'
    assert app == gps.encode()

    blob = b'T04|0001|P|' + b'\xff\x00\x0a\x7f'
    framed = b'#B002' + f'{len(blob):02d}'.encode('ascii') + blob
    with pytest.raises(ValueError):
        _position(framed)
    modem_id, app = ti.parse_broadcast_payload(framed)
    assert modem_id == '002'
    assert app == b'\xff\x00\x0a\x7f'


def test_pose_from_application_dccl_pose():
    """Stick GPS on air is DCCL Pose after the envelope."""
    from serial_ping_pkg.common.dccl_codec import pack_pose

    blob = pack_pose(59.34837037, 18.07220699)
    payload = b'T04|003A|P|' + blob
    frame = b'#B002' + f'{len(payload):02d}'.encode('ascii') + payload
    got = _position(frame)
    assert got.lat == pytest.approx(59.34837037, abs=5e-8)
    assert got.lon == pytest.approx(18.07220699, abs=5e-8)
    assert got.depth is None
    deep = b'T04|003A|P|' + pack_pose(59.34837037, 18.07220699, depth=12.5)
    deep_frame = b'#B002' + f'{len(deep):02d}'.encode('ascii') + deep
    assert _position(deep_frame).depth == pytest.approx(12.5)
    assert ti.build_telemetry_command(blob).startswith(b'$K')

    prefixed = b'T04|003A|P|' + b'TEL:' + blob
    prefixed_frame = b'#B002' + f'{len(prefixed):02d}'.encode('ascii') + prefixed
    with pytest.raises(ValueError):
        _position(prefixed_frame)

    from serial_ping_pkg.owtt_beacon.beacon_telemetry import encode_telemetry
    telem = encode_telemetry(['position'], position=(59.0, 18.0))
    telem_frame = b'#B101' + f'{len(telem):02d}'.encode('ascii') + telem
    with pytest.raises(ValueError):
        _position(telem_frame)


def test_build_broadcast_command_bytes():
    """Binary ``$B`` payloads stay bytes so the caller can write_bytes."""
    raw = b'He\nlo'
    cmd = ti.build_broadcast_command(raw)
    assert cmd == b'$B05He\nlo'


def test_build_telemetry_command_length_prefix():
    """``$K`` uses the same two-digit length prefix as ``$B``."""
    raw = b'He\nlo'
    assert ti.build_telemetry_command(raw) == b'$K05He\nlo'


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
    st = Stack(profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_node(exe('owtt_follower_node'),
                  ['-p', f'robot_name:={FOLLOWER_ROBOT}',
                   '-p', "owtt.ping_modem_ids:='101'"])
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
    st = Stack(profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_node(exe('owtt_follower_node'),
                  ['-p', f'robot_name:={FOLLOWER_ROBOT}',
                   '-p', "owtt.ping_modem_ids:='101'"])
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

    st = Stack(responder=fake_teensy, profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_probe()
    positions = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='007'))
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='007'))
    st.start_node(exe('owtt_follower_node'),
                  ['-p', f'robot_name:={FOLLOWER_ROBOT}',
                   '-p', 'owtt.offset_us:=0.0',
                   '-p', "owtt.ping_modem_ids:='101'"])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    time.sleep(0.5)
    ok = inject_until(st.fake, lambda n: _leader_frames('007', 59.1 + n * LAT_STEP, 18.8,
                                                        '#I150000'),  # 225 m at 1500 m/s
                      lambda: positions and ranges, timeout=8.0)
    node_out, _ = st.stop()
    assert ok, f"no position/range published; out:\n{node_out}"
    assert _sent_latitude(positions[0].latitude, 59.1)
    assert positions[0].longitude == pytest.approx(18.8, abs=5e-8)
    assert positions[0].altitude == 0.0   # the leader sent no depth
    assert ranges[0].data == pytest.approx(225.0, rel=1e-3)


@_skip_owtt
def test_owtt_follower_opens_a_topic_per_modem():
    """A second modem id opens its own latlon and range topics."""
    from geographic_msgs.msg import GeoPoint
    from std_msgs.msg import Float32

    st = Stack(responder=fake_teensy, profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_probe()
    pos_a = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='007'))
    rng_a = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='007'))
    pos_b = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='067'))
    rng_b = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='067'))
    st.start_node(exe('owtt_follower_node'),
                  ['-p', f'robot_name:={FOLLOWER_ROBOT}',
                   '-p', 'owtt.offset_us:=0.0',
                   '-p', "owtt.ping_modem_ids:='101'"])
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
    """Same #B/#I path with host-packed DCCL Pose after the envelope, from a leader 12.5 m deep."""
    from geographic_msgs.msg import GeoPoint
    from std_msgs.msg import Float32

    st = Stack(responder=fake_teensy, profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_probe()
    positions = st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id='007'))
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='007'))
    st.start_node(exe('owtt_follower_node'),
                  ['-p', f'robot_name:={FOLLOWER_ROBOT}',
                   '-p', 'owtt.offset_us:=0.0',
                   '-p', "owtt.ping_modem_ids:='101'"])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    time.sleep(0.5)
    inject_until(st.fake, lambda n: _leader_frames('007', 59.1 + n * LAT_STEP, 18.8,
                                                   '#I150000', prefix=b'T04|003A|P|', depth=12.5),
                 lambda: positions and ranges, timeout=8.0)
    got_pos = len(positions) > 0
    got_rng = len(ranges) > 0
    node_out, _ = st.stop()
    assert got_pos, f"no DCCL position published; out:\n{node_out}"
    assert got_rng, f"no range after DCCL pose; out:\n{node_out}"
    assert _sent_latitude(positions[0].latitude, 59.1)
    assert positions[0].longitude == pytest.approx(18.8, abs=5e-8)
    assert positions[0].altitude == pytest.approx(-12.5)
    assert ranges[0].data == pytest.approx(225.0, rel=1e-3)


@_skip_owtt
def test_owtt_follower_pairs_each_range_with_the_broadcast_before_it():
    """Back-to-back #B/#I from two leaders: every range lands on its own leader's topic.

    The Teensy writes each #I right after the #B it times. The follower pairs an
    #I with the last broadcast it handled, so if the two came on different
    topics an #I could overtake its #B and be charged to the other leader.
    """
    from geographic_msgs.msg import GeoPoint
    from std_msgs.msg import Float32

    st = Stack(responder=fake_teensy, profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_probe()
    ranges = {
        modem_id: st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id=modem_id),
                                   depth=100)
        for modem_id in ('007', '067')
    }
    positions = {
        modem_id: st.probe.collect(GeoPoint, PackageTopics.OWTT_LEADER_LATLON_TOPIC.format(modem_id=modem_id))
        for modem_id in ('007', '067')
    }
    st.start_node(exe('owtt_follower_node'),
                  ['-p', f'robot_name:={FOLLOWER_ROBOT}',
                   '-p', 'owtt.offset_us:=0.0',
                   '-p', 'owtt.auto_calibrate:=false'])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    time.sleep(0.5)

    # 007 at 225 m (#I150000), 067 at 150 m (#I100000). Open both leaders'
    # topics first, so discovery cannot cost the burst any messages.
    def both_leaders(n):
        return (_leader_frames('007', 59.1 + n * LAT_STEP, 18.8, '#I150000')
                + _leader_frames('067', 59.2 + n * LAT_STEP, 18.1, '#I100000'))

    opened = inject_until(st.fake, both_leaders,
                          lambda: all(ranges.values()) and all(positions.values()), timeout=10.0)
    warmup = {modem_id: len(got) for modem_id, got in ranges.items()}
    pairs = 40
    for n in range(100, 100 + pairs):
        for frame in both_leaders(n):
            st.fake.inject(frame)
        # A pause between rounds, none between a #B and its #I, as on the wire.
        time.sleep(0.02)
    wait_until(lambda: sum(len(got) - warmup[m] for m, got in ranges.items()) >= 2 * pairs, timeout=5.0)
    node_out, _ = st.stop()

    assert opened, f"leaders' topics never opened; out:\n{node_out}"
    expected_m = {'007': 225.0, '067': 150.0}
    for modem_id, got in ranges.items():
        burst = [msg.data for msg in got[warmup[modem_id]:]]
        assert len(burst) >= pairs // 2, f"{modem_id}: only {len(burst)} ranges; out:\n{node_out}"
        wrong = [r for r in burst if r != pytest.approx(expected_m[modem_id], rel=1e-3)]
        assert not wrong, f"{modem_id}: {len(wrong)}/{len(burst)} ranges paired with the other leader: {wrong}"


@pytest.mark.skipif(not DRIVER_AVAILABLE or exe('owtt_leader_node') is None,
                    reason="serial_ping_pkg / succorfish_driver not built/sourced")
def test_leader_waits_for_ack():
    """The leader withholds $K until it sees #Y,OK,<id>, then proceeds.

    Full-stack: the leader's config goes leader -> driver -> pty, and the ack we
    inject on the pty flows pty -> driver RX -> leader. A bare #A is not enough.
    """
    st = Stack(profile='teensy', namespace=LEADER_ROBOT).start_driver()
    st.start_node(
        exe('owtt_leader_node'),
        ['-p', f'robot_name:={LEADER_ROBOT}',
         '-p', "teensy.own_modem_id:='042'",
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


# --------------------------------------------------------------------------- #
# Modem position from tf (smarc_georef_cpp GeorefUtils)                       #
# --------------------------------------------------------------------------- #

# A fake utm frame with the modem on zone 34's central meridian (21 E), where
# the UTM northing is exactly 0.9996 x the WGS84 meridian arc from the equator,
# so the expected lat/lon needs no UTM library.
UTM_FRAME = 'utm_34_V'
MODEM_LAT, MODEM_LON = 59.0, 21.0
UTM_SCALE = 0.9996
UTM_FALSE_EASTING_M = 500000.0


def _publish_modem_in_utm(probe: RosProbe, robot: str) -> StaticTransformBroadcaster:
    """Latch ``<robot>/modem_link`` at (MODEM_LAT, MODEM_LON) under UTM_FRAME on /tf_static.

    Returns the broadcaster; the caller keeps it alive for the test.
    """
    from geographiclib.geodesic import Geodesic
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import StaticTransformBroadcaster
    from serial_ping_interfaces.msg import Links

    meridian_arc_m = Geodesic.WGS84.Inverse(0.0, MODEM_LON, MODEM_LAT, MODEM_LON)['s12']
    utm_to_modem = TransformStamped()
    utm_to_modem.header.stamp = probe.node.get_clock().now().to_msg()
    utm_to_modem.header.frame_id = UTM_FRAME
    utm_to_modem.child_frame_id = f'{robot}/{Links.MODEM_LINK}'
    utm_to_modem.transform.translation.x = UTM_FALSE_EASTING_M
    utm_to_modem.transform.translation.y = UTM_SCALE * meridian_arc_m
    utm_to_modem.transform.rotation.w = 1.0
    broadcaster = StaticTransformBroadcaster(probe.node)
    broadcaster.sendTransform(utm_to_modem)
    return broadcaster


def _pushed_poses(raw: bytes) -> list[Message]:
    """Decode every ``$K<nn><DCCL Pose>`` the leader wrote to the Teensy, as DCCL ``Pose`` messages."""
    from serial_ping_pkg.common.dccl_codec import unpack
    poses = []
    start = raw.find(b'$K')
    while start >= 0:
        length = int(raw[start + 2:start + 4])
        poses.append(unpack(raw[start + 4:start + 4 + length]))
        start = raw.find(b'$K', start + 4 + length)
    return poses


@pytest.mark.skipif(not DRIVER_AVAILABLE or exe('owtt_leader_node') is None,
                    reason="serial_ping_pkg / succorfish_driver not built/sourced")
def test_leader_pushes_modem_position_from_tf():
    """The $K pose is the modem_link origin in the utm frame, read through GeorefUtils."""
    from geographic_msgs.msg import GeoPoint
    from smarc_msgs.msg import Topics

    st = Stack(profile='teensy', namespace=LEADER_ROBOT).start_driver()
    st.start_probe()
    broadcaster = _publish_modem_in_utm(st.probe, LEADER_ROBOT)
    # smarc/latlon is only the GPS liveness signal; its value is not what is sent.
    gps = st.probe.publisher(GeoPoint, Topics.POS_LATLON_TOPIC)
    gps_timer = st.probe.node.create_timer(
        0.2, lambda: gps.publish(GeoPoint(latitude=10.0, longitude=10.0)))
    st.start_node(
        exe('owtt_leader_node'),
        ['-p', f'robot_name:={LEADER_ROBOT}',
         '-p', "teensy.own_modem_id:='042'",
         '-p', 'leader.send_period_s:=0.5'])
    assert st.fake.wait_for_command(lambda c: c.startswith('$Y042T'), timeout=6.0)
    st.fake.inject('#Y,OK,042,T,000,4')
    pushed = wait_until(lambda: _pushed_poses(st.fake.raw_bytes()), timeout=8.0)
    out, _ = st.stop()
    del broadcaster, gps_timer
    assert pushed, f"leader never pushed a pose; out:\n{out}"
    pose = _pushed_poses(st.fake.raw_bytes())[0]
    # DCCL Pose carries 7 decimals.
    assert pose.lat == pytest.approx(MODEM_LAT, abs=2e-7)
    assert pose.lon == pytest.approx(MODEM_LON, abs=2e-7)
    assert not pose.HasField('depth')   # nothing published smarc/depth


@pytest.mark.skipif(not DRIVER_AVAILABLE or exe('owtt_leader_node') is None,
                    reason="serial_ping_pkg / succorfish_driver not built/sourced")
def test_leader_sends_its_depth_when_it_has_one():
    """A leader with smarc/depth puts it in the Pose (the codec test covers the clamp)."""
    from geographic_msgs.msg import GeoPoint
    from smarc_msgs.msg import Topics
    from std_msgs.msg import Float32

    st = Stack(profile='teensy', namespace=LEADER_ROBOT).start_driver()
    st.start_probe()
    broadcaster = _publish_modem_in_utm(st.probe, LEADER_ROBOT)
    gps = st.probe.publisher(GeoPoint, Topics.POS_LATLON_TOPIC)
    depth = st.probe.publisher(Float32, Topics.DEPTH_TOPIC)

    def tick() -> None:
        gps.publish(GeoPoint(latitude=10.0, longitude=10.0))
        depth.publish(Float32(data=12.5))

    timer = st.probe.node.create_timer(0.2, tick)
    st.start_node(
        exe('owtt_leader_node'),
        ['-p', f'robot_name:={LEADER_ROBOT}',
         '-p', "teensy.own_modem_id:='042'",
         '-p', 'leader.send_period_s:=0.5'])
    assert st.fake.wait_for_command(lambda c: c.startswith('$Y042T'), timeout=6.0)
    st.fake.inject('#Y,OK,042,T,000,4')
    deep = wait_until(
        lambda: any(p.HasField('depth') for p in _pushed_poses(st.fake.raw_bytes())), timeout=8.0)
    out, _ = st.stop()
    del broadcaster, timer
    assert deep, f"leader never sent a depth; out:\n{out}"
    pose = next(p for p in _pushed_poses(st.fake.raw_bytes()) if p.HasField('depth'))
    assert pose.depth == pytest.approx(12.5, abs=0.01)


def _publish_own_odom(probe: RosProbe, hacc_m: float) -> Timer:
    """Publish a stamped smarc/odom whose x/y variances give ``hacc_m`` (0 = unknown) every 0.2 s; keep the timer."""
    from nav_msgs.msg import Odometry
    from smarc_msgs.msg import Topics
    from odom_covariance import odom_covariance

    odom_pub = probe.publisher(Odometry, Topics.ODOM_TOPIC)

    def tick() -> None:
        odom = Odometry()
        odom.header.stamp = probe.node.get_clock().now().to_msg()
        odom.pose.covariance = odom_covariance(hacc_m)
        odom_pub.publish(odom)

    return probe.node.create_timer(0.2, tick)


def _follower_ranges_300_m_north(own_hacc_m: float) -> tuple[list[float], str]:
    """Run the follower against a leader 300 m north (true offset 78 ms, configured 0), own hAcc as given.

    With min_samples 1 the first sample that passes the hAcc gate locks.
    Returns the published ranges and the node's output.
    """
    from std_msgs.msg import Float32
    from serial_ping_pkg.common.geo import offset_latlon

    st = Stack(responder=fake_teensy, profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_probe()
    broadcaster = _publish_modem_in_utm(st.probe, FOLLOWER_ROBOT)
    odom_timer = _publish_own_odom(st.probe, own_hacc_m)
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='007'))
    st.start_node(exe('owtt_follower_node'),
                  ['-p', f'robot_name:={FOLLOWER_ROBOT}',
                   '-p', 'owtt.offset_us:=0.0',
                   '-p', 'owtt.calib_truth:=gps',
                   '-p', 'owtt.calib_min_samples:=1'])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=6.0)
    time.sleep(0.5)
    leader_lat, leader_lon = offset_latlon(MODEM_LAT, MODEM_LON, 0.0, 300.0)
    # Each retry moves the leader LAT_STEP (~1 m) north, so allow a few metres.
    inject_until(st.fake, lambda n: _leader_frames('007', leader_lat + n * LAT_STEP, leader_lon, '#I278000'),
                 lambda: len(ranges) >= 3, timeout=10.0)
    node_out, _ = st.stop()
    del broadcaster, odom_timer
    return [r.data for r in ranges], node_out


@_skip_owtt
def test_follower_auto_calibrates_against_own_modem_from_tf():
    """Auto-cal takes the follower's own modem position from tf, while its stamped odometry says hAcc 0.1 m.

    The range then comes out at the true 300 m. Without the tf position it
    would stay on the configured 0 offset: (78000 + 200000) us x 1500 m/s = 417 m.
    """
    ranges, node_out = _follower_ranges_300_m_north(own_hacc_m=0.1)
    assert sum(abs(r - 300.0) < 25.0 for r in ranges) >= 2, f"no two auto-calibrated ranges near 300 m; got {ranges}; out:\n{node_out}"
    assert 'Locked.' in node_out


@_skip_owtt
def test_follower_does_not_auto_calibrate_without_own_accuracy():
    """An odometry with zero x/y variance (u-blox before NAV-COV) is unknown accuracy: no sample, configured offset."""
    ranges, node_out = _follower_ranges_300_m_north(own_hacc_m=0.0)
    assert ranges and all(abs(r - 417.0) < 5.0 for r in ranges), f"expected the configured offset's 417 m; got {ranges}"
    assert 'Locked.' not in node_out
    assert 'No usable own position accuracy' in node_out


@_skip_owtt
def test_follower_locks_from_pings_with_no_gps_or_odometry():
    """The follower pings the leader in its own slots and locks on the true offset with no tf and no smarc/odom.

    Leader 001 keys every 2 s, 150 m away: true offset 78 ms, so its #I says 178000 us,
    and the fake Teensy's modem answers each $P001 at 150 m. Its #B and #I come 0.7 s
    into each slot on the wall clock, as on the HIL bench. The configured 78076 us would
    give 149.9 m; locked, the range is 150 m.
    """
    from std_msgs.msg import Float32
    from succorfish_driver.backends import teensy_replies

    interval_s = 2
    st = Stack(responder=lambda command: teensy_replies(command, 150.0, 1500.0),
               profile='teensy', namespace=FOLLOWER_ROBOT).start_driver()
    st.start_probe()
    ranges = st.probe.collect(Float32, PackageTopics.OWTT_LEADER_RANGE_TOPIC.format(modem_id='001'), depth=100)
    st.start_node(exe('owtt_follower_node'),
                  ['-p', "teensy.own_modem_id:='003'",
                   '-p', "owtt.ping_modem_ids:='003'",
                   '-p', 'owtt.calib_min_samples:=3',
                   '-p', f'acoustic.broadcast_interval_s:={interval_s}'])
    assert st.fake.wait_for_command(lambda c: c.endswith('R'), timeout=10.0)

    def pings() -> int:
        return sum(command == '$P001' for command in st.fake.commands())

    # Three answered pings, each closed by the next broadcast, lock the pair.
    deadline = time.time() + 75.0
    heard = 0
    while time.time() < deadline and pings() < 4:
        now = time.time()
        time.sleep((interval_s - now % interval_s) + 0.7)
        for frame in _leader_frames('001', 59.1 + heard * LAT_STEP, 18.8, '#I178000'):
            st.fake.inject(frame)
        heard += 1
    time.sleep(0.5)
    node_out, _ = st.stop()

    assert pings() >= 3, f"follower sent {pings()} pings; out:\n{node_out}"
    assert 'from the last 3 ping samples' in node_out and 'Locked.' in node_out, node_out
    assert ranges and ranges[-1].data == pytest.approx(150.0, abs=0.01), [r.data for r in ranges]
