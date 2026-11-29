"""Pure tests for owtt_beacon/surface_unit.py: pairing, range gate, offset calibration, command relay."""

import pytest

from serial_ping_pkg.common.acoustic_command import CommandCode
from serial_ping_pkg.common.geo import offset_latlon
from serial_ping_pkg.common.offset_calibration import OffsetCalibrator, OffsetSource
from serial_ping_pkg.owtt_beacon import beacon_telemetry as bt
from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport, SoundVelocitySource
from serial_ping_pkg.owtt_beacon.agent_map import build_agent_tables
from serial_ping_pkg.owtt_beacon.command_channel import BeaconCommandRequest
from serial_ping_pkg.owtt_beacon.surface_unit import SurfaceUnit

C_MPS = 1500.0
CONFIGURED_US = 79500.0
TRUE_OFFSET_US = 78000.0
HERE = (59.0, 18.0)
# 500 m away (300 m E, 400 m N): every seeded sample sees a 500 m true range.
THERE = offset_latlon(*HERE, 300.0, 400.0)
DELTA_US = TRUE_OFFSET_US + 500.0 / C_MPS * 1e6
# DCCL lat/lon carry 7 decimals (~1 cm): ~7 us of offset at 1500 m/s.
OFFSET_TOL_US = 20.0


class _Log:
    """Stands in for the node's logger; keeps what was said, by level, and takes rclpy's throttle keyword."""

    def __init__(self) -> None:
        """Start with nothing said."""
        self.lines: list[tuple[str, str]] = []

    def __getattr__(self, level: str):
        """debug / info / warn / error all record (level, message); throttle_duration_sec is ignored."""
        def log(message: str, throttle_duration_sec: float = 0.0) -> None:
            self.lines.append((level, message))
        return log

    def warned(self, text: str) -> bool:
        """True when the last warning contains ``text``."""
        warnings = [message for level, message in self.lines if level == 'warn']
        return bool(warnings) and text in warnings[-1]


def _unit(log: _Log, **overrides: object) -> SurfaceUnit:
    """A unit at HERE for beacon 'lolo' on modem 101, locking the offset after 2 samples."""
    _by_name, by_modem = build_agent_tables({}, 'lolo', '101')
    config = dict(
        unit_name='stick_2', beacon_name='lolo', beacon_modem_id='101', own_modem_id='067',
        agents_by_modem=by_modem, telemetry_codec='dccl', min_range_m=1.0, max_range_m=0.0,
        auto_calibrate=True, offset_calibrator=OffsetCalibrator(CONFIGURED_US, min_samples=2),
        sound_velocity=C_MPS, is_commander=True, logger=log)
    config.update(overrides)
    unit = SurfaceUnit(**config)
    unit.unit_position = HERE
    return unit


def _telemetry(seeded: bool = True, depth: float = 0.0, svs: float | None = None) -> bytes:
    fields = ['depth'] + (['position'] if seeded else []) + (['svs'] if svs is not None else [])
    return bt.encode_telemetry(fields, position=THERE, depth=depth, svs=svs)


def test_seeded_telemetry_calibrates_then_locks_the_offset() -> None:
    """Seeded beacon GPS: provisional on sample 1, locked on 2, then reused without seeding."""
    log = _Log()
    unit = _unit(log)
    assert unit.on_telemetry('101', _telemetry()) is not None
    report = unit.on_delta(DELTA_US, now=10.0)
    assert isinstance(report, RangeReport)
    assert report.offset_src is OffsetSource.AUTO_PROVISIONAL
    assert report.offset_us == pytest.approx(TRUE_OFFSET_US, abs=OFFSET_TOL_US)
    assert report.range_m == pytest.approx(500.0, abs=0.05)
    unit.on_telemetry('101', _telemetry())
    assert unit.on_delta(DELTA_US, now=11.0).offset_src is OffsetSource.AUTO_LOCKED
    assert any('Locked.' in message for _, message in log.lines)
    unit.on_telemetry('101', _telemetry(seeded=False))
    unlocked = unit.on_delta(DELTA_US + 1000.0, now=12.0)
    assert unlocked.offset_src is OffsetSource.AUTO_LOCKED
    assert unlocked.range_m == pytest.approx(501.5, abs=0.05)


def test_calibration_uses_the_slant_range_through_the_beacon_depth() -> None:
    """500 m horizontal at 120 m deep is a 514.2 m true range."""
    unit = _unit(_Log())
    unit.on_telemetry('101', _telemetry(depth=120.0))
    slant = (500.0 ** 2 + 120.0 ** 2) ** 0.5
    report = unit.on_delta(TRUE_OFFSET_US + slant / C_MPS * 1e6, now=10.0)
    assert report.offset_us == pytest.approx(TRUE_OFFSET_US, abs=OFFSET_TOL_US)


def test_without_seed_or_with_auto_cal_off_the_configured_offset_is_used() -> None:
    """No seeded position, or auto-cal off: the configured offset."""
    for unit, seeded in ((_unit(_Log()), False), (_unit(_Log(), auto_calibrate=False), True)):
        unit.on_telemetry('101', _telemetry(seeded=seeded))
        report = unit.on_delta(DELTA_US, now=10.0)
        assert (report.offset_us, report.offset_src) == (CONFIGURED_US, OffsetSource.CONFIG)


def test_beacon_sound_velocity_wins_over_the_local_one() -> None:
    """svs in the telemetry is the sound velocity the range uses."""
    unit = _unit(_Log(), auto_calibrate=False)
    unit.on_telemetry('101', _telemetry(seeded=False, svs=1480.0))
    report = unit.on_delta(CONFIGURED_US + 1e6, now=10.0)
    assert report.sound_velocity_src is SoundVelocitySource.BEACON
    assert report.range_m == pytest.approx(1480.0, abs=0.1)


def test_delta_without_telemetry_and_out_of_band_ranges_give_no_report_and_say_why() -> None:
    """No telemetry before a delta, or a range out of the band: None, a logged reason, and the telemetry is used up."""
    log = _Log()
    unit = _unit(log, auto_calibrate=False)
    assert unit.on_delta(DELTA_US, now=10.0) is None
    assert log.warned('no preceding telemetry')
    unit.on_telemetry('101', _telemetry(seeded=False))
    assert unit.on_delta(CONFIGURED_US - 1000.0, now=11.0) is None
    assert log.warned('offset is too large')
    assert unit.on_delta(DELTA_US, now=12.0) is None
    assert log.warned('no preceding telemetry')
    capped_log = _Log()
    capped = _unit(capped_log, auto_calibrate=False, max_range_m=100.0)
    capped.on_telemetry('101', _telemetry(seeded=False))
    assert capped.on_delta(DELTA_US, now=10.0) is None
    assert capped_log.warned('above owtt.max_range_m')


def test_report_carries_the_unit_and_becomes_the_beacons_contact() -> None:
    """The report names this unit and its position; the contact is the beacon's entry."""
    unit = _unit(_Log(), auto_calibrate=False)
    unit.on_telemetry('101', _telemetry())
    report = unit.on_delta(DELTA_US, now=42.0)
    assert (report.surface_unit, report.beacon, report.beacon_modem_id, report.stamp) == (
        'stick_2', 'lolo', '101', 42.0)
    assert (report.unit_lat, report.unit_lon) == HERE
    assert set(report.telemetry['position']) == {'lat', 'lon'}
    assert unit.contacts['lolo']['range_m'] == report.range_m


def test_telemetry_from_another_modem_or_corrupt_is_dropped() -> None:
    """Only the beacon's modem is heard, and a frame that fails its CRC is no telemetry."""
    log = _Log()
    unit = _unit(log)
    assert unit.on_telemetry('055', _telemetry()) is None
    assert unit.on_telemetry('101', b'\x01\x02\x03\x04') is None
    assert log.warned('CRC-8 / DCCL decode failed')
    assert unit.on_delta(DELTA_US, now=10.0) is None
    assert log.warned('no preceding telemetry')


def test_commander_transmits_each_request_and_relays_one_ack() -> None:
    """Valid requests become frames to the beacon; its OK closes the request, and a repeat is ignored."""
    unit = _unit(_Log())
    assert unit.on_command_request(BeaconCommandRequest('NOPE', 'z')) is None
    enough = unit.on_command_request(BeaconCommandRequest('ENOUGH', 'e1'))
    assert (enough.code, enough.dest, enough.sender, enough.seq) == (CommandCode.ENOUGH, 101, 67, 1)
    ack = unit.on_beacon_ok('101', now=5.0)
    assert (ack.command, ack.request_id, ack.unit, ack.beacon_modem_id, ack.stamp) == (
        'ENOUGH', 'e1', 'stick_2', '101', 5.0)
    assert unit.on_command_request(BeaconCommandRequest('ENOUGH', 'e1')) is None
    assert unit.on_beacon_ok('101', now=6.0) is None
    abort = unit.on_command_request(BeaconCommandRequest('ABORT', 'a1'))
    assert (abort.code, abort.seq, abort.confirm) == (CommandCode.ABORT, 2, 0)


def test_listener_relays_but_does_not_transmit() -> None:
    """A unit that is not the commander remembers the request and relays the OK, sending nothing."""
    unit = _unit(_Log(), is_commander=False)
    assert unit.on_command_request(BeaconCommandRequest('START', 'r1')) is None
    assert unit.on_beacon_ok('101', now=1.0).request_id == 'r1'


def test_commander_without_a_beacon_modem_says_why() -> None:
    """No beacon modem id: nothing to address, and an error says so."""
    log = _Log()
    unit = _unit(log, beacon_modem_id='', agents_by_modem={})
    assert unit.on_command_request(BeaconCommandRequest('START', 'r1')) is None
    assert any(level == 'error' and 'Not transmitting START' in message for level, message in log.lines)
