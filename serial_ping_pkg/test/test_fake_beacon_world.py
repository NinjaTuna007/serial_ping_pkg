"""FakeBeaconWorld: the fake publisher's beacon lifecycle and reports, on a clock the test sets."""

import random

import pytest

from serial_ping_pkg.owtt_beacon.fake_beacon_world import FakeBeaconWorld
from serial_ping_pkg.owtt_beacon.fake_mqtt_publisher import parse_args

T0 = 1000.0


def _world(*argv: str, seed: int = 1) -> FakeBeaconWorld:
    return FakeBeaconWorld(parse_args(list(argv)), random.Random(seed), T0)


def test_silent_until_start_then_seeds_for_the_window() -> None:
    """No reports before START; position in telemetry for seed-seconds, then dropped once."""
    world = _world('--seed-seconds', '3', '--num-units', '3')
    assert world.buoy_names == ['buoy_1', 'buoy_2', 'buoy_3']
    assert world.step(T0) is None
    assert world.on_command('WIGGLE', T0) is False
    assert world.on_command('START', T0 + 1.0) is True
    epochs = [world.step(T0 + 1.0 + k) for k in range(5)]
    assert [len(epoch.reports) for epoch in epochs] == [3] * 5
    assert [epoch.seeding for epoch in epochs] == [True, True, True, False, False]
    # The time gate runs out between broadcasts, so no epoch is the one that ended it.
    assert not any(epoch.seeding_ended for epoch in epochs)
    assert all('position' in report.telemetry for report in epochs[0].reports)
    assert all('position' not in report.telemetry for report in epochs[3].reports)


def test_seed_count_ends_on_the_last_seeded_report() -> None:
    """With only a report count, the last seeded epoch says seeding ended."""
    world = _world('--autostart', '--seed-seconds', '0', '--seed-count', '2')
    epochs = [world.step(T0 + k) for k in range(3)]
    assert [epoch.seeding for epoch in epochs] == [True, True, False]
    assert [epoch.seeding_ended for epoch in epochs] == [False, True, False]


def test_stop_silences_and_a_restart_measures_speed_afresh() -> None:
    """STOP gives None; the first broadcast after a restart has speed 0, the next the circle's speed."""
    world = _world('--autostart', '--seed-seconds', '0')
    assert world.broadcasting
    world.step(T0)
    assert world.step(T0 + 1.0).speed_mps == pytest.approx(1.88, abs=0.01)
    assert world.on_command('STOP', T0 + 1.5) is True
    assert world.step(T0 + 2.0) is None
    assert world.on_command('START', T0 + 2.5) is True
    assert world.on_command('START', T0 + 2.6) is False
    assert world.step(T0 + 3.0).speed_mps == 0.0
    assert world.step(T0 + 4.0).speed_mps == pytest.approx(1.88, abs=0.01)


def test_one_seed_gives_one_run() -> None:
    """The world draws all noise from its own Random: same seed, same reports."""
    first, second = _world('--autostart', seed=5), _world('--autostart', seed=5)
    for k in range(3):
        a, b = first.step(T0 + k), second.step(T0 + k)
        assert [r.to_json() for r in a.reports] == [r.to_json() for r in b.reports]
