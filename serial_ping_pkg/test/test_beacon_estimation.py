"""Pure tests for the beacon estimation: multilateration, MirrorTracker, RangeOnlyEkf, BeaconLocator."""

import math

import pytest

from serial_ping_pkg.common.geo import enu_from_latlon, geodesic_m, offset_latlon
from serial_ping_pkg.common.offset_calibration import OffsetSource
from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport, SoundVelocitySource
from serial_ping_pkg.owtt_beacon.beacon_locator import BeaconFix, BeaconLocator, InferenceConfig, glide_fix
from serial_ping_pkg.owtt_beacon.mirror_tracker import MirrorTracker
from serial_ping_pkg.owtt_beacon.multilateration import (
    FirstFixSide,
    circle_intersections,
    multilaterate,
    pair_solutions,
    refine,
)
from serial_ping_pkg.owtt_beacon.range_only_ekf import RangeOnlyEkf

from recording_logger import RecordingLogger

ORIGIN = (58.8, 17.6)


def _at(east_m: float, north_m: float) -> tuple[float, float]:
    """(lat, lon) of a point east/north of ORIGIN."""
    return offset_latlon(*ORIGIN, east_m, north_m)


# ----------------------------------------------------------- multilateration

def test_circle_intersections_two_points() -> None:
    """Two overlapping circles intersect in two mirrored points."""
    pts = circle_intersections((0.0, 0.0), 5.0, (8.0, 0.0), 5.0)
    xs = sorted((round(x, 6), round(y, 6)) for x, y in pts)
    assert xs == [(4.0, -3.0), (4.0, 3.0)]


def test_circle_intersections_non_intersecting_fallback() -> None:
    """Disjoint circles fall back to the radical foot, duplicated."""
    pts = circle_intersections((0.0, 0.0), 1.0, (10.0, 0.0), 1.0)
    assert pts == [(5.0, 0.0), (5.0, 0.0)]


def test_circle_intersections_concentric_empty() -> None:
    """Concentric circles return no intersection points."""
    assert circle_intersections((0.0, 0.0), 5.0, (0.0, 0.0), 3.0) == []


def test_multilaterate_recovers_known_point() -> None:
    """Noise-free ranges to 3 anchors recover the true point."""
    anchors = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)]
    true = (3.0, 4.0)
    ranges = [math.hypot(a[0] - true[0], a[1] - true[1]) for a in anchors]
    x, y = multilaterate(anchors, ranges, init=(0.0, 0.0))
    assert x == pytest.approx(3.0, abs=1e-3)
    assert y == pytest.approx(4.0, abs=1e-3)


def test_refine_keeps_the_seed_when_the_circles_just_miss() -> None:
    """Two receivers 700 m apart, ranges summing to 698.7 m: the radical foot stands.

    On the baseline both Jacobian rows are parallel, and Gauss-Newton used to
    step 8,600 km across it.
    """
    anchors, ranges = [(-350.0, 0.0), (350.0, 0.0)], [382.4, 316.3]
    seeds = pair_solutions(anchors, ranges, *ORIGIN)
    lat, lon = refine(anchors, ranges, seeds[0], *ORIGIN)
    east, north = enu_from_latlon(*ORIGIN, lat, lon)
    assert math.hypot(east - 32.99, north) < 1.0
    for (ae, an), r in zip(anchors, ranges):
        assert abs(math.hypot(east - ae, north - an) - r) < 1.0


# -------------------------------------------------------------- MirrorTracker

def test_tracker_keeps_the_still_beacon_and_drops_the_jumping_mirror() -> None:
    """The mirror jumps 300 m each epoch; the still beacon wins even when listed second."""
    beacon = _at(100.0, 100.0)
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for epoch in range(8):
        ghost = _at(100.0 + (300.0 if epoch % 2 else -300.0), 100.0)
        primary, mirror = tracker.track([ghost, beacon], now=float(epoch), reported=None, receiver_count=2)
    assert geodesic_m(*primary, *beacon) < 1.0
    assert mirror is not None and geodesic_m(*mirror, *beacon) > 100.0


def test_tracker_takes_the_branch_nearest_a_reported_gps_at_once() -> None:
    """One reported position decides the branch on the first epoch."""
    beacon, ghost = _at(0.0, 50.0), _at(0.0, -50.0)
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    primary, mirror = tracker.track([ghost, beacon], now=0.0, reported=_at(1.0, 49.0), receiver_count=2)
    assert primary == beacon and mirror == ghost


def test_tracker_moves_a_branch_no_faster_than_the_speed_budget() -> None:
    """A candidate 100 m away after 1 s moves the branch 2 m; a jump that fast is not motion.

    The velocity is what feasible candidate motion said before: 1 m/s east.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    tracker.track([_at(0.0, 0.0)], now=0.0, reported=None, receiver_count=3)
    start = _at(1.0, 0.0)
    tracker.track([start], now=1.0, reported=None, receiver_count=3)
    primary, mirror = tracker.track([_at(101.0, 0.0)], now=2.0, reported=None, receiver_count=3)
    assert geodesic_m(*primary, *start) == pytest.approx(2.0, abs=1e-6)
    assert mirror is None
    v_east, v_north = tracker.primary_velocity()
    assert v_east == pytest.approx(1.0, abs=1e-6) and v_north == pytest.approx(0.0, abs=1e-6)


def test_tracker_merges_branches_that_converge_and_resets() -> None:
    """Branches closer than the merge distance become one; reset forgets them."""
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    tracker.track([_at(0.0, 0.0), _at(1.0, 0.0)], now=0.0, reported=None, receiver_count=2)
    _, mirror = tracker.track([_at(0.0, 0.0), _at(1.0, 0.0)], now=1.0, reported=None, receiver_count=2)
    assert mirror is None
    tracker.reset()
    assert tracker.primary_velocity() == (0.0, 0.0)


def test_tracker_keeps_the_continuation_after_a_jump_just_over_budget() -> None:
    """A track known from single candidates keeps its branch when its mirror appears.

    The beacon moves 1 m/s east, 50 m north of a still baseline on the east
    axis, so its mirror (50 m south) moves just as smoothly. The epoch the
    mirror appears, the beacon's candidate jumps 2.5 m: just over the 2 m
    budget, which used to leave the true branch behind the new mirror for good.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for k in range(10):
        tracker.track([_at(float(k), 50.0)], now=float(k), reported=None, receiver_count=3)
    for k in range(10, 26):
        east = float(k) + (1.5 if k == 10 else 0.0)
        beacon, mirror = _at(east, 50.0), _at(east, -50.0)
        primary, other = tracker.track([mirror, beacon], now=float(k), reported=None, receiver_count=2)
        assert geodesic_m(*primary, *beacon) < 5.0, f'epoch {k}: primary is the mirror'
        assert other is not None and geodesic_m(*other, *mirror) < 5.0


def test_tracker_velocity_is_the_beacons_while_a_branch_catches_up() -> None:
    """After a jump the branch must take steps at the full budget; its velocity must not.

    Candidates move 1 m/s east, then sit 10 m further north from one epoch
    on (a re-anchored fix) and keep moving 1 m/s east. The branch needs
    several clamped 2 m steps to catch up. From two epochs after the jump its
    velocity is the candidates' 1 m/s east, not the 2 m/s cap toward them,
    and it has caught up within 8 epochs.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for k in range(10):
        tracker.track([_at(float(k), 0.0)], now=float(k), reported=None, receiver_count=3)
    for k in range(10, 22):
        cand = _at(float(k), 10.0)
        primary, _ = tracker.track([cand], now=float(k), reported=None, receiver_count=3)
        if k >= 12:
            v_east, v_north = tracker.primary_velocity()
            assert math.hypot(v_east - 1.0, v_north) < 0.2, f'epoch {k}: velocity ({v_east:.2f}, {v_north:.2f})'
        if k >= 18:
            assert geodesic_m(*primary, *cand) < 0.5, f'epoch {k}: {geodesic_m(*primary, *cand):.1f} m behind'


def test_one_candidate_epoch_does_not_drag_the_far_branch() -> None:
    """A lone candidate updates the nearer branch only; the mirror branch is not pulled across.

    Beacon and mirror both move 1 m/s east, 15 m either side of the
    baseline. One epoch has a single candidate (the beacon's); on the next,
    the mirror branch must sit on the mirror candidate, not 2 m short of it
    after being dragged toward the beacon.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for k in range(6):
        tracker.track([_at(float(k), 15.0), _at(float(k), -15.0)], now=float(k), reported=None, receiver_count=2)
    tracker.track([_at(6.0, 15.0)], now=6.0, reported=None, receiver_count=3)
    primary, mirror = tracker.track([_at(7.0, 15.0), _at(7.0, -15.0)], now=7.0, reported=None, receiver_count=2)
    assert geodesic_m(*primary, *_at(7.0, 15.0)) < 0.1
    assert geodesic_m(*mirror, *_at(7.0, -15.0)) < 0.1, f'{geodesic_m(*mirror, *_at(7.0, -15.0)):.2f} m off'


def test_lone_candidates_make_the_updated_branch_primary_over_a_cheaper_mirror() -> None:
    """The mirror starts cheaper; single candidates on the true track hand primary over.

    First fix: north is preferred but the beacon is the south candidate, so
    the mirror leads. Then three single-candidate epochs on the beacon's
    track: by the second, the primary is the branch that took them, and it
    follows the candidate.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    primary, _ = tracker.track([_at(0.0, -15.0), _at(0.0, 15.0)], now=0.0, reported=None, receiver_count=2)
    assert geodesic_m(*primary, *_at(0.0, 15.0)) < 1e-6        # the mirror leads at first
    for k in (1, 2, 3):
        cand = _at(float(k), -15.0)
        primary, mirror = tracker.track([cand], now=float(k), reported=None, receiver_count=3)
        assert mirror is None
        if k >= 2:
            assert geodesic_m(*primary, *cand) < 0.1, f'epoch {k}: primary {geodesic_m(*primary, *cand):.1f} m off'


def test_mirror_branch_is_retired_by_a_three_receiver_stretch() -> None:
    """Two receivers, then a stretch of single candidates, then two again.

    During the stretch no mirror is returned, and after three single-candidate
    epochs the mirror branch is gone (it would otherwise sit frozen where the
    stretch began; the tracker's branch list is read directly, as no output
    shows a branch that is not returned). When two candidates come back, the
    mirror is a fresh branch on the mirror candidate and the beacon stays primary.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for k in range(5):
        tracker.track([_at(float(k), 15.0), _at(float(k), -15.0)], now=float(k), reported=None, receiver_count=2)
    for k in range(5, 11):
        primary, mirror = tracker.track([_at(float(k), 15.0)], now=float(k), reported=None, receiver_count=3)
        assert mirror is None
        assert len(tracker._hyps) == (2 if k < 7 else 1), f'epoch {k}: {len(tracker._hyps)} branches'
    beacon, ghost = _at(11.0, 15.0), _at(11.0, -15.0)
    primary, mirror = tracker.track([ghost, beacon], now=11.0, reported=None, receiver_count=2)
    assert geodesic_m(*primary, *beacon) < 0.1
    assert mirror is not None and geodesic_m(*mirror, *ghost) < 0.1


def test_just_miss_singles_from_two_receivers_settle_nothing() -> None:
    """A radical foot from two receivers is still ambiguous: no strike, no anchor.

    Two branches, then three single candidates from two receivers whose
    circles just miss (the beacon's side): neither branch is retired, and
    neither is marked unambiguous (the branch list is read directly; nothing
    in the output shows it).
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for k in range(3):
        tracker.track([_at(float(k), 15.0), _at(float(k), -15.0)], now=float(k), reported=None, receiver_count=2)
    for k in range(3, 6):
        tracker.track([_at(float(k), 15.0)], now=float(k), reported=None, receiver_count=2)
        assert len(tracker._hyps) == 2, f'epoch {k}: a branch was retired'
        assert not any(h.unambiguous for h in tracker._hyps), f'epoch {k}: marked unambiguous'


def test_mirror_after_just_miss_singles_is_not_spawned_as_settled() -> None:
    """One branch built only from two-receiver singles anchors nothing.

    When two candidates appear, the new mirror branch starts one cost unit
    behind, not a reported-GPS penalty behind: nothing proved there was no mirror.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for k in range(4):
        tracker.track([_at(float(k), 15.0)], now=float(k), reported=None, receiver_count=2)
    tracker.track([_at(4.0, 15.0), _at(4.0, -15.0)], now=4.0, reported=None, receiver_count=2)
    costs = sorted(h.cost for h in tracker._hyps)
    assert len(costs) == 2
    assert costs[1] - costs[0] < 100.0, f'mirror spawned {costs[1] - costs[0]:.0f} behind'


def test_pairing_that_needs_a_jump_is_refused() -> None:
    """Two still branches 6 m apart; the cheaper total pairing needs a 4.3 m move in 2 s.

    The budget is 2 m/s, 4 m in 2 s. The pairing whose moves are 3.9 m each
    is taken, though its total (7.8 m) is larger than the swap's (7.3 m), so
    both branches land on their candidates; the swap would leave one 0.3 m short.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    tracker.track([_at(0.0, 0.0), _at(6.0, 0.0)], now=0.0, reported=None, receiver_count=2)
    # 3.9 / 3.0 m and 4.3 / 3.9 m from the branches at (0, 0) / (6, 0).
    cand_a, cand_b = _at(3.518, 1.684), _at(3.273, -2.789)
    primary, mirror = tracker.track([cand_a, cand_b], now=2.0, reported=None, receiver_count=2)
    assert mirror is not None
    got = sorted([primary, mirror])
    want = sorted([cand_a, cand_b])
    assert all(geodesic_m(*g, *w) < 0.05 for g, w in zip(got, want)), 'branches swapped candidates'


def test_lost_branch_does_not_pull_the_leader_onto_the_far_candidate() -> None:
    """Both pairings jump, and the swapped total is the smaller one; the leader stays.

    Budget over 2 s is 4 m. The leader at the origin is 7 m from one candidate
    and 50 m from the other, so it can reach neither. The other branch sits
    where the swapped distances add up to less, which used to walk the leader
    onto the far candidate.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.WEST)
    leader, lost = _at(0.0, 0.0), _at(28.0, -150.0)
    tracker.track([leader, lost], now=0.0, reported=None, receiver_count=2)
    near, far = _at(7.0, 0.0), _at(0.0, 50.0)
    primary, _ = tracker.track([near, far], now=2.0, reported=None, receiver_count=2)
    # A budget step toward the near candidate, not toward the far one.
    assert geodesic_m(*primary, *near) < 4.0
    assert geodesic_m(*primary, *far) > 40.0


def test_a_small_cost_edge_does_not_swap_the_primary() -> None:
    """Both branches track; one epoch the mirror fits a few metres better and stays the mirror.

    Nothing has anchored the side, so the costs are level. A 3 m miss on the
    primary is ordinary range noise, not a reason to swap to the other side.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    for k in range(15):
        tracker.track([_at(float(k), -30.0), _at(float(k), 30.0)], now=float(k),
                      reported=None, receiver_count=2)
    primary, mirror = tracker.track(
        [_at(15.0, -30.0), _at(15.0, 33.0)], now=15.0, reported=None, receiver_count=2)
    assert geodesic_m(*primary, *_at(15.0, 33.0)) < 5.0
    assert mirror is not None and geodesic_m(*mirror, *_at(15.0, -30.0)) < 5.0


def test_a_settled_miss_hands_primary_to_the_branch_that_took_it() -> None:
    """A single three-receiver fix 4 m from the primary takes over, though 4 m squared is under the hold.

    The branches sit 4 m apart, so the miss costs 16. That charge is what makes
    the branch on the fix the primary; the hold does not put the one that missed back.
    """
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide.NORTH)
    primary, _ = tracker.track([_at(0.0, -2.0), _at(0.0, 2.0)], now=0.0, reported=None, receiver_count=2)
    assert geodesic_m(*primary, *_at(0.0, 2.0)) < 1e-6
    cand = _at(0.0, -2.0)
    primary, mirror = tracker.track([cand], now=1.0, reported=None, receiver_count=3)
    assert mirror is None
    assert geodesic_m(*primary, *cand) < 0.1


@pytest.mark.parametrize('side, expected_north', [('north', 50.0), ('south', -50.0)])
def test_first_two_candidate_fix_after_reset_takes_the_configured_side(side: str, expected_north: float) -> None:
    """With no history, the configured side leads, whatever order the candidates come in."""
    tracker = MirrorTracker(max_speed_mps=2.0, first_fix_side=FirstFixSide(side))
    tracker.track([_at(0.0, 0.0)], now=0.0, reported=None, receiver_count=3)
    tracker.reset()
    primary, mirror = tracker.track([_at(0.0, -50.0), _at(0.0, 50.0)], now=1.0, reported=None, receiver_count=2)
    assert geodesic_m(*primary, *_at(0.0, expected_north)) < 1e-6
    assert geodesic_m(*mirror, *_at(0.0, -expected_north)) < 1e-6


# --------------------------------------------------------------- RangeOnlyEkf

def _ekf() -> RangeOnlyEkf:
    return RangeOnlyEkf(range_std_m=1.0, init_pos_std_m=20.0, init_vel_std_mps=1.0,
                        process_accel_std_mps2=0.1, max_speed_mps=2.0, max_dt_s=10.0)


def test_ekf_step_before_start_raises() -> None:
    """There is nothing to predict from until it is started."""
    ekf = _ekf()
    assert not ekf.started
    with pytest.raises(RuntimeError):
        ekf.step(_at(0.0, 0.0), 10.0, now=0.0)


def test_ekf_converges_on_a_still_beacon_from_a_circling_receiver() -> None:
    """Started 15 m off, exact ranges from a receiver circling it pull it in to under 1 m."""
    beacon = _at(0.0, 0.0)
    ekf = _ekf()
    ekf.start(_at(10.0, -11.0), now=0.0)
    for k in range(1, 61):
        angle = 2.0 * math.pi * k / 20.0
        receiver = _at(80.0 * math.cos(angle), 80.0 * math.sin(angle))
        lat, lon, v_east, v_north = ekf.step(receiver, geodesic_m(*receiver, *beacon), now=float(k))
        assert math.hypot(v_east, v_north) <= 2.0 + 1e-9
    assert geodesic_m(lat, lon, *beacon) < 1.0


def test_ekf_snap_to_starts_it_and_reset_stops_it() -> None:
    """A multi-receiver fix starts the filter there; reset forgets it."""
    ekf = _ekf()
    ekf.snap_to(_at(5.0, 5.0), now=0.0)
    assert ekf.started
    lat, lon, _, _ = ekf.step(_at(5.0, 105.0), 100.0, now=1.0)
    assert geodesic_m(lat, lon, *_at(5.0, 5.0)) < 1.0
    ekf.reset()
    assert not ekf.started


# -------------------------------------------------------------- BeaconLocator

def _report(unit: str, unit_at: tuple[float, float], range_m: float, stamp: float,
            telemetry: dict | None = None) -> RangeReport:
    return RangeReport(
        surface_unit=unit, beacon='lolo', beacon_modem_id='007', stamp=stamp,
        unit_lat=unit_at[0], unit_lon=unit_at[1], range_m=range_m, delta_us=1.0, offset_us=1.0,
        offset_src=OffsetSource.CONFIG, sound_velocity=1500.0,
        sound_velocity_src=SoundVelocitySource.LOCAL, telemetry=telemetry or {})


def _locator(log: RecordingLogger, **overrides: object) -> BeaconLocator:
    """A locator on the node defaults, but the EKF tuning of ``_ekf`` and a 5 s skew limit."""
    config = dict(
        range_std_m=1.0, single_init_pos_std_m=20.0, process_accel_std_mps2=0.1, max_clock_skew_s=5.0)
    config.update(overrides)
    return BeaconLocator(InferenceConfig(**config), logger=log)


def test_locator_triangulates_three_receivers_through_the_beacon_depth() -> None:
    """Slant ranges to a beacon 20 m down give its position, unique with three receivers."""
    beacon = _at(60.0, 40.0)
    locator = _locator(RecordingLogger())
    for unit, east, north in (('a', 0.0, 0.0), ('b', 200.0, 0.0), ('c', 0.0, 200.0)):
        unit_at = _at(east, north)
        slant = math.hypot(geodesic_m(*unit_at, *beacon), 20.0)
        locator.add_report(_report(unit, unit_at, slant, 100.0, {'depth': 20.0}), recv_time=100.2)
    fix = locator.estimate(now=101.0)
    assert fix is not None and fix.mirror is None and len(fix.used) == 3
    assert geodesic_m(*fix.latlon, *beacon) < 0.05
    assert fix.epoch == 100.0


def test_locator_falls_back_to_the_ekf_with_one_receiver() -> None:
    """One receiver and a configured start give a fix from the range-only EKF."""
    log = RecordingLogger()
    locator = _locator(log, initial_lat=ORIGIN[0], initial_lon=ORIGIN[1])
    locator.add_report(_report('a', _at(50.0, 0.0), 50.0, 100.0), recv_time=100.1)
    fix = locator.estimate(now=100.5)
    assert fix is not None and fix.mirror is None and [r.surface_unit for r in fix.used] == ['a']
    assert any('Range-only filter initialised' in line for line in log.messages())


def test_locator_without_a_start_position_has_no_single_receiver_fix() -> None:
    """One receiver, nothing to start from: no fix, and it says why."""
    log = RecordingLogger()
    locator = _locator(log)
    locator.add_report(_report('a', _at(50.0, 0.0), 50.0, 100.0), recv_time=100.1)
    assert locator.estimate(now=100.5) is None
    assert any('no known initial position' in line for line in log.messages())


def test_locator_drops_stale_reports_and_reset_forgets_everything() -> None:
    """A report older than the freshness window is not located; reset clears the store."""
    locator = _locator(RecordingLogger())
    locator.add_report(_report('a', _at(0.0, 0.0), 10.0, 100.0), recv_time=100.0)
    assert len(locator.located(now=105.0)) == 1
    assert locator.located(now=111.0) == []
    locator.reset()
    assert locator.located(now=100.0) == []


def _single_receiver_steps(updates_per_range: int) -> list[tuple[float, float]]:
    """Fixes from two ranges to one receiver, each held fresh for ``updates_per_range`` estimates."""
    locator = _locator(RecordingLogger(), initial_lat=ORIGIN[0], initial_lon=ORIGIN[1])
    fixes = []
    for stamp, unit_at, range_m in ((100.0, _at(50.0, 0.0), 49.0), (104.0, _at(0.0, 50.0), 51.0)):
        locator.add_report(_report('a', unit_at, range_m, stamp), recv_time=stamp + 0.1)
        for k in range(updates_per_range):
            fix = locator.estimate(now=stamp + 0.5 + k)
            fixes.append((fix.latlon, fix.velocity, fix.epoch))
    return fixes[updates_per_range - 1::updates_per_range]


def test_one_range_held_fresh_is_one_ekf_update() -> None:
    """Estimating five times while one range stays fresh equals estimating once.

    The second range then lands on the same state and covariance either way,
    so its fix matches too: the first range was not counted five times.
    """
    assert _single_receiver_steps(5) == _single_receiver_steps(1)


def test_two_receiver_fix_held_fresh_is_one_tracker_update() -> None:
    """The tracker sees each pair of ranges once, however often the locator is asked."""
    beacon = _at(60.0, 40.0)

    def run(updates: int) -> list[tuple[float, float]]:
        locator = _locator(RecordingLogger())
        fixes = []
        for epoch in range(4):
            stamp = 100.0 + 4.0 * epoch
            for unit, east, north in (('a', 0.0, 0.0), ('b', 200.0, 10.0 * epoch)):
                unit_at = _at(east, north)
                locator.add_report(_report(unit, unit_at, geodesic_m(*unit_at, *beacon), stamp), stamp + 0.1)
            for k in range(updates):
                fix = locator.estimate(now=stamp + 0.5 + k)
            fixes.append((fix.latlon, fix.mirror, fix.velocity))
        return fixes

    assert run(4) == run(1)


def test_mirror_is_not_taken_when_a_receiver_drops() -> None:
    """Three still receivers, then one stops: the two-receiver fixes stay on the beacon.

    The beacon moves ~0.8 m/s, 3 m deep, with 0.5 m range noise. The third
    receiver's last range stays fresh until it times out, as in the field.
    The receivers do not move, so the mirror moves as smoothly as the beacon.
    """
    import random

    noise = random.Random(20261129)
    receivers = {'a': _at(0.0, 0.0), 'b': _at(400.0, 0.0), 'c': _at(150.0, 350.0)}
    locator = _locator(RecordingLogger(), freshness_window_s=10.0)
    for epoch in range(25):
        stamp = 1000.0 + 2.0 * epoch
        beacon = _at(150.0 + 1.4 * epoch, 120.0 + 0.8 * epoch)
        for unit in ('a', 'b', 'c') if epoch < 10 else ('a', 'b'):
            slant = math.hypot(geodesic_m(*receivers[unit], *beacon), 3.0) + noise.gauss(0.0, 0.5)
            locator.add_report(_report(unit, receivers[unit], slant, stamp, {'depth': 3.0}), stamp + 0.2)
        fix = locator.estimate(now=stamp + 0.5)
        assert fix is not None
        assert geodesic_m(*fix.latlon, *beacon) < 5.0, f'epoch {epoch}: {geodesic_m(*fix.latlon, *beacon):.0f} m off'


def test_fix_carries_the_beacon_depth_it_used() -> None:
    """depth_m is the newest telemetry depth, else assumed_depth_m: what the altitude is published from."""
    beacon = _at(60.0, 40.0)
    for telemetry, assumed, depth in (({'depth': 12.5}, 0.0, 12.5), ({}, 4.0, 4.0), ({}, 0.0, 0.0)):
        locator = _locator(RecordingLogger(), assumed_depth_m=assumed)
        for unit, unit_at in (('a', _at(0.0, 0.0)), ('b', _at(200.0, 0.0))):
            slant = math.hypot(geodesic_m(*unit_at, *beacon), depth)
            locator.add_report(_report(unit, unit_at, slant, 100.0, telemetry), 100.1)
        assert locator.estimate(now=100.5).depth_m == depth


def test_measurement_time_trusts_the_stamp_only_within_the_skew() -> None:
    """The unit's stamp is the measurement time unless it is too far from arrival or turned off."""
    locator = _locator(RecordingLogger())
    report = _report('a', _at(0.0, 0.0), 10.0, 100.0)
    assert locator.measurement_time(report, 102.0) == 100.0
    assert locator.measurement_time(report, 110.0) == 110.0
    arrival_only = _locator(RecordingLogger(), use_report_stamp=False)
    assert arrival_only.measurement_time(report, 102.0) == 102.0


def test_first_fix_side_reads_the_parameter_word() -> None:
    """The enum's values are the inference.first_fix_prefer words; a misspelt one fails."""
    assert [side.value for side in FirstFixSide] == ['north', 'south', 'east', 'west']
    with pytest.raises(ValueError):
        FirstFixSide('up')


def test_enu_helper_sanity() -> None:
    """_at places points where enu_from_latlon says they are (guards the fixtures above)."""
    east, north = enu_from_latlon(*ORIGIN, *_at(12.0, -7.0))
    assert east == pytest.approx(12.0, abs=1e-6) and north == pytest.approx(-7.0, abs=1e-6)


# ------------------------------------------------------------------ glide_fix

def _fix(velocity: tuple[float, float], epoch: float = 100.0) -> BeaconFix:
    return BeaconFix(latlon=(59.0, 18.0), mirror=None, velocity=velocity, epoch=epoch, used=[], depth_m=0.0)


def test_glide_fix_moves_along_the_velocity() -> None:
    """1 m/s north for 5 s is 5 m north of the fix."""
    lat, lon = glide_fix(_fix((0.0, 1.0)), 105.0, max_speed_mps=2.0, freshness_window_s=10.0)
    assert geodesic_m(59.0, 18.0, lat, lon) == pytest.approx(5.0, abs=1e-6)


def test_glide_fix_holds_the_speed_to_the_budget() -> None:
    """A 4 m/s velocity over a 2 m/s budget glides 2 m/s: 10 m in 5 s."""
    lat, lon = glide_fix(_fix((4.0, 0.0)), 105.0, max_speed_mps=2.0, freshness_window_s=10.0)
    assert geodesic_m(59.0, 18.0, lat, lon) == pytest.approx(10.0, abs=1e-6)


def test_glide_fix_is_none_once_stale_and_the_fix_before_its_epoch() -> None:
    """Past the freshness window: None. Before the epoch: the fix itself."""
    assert glide_fix(_fix((1.0, 0.0)), 110.5, max_speed_mps=2.0, freshness_window_s=10.0) is None
    assert glide_fix(_fix((1.0, 0.0)), 99.0, max_speed_mps=2.0, freshness_window_s=10.0) == pytest.approx((59.0, 18.0))
