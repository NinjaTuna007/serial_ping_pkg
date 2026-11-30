"""Beacon position from the surface units' range reports. No ROS.

Keeps the latest RangeReport per surface unit. Each estimate takes the fresh
ones and either triangulates (two or more receivers: multilateration, the
mirror tracker for the two-receiver ambiguity) or, with one receiver, runs
the range-only EKF from a known start. Slant ranges are turned into
horizontal ranges with the beacon's depth before any geometry.

Times are seconds on the caller's one clock: ``add_report`` gets the arrival
time, and the report's own ``stamp`` replaces it when the two agree within
``max_clock_skew_s``. Messages go to a ``NodeLogger``.

The module is past 300 lines because BeaconLocator is one class over the
stored reports, the mirror tracker, the EKF and the last fix, and
InferenceConfig is its constructor's input; the geometry, the tracker and the
EKF are their own modules.
"""

import math
from dataclasses import dataclass, field
from operator import attrgetter

from serial_ping_pkg.common.geo import enu_from_latlon, geodesic_m, offset_latlon
from serial_ping_pkg.common.node_logger import NodeLogger
from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport
from serial_ping_pkg.owtt_beacon.mirror_tracker import MirrorTracker
from serial_ping_pkg.owtt_beacon.multilateration import FirstFixSide, pair_solutions, pick_solution, refine
from serial_ping_pkg.owtt_beacon.range_only_ekf import RangeOnlyEkf

# A slant range no longer than the beacon depth means the unit is overhead:
# use this horizontal range instead of a square root of a negative number.
_OVERHEAD_RANGE_M = 0.5
# Two refined fixes closer than this (degrees) are the same fix (>=3 receivers).
_SAME_FIX_DEG = 1e-7


@dataclass
class _HeardReport(RangeReport):
    """A RangeReport as stored, with when it was measured on the caller's clock."""

    meas_time: float = field(kw_only=True)


@dataclass(frozen=True)
class InferenceConfig:
    """The locator's ``inference.*`` parameters; field names are the parameter names.

    Renaming a field renames a public ROS parameter: every launch file that
    sets it has to change too. The defaults are the parameters' defaults: the
    inference node declares each one with its field here as the default.
    """

    freshness_window_s: float = 10.0
    min_units: int = 2
    # Which of two candidates the first fix takes before there is a history.
    first_fix_prefer: FirstFixSide = FirstFixSide.NORTH
    # Beacon depth (m, +down) when telemetry carries none; 0 = horizontal ranges.
    assumed_depth_m: float = 0.0
    # Constant-velocity motion model: resolves the mirror over time, clamps jumps.
    motion_model: bool = True
    max_speed_mps: float = 2.0
    # Lock the branch with the beacon's own GPS (seed broadcasts) when it is there.
    use_reported_position: bool = True
    # Track from one receiver with the range-only EKF when only one reports.
    single_receiver: bool = True
    # Known start for the range-only EKF; 0, 0 = none (reported GPS, else last fix).
    initial_lat: float = 0.0
    initial_lon: float = 0.0
    range_std_m: float = 2.0
    single_init_pos_std_m: float = 50.0
    single_init_vel_std_mps: float = 1.0
    process_accel_std_mps2: float = 0.3
    # Time a range by the unit's stamp, not MQTT arrival, unless the two are
    # further apart than max_clock_skew_s (an unsynced sender clock).
    use_report_stamp: bool = True
    max_clock_skew_s: float = 30.0


@dataclass
class BeaconFix:
    """One estimate: where the beacon is, its mirror if ambiguous, and how it moves."""

    latlon: tuple[float, float]
    mirror: tuple[float, float] | None   # the other two-receiver branch, else None
    velocity: tuple[float, float]        # m/s east, north; (0, 0) when not modelled
    epoch: float                         # s, when the newest range in it was measured
    used: list[RangeReport]              # the reports it was made from
    depth_m: float                       # beacon depth (+down) the slant ranges were flattened with


def glide_fix(
    fix: BeaconFix,
    now_s: float,
    max_speed_mps: float,
    freshness_window_s: float,
) -> tuple[float, float] | None:
    """Where ``fix`` has moved to at ``now_s`` along its velocity: (lat, lon), or None once stale.

    ``now_s`` is on the clock of ``fix.epoch``. Past ``freshness_window_s``
    after the fix it is None, so a lost beacon does not run off as a ghost.
    A ``now_s`` before the epoch gives the fix itself. The velocity is held to
    ``max_speed_mps``: the tracker's can run over it after a jump.
    """
    dt_s = now_s - fix.epoch
    if dt_s > freshness_window_s:
        return None
    dt_s = max(0.0, dt_s)
    v_east, v_north = fix.velocity
    speed = math.hypot(v_east, v_north)
    if speed > max_speed_mps:
        v_east, v_north = v_east * max_speed_mps / speed, v_north * max_speed_mps / speed
    return offset_latlon(*fix.latlon, v_east * dt_s, v_north * dt_s)


class BeaconLocator:
    """Range reports in, beacon fix out; owns the mirror tracker and the range-only EKF."""

    def __init__(self, config: InferenceConfig, logger: NodeLogger) -> None:
        """Build the tracker and the EKF from ``config``."""
        self.config = config
        initial = (config.initial_lat, config.initial_lon)
        # 0, 0 is the documented "no configured start".
        self.initial_latlon = None if initial == (0.0, 0.0) else initial
        self.tracker = MirrorTracker(config.max_speed_mps, config.first_fix_prefer)
        self.ekf = RangeOnlyEkf(
            range_std_m=config.range_std_m,
            init_pos_std_m=config.single_init_pos_std_m,
            init_vel_std_mps=config.single_init_vel_std_mps,
            process_accel_std_mps2=config.process_accel_std_mps2,
            max_speed_mps=config.max_speed_mps,
            max_dt_s=config.freshness_window_s,
        )
        self.logger = logger
        self._reports: dict[str, _HeardReport] = {}
        self._prev_estimate: tuple[float, float] | None = None
        # The fix last made, and the (unit, meas_time) of every report in it.
        self._last_fix: BeaconFix | None = None
        self._last_measurements: frozenset[tuple[str, float]] = frozenset()

    def reset(self) -> None:
        """Forget reports, branches, the EKF and the last fix: the next estimate starts fresh."""
        self._reports.clear()
        self.tracker.reset()
        self.ekf.reset()
        self._prev_estimate = None
        self._last_fix = None
        self._last_measurements = frozenset()

    def add_report(self, report: RangeReport, recv_time: float) -> None:
        """Keep ``report`` as its unit's latest, timed by ``measurement_time``."""
        self._reports[report.surface_unit] = _HeardReport(
            **vars(report), meas_time=self.measurement_time(report, recv_time))

    def measurement_time(self, report: RangeReport, recv: float) -> float:
        """When the range was measured, on the caller's clock.

        The unit's ``stamp`` keeps transport delay out of the timing, unless it
        is more than ``max_clock_skew_s`` from the arrival: then the sender's
        clock is taken as unsynced and the arrival time is used.
        """
        if not self.config.use_report_stamp:
            return recv
        stamp = report.stamp
        if not isinstance(stamp, (int, float)):
            return recv
        skew = recv - float(stamp)      # transport latency (+) plus clock offset
        if -self.config.max_clock_skew_s <= skew <= self.config.max_clock_skew_s:
            return float(stamp)
        self.logger.warning(
            f"Report from '{report.surface_unit}' has stamp {skew:.1f}s from arrival "
            f"(> max_clock_skew_s {self.config.max_clock_skew_s:.0f}s); clock likely "
            "unsynced -- using arrival time.", throttle_duration_sec=10.0)
        return recv

    def located(self, now: float) -> list[RangeReport]:
        """Reports measured within the freshness window that carry the unit's own position.

        Newest measurement first; reports measured at the same time keep the
        order they first arrived in.
        """
        # sorted is stable (also reversed), so equal times keep arrival order.
        return sorted(self._located(now), key=attrgetter('meas_time'), reverse=True)

    def estimate(self, now: float) -> BeaconFix | None:
        """A fix from the reports ``located`` at ``now``, or None when there is none to make."""
        fresh = [r for r in self._located(now) if r.range_m is not None]
        # The caller asks more often than reports arrive, and a report stays
        # fresh for the whole window. Folding the same range into the tracker
        # or the EKF again would count one measurement once per call (at a
        # 1 ms dt), so with nothing new the last fix stands.
        # Only when this many reports could make a fix at all: too few still
        # answer None, as they would without the shortcut.
        measurements = frozenset((r.surface_unit, r.meas_time) for r in fresh)
        if (self._can_estimate(len(fresh)) and self._last_fix is not None
                and measurements <= self._last_measurements):
            return self._last_fix
        fix = self._estimate_from(fresh)
        if fix is not None:
            self._last_fix, self._last_measurements = fix, measurements
        return fix

    def _can_estimate(self, count: int) -> bool:
        """True when ``count`` fresh reports can make a fix: enough to triangulate, or one for the EKF."""
        return count >= self._units_to_triangulate() or (count == 1 and self.config.single_receiver)

    def _units_to_triangulate(self) -> int:
        # Two circles are the least that intersect, whatever min_units says.
        return max(2, self.config.min_units)

    def _estimate_from(self, fresh: list[_HeardReport]) -> BeaconFix | None:
        if not self._can_estimate(len(fresh)):
            self.logger.info(
                f"Need >={self._units_to_triangulate()} fresh surface-unit reports to triangulate; "
                f"have {len(fresh)}.", throttle_duration_sec=5.0)
            return None
        if len(fresh) < self._units_to_triangulate():
            # Too few to triangulate: one receiver tracks through the
            # range-only EKF (known start + vehicle model).
            return self._estimate_single(fresh[0])

        sols = self._triangulate(fresh)
        if not sols:
            return None
        # Epoch of this fix = the freshest range in it, so the filter dt and
        # the smooth extrapolation follow when ranges were taken, not when
        # MQTT delivered them.
        epoch = max(r.meas_time for r in fresh)
        reported = self._reported_position(fresh) if self.config.use_reported_position else None
        if self.config.motion_model:
            primary, mirror = self.tracker.track(sols, epoch, reported, receiver_count=len(fresh))
            velocity = self.tracker.primary_velocity()
        else:
            primary, mirror = self._pick_memoryless(sols, reported)
            velocity = (0.0, 0.0)
        self._prev_estimate = primary
        # Keep the EKF on the multi-receiver fix so a drop to one receiver
        # continues from the right place.
        if self.config.single_receiver:
            self.ekf.snap_to(primary, epoch)
        return BeaconFix(
            latlon=primary,
            mirror=mirror,
            velocity=velocity,
            epoch=epoch,
            used=fresh,
            depth_m=self._beacon_depth(fresh),
        )

    def _located(self, now: float) -> list[_HeardReport]:
        # In arrival order: the receiver pair and candidate order follow it.
        return [r for r in self._reports.values()
                if (now - r.meas_time) <= self.config.freshness_window_s
                and r.unit_lat is not None
                and r.unit_lon is not None]

    def _pick_memoryless(
        self,
        sols: list[tuple[float, float]],
        reported: tuple[float, float] | None,
    ) -> tuple[tuple[float, float], tuple[float, float] | None]:
        # Without a motion model: the branch nearest a reported GPS, else the
        # one nearest the last fix or on the configured side.
        if reported is not None and len(sols) > 1:
            primary = min(sols, key=lambda s: geodesic_m(*s, *reported))
        else:
            primary = pick_solution(sols, self._prev_estimate, self.config.first_fix_prefer)
        mirror = next((s for s in sols if s is not primary), None) if len(sols) > 1 else None
        return primary, mirror

    def _estimate_single(self, report: _HeardReport) -> BeaconFix | None:
        now = report.meas_time
        rng = self._horizontal_range(float(report.range_m), [report])
        if not self.ekf.started:
            start = self._single_start_position(report)
            if start is None:
                self.logger.warning(
                    "Single receiver only and no known initial position (set "
                    "inference.initial_lat/lon, broadcast a seed position, or get one "
                    "multi-receiver fix first); cannot start range-only filter.",
                    throttle_duration_sec=5.0)
                return None
            self.ekf.start(start, now)
            self.logger.info(
                f"Range-only filter initialised at lat={start[0]:.7f}, lon={start[1]:.7f}.")
        lat, lon, v_east, v_north = self.ekf.step(
            (float(report.unit_lat), float(report.unit_lon)), rng, now)
        self._prev_estimate = (lat, lon)
        return BeaconFix(
            latlon=(lat, lon),
            mirror=None,
            velocity=(v_east, v_north),
            epoch=now,
            used=[report],
            depth_m=self._beacon_depth([report]),
        )

    def _single_start_position(self, report: _HeardReport) -> tuple[float, float] | None:
        # The configured start, else the beacon's reported GPS (a seed
        # broadcast), else the last multi-receiver fix.
        if self.initial_latlon is not None:
            return self.initial_latlon
        rep = self._reported_position([report])
        if rep is not None:
            return rep
        return self._prev_estimate

    def _triangulate(self, fresh: list[_HeardReport]) -> list[tuple[float, float]]:
        """Refined candidate fixes: two for two receivers, one for three or more, [] if degenerate."""
        lat0 = sum(r.unit_lat for r in fresh) / len(fresh)
        lon0 = sum(r.unit_lon for r in fresh) / len(fresh)
        anchors = [enu_from_latlon(lat0, lon0, r.unit_lat, r.unit_lon) for r in fresh]
        ranges = [self._horizontal_range(float(r.range_m), fresh) for r in fresh]

        geos = pair_solutions(anchors, ranges, lat0, lon0)
        if not geos:
            self.logger.warning("Surface units report identical positions; cannot triangulate.",
                                throttle_duration_sec=5.0)
            return []

        # Refine each candidate seed over ALL anchors. For >=3 receivers both
        # seeds converge to the same least-squares point, so de-duplicate.
        sols = []
        for seed in geos:
            refined = refine(anchors, ranges, seed, lat0, lon0)
            if not any(abs(refined[0] - s[0]) < _SAME_FIX_DEG and abs(refined[1] - s[1]) < _SAME_FIX_DEG
                       for s in sols):
                sols.append(refined)
        return sols

    def _horizontal_range(self, slant_m: float, fresh: list[_HeardReport]) -> float:
        """Slant range to horizontal with the beacon depth; the units sit at the surface."""
        d = self._beacon_depth(fresh)
        if d <= 0.0:
            return slant_m
        if slant_m <= d:
            self.logger.warning(
                f"Slant range {slant_m:.1f}m <= beacon depth {d:.1f}m; "
                f"clamping horizontal range to {_OVERHEAD_RANGE_M}m.", throttle_duration_sec=10.0)
            return _OVERHEAD_RANGE_M
        return math.sqrt(slant_m * slant_m - d * d)

    def _beacon_depth(self, fresh: list[_HeardReport]) -> float:
        """Beacon depth (m, +down): newest telemetry depth, else the assumed depth."""
        with_depth = [r for r in fresh if r.telemetry.get('depth') is not None]
        if with_depth:
            newest = max(with_depth, key=attrgetter('meas_time'))
            try:
                return max(0.0, float(newest.telemetry['depth']))
            except (TypeError, ValueError):
                pass
        return max(0.0, self.config.assumed_depth_m)

    @staticmethod
    def _reported_position(fresh: list[_HeardReport]) -> tuple[float, float] | None:
        """Newest beacon-reported GPS (lat, lon) from telemetry, or None."""
        with_pos = [r for r in fresh
                    if isinstance(r.telemetry.get('position'), dict)
                    and r.telemetry['position'].get('lat') is not None
                    and r.telemetry['position'].get('lon') is not None]
        if not with_pos:
            return None
        newest = max(with_pos, key=attrgetter('meas_time'))
        p = newest.telemetry['position']
        try:
            return (float(p['lat']), float(p['lon']))
        except (TypeError, ValueError):
            return None
