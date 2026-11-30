"""The fake publisher's world: a beacon circling, buoys patrolling, and the range reports they make.

``fake_mqtt_publisher`` owns the clock, MQTT and the log; this class owns
where everything is at a given time and what each buoy would report. It
draws all noise from the ``random.Random`` it is given, so one seed gives one
run. The beacon follows the broadcast lifecycle a real one does: silent until
START (unless it starts broadcasting), seeding its own position for a while
after each START, quiet after STOP.

Not thread-safe: commands arrive on the MQTT thread, so the caller serialises
``on_command`` and ``step``.
"""

import argparse
import math
import random
from dataclasses import dataclass

from serial_ping_pkg.common.geo import offset_latlon
from serial_ping_pkg.common.offset_calibration import OffsetSource
from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport, SoundVelocitySource


@dataclass
class _FakeBeaconState:
    """Whether the fake beacon broadcasts, and how long it keeps seeding its position."""

    broadcasting: bool
    seed_until: float        # s, caller's clock: seed position until then...
    seed_remaining: int      # ...and for at least this many more reports


@dataclass(frozen=True)
class _Buoy:
    """One surface unit: its patrol centre (m, ENU from the scenario centre), axis and phase."""

    name: str
    east_m: float
    north_m: float
    axis_east: float
    axis_north: float
    phase: float


@dataclass(frozen=True)
class _Epoch:
    """One broadcast heard by every buoy: the reports, and what the publisher logs about it."""

    reports: list[RangeReport]
    ranges_m: list[float]           # unrounded, one per report, for the status line
    beacon_lat: float
    beacon_lon: float
    sound_velocity: float
    speed_mps: float
    seeding: bool                   # this epoch's telemetry carries the beacon's position
    seeding_ended: bool             # ...and it was the last one that does
    seed_seconds_left: float


def beacon_enu(phase: float, args: argparse.Namespace) -> tuple[float, float]:
    """Beacon ENU position (m) at trajectory ``phase`` in [0, 2*pi).

    A simple circle of radius ``traj_radius`` centred on the configured offset,
    looping round and round so the beacon (and its estimate) are clearly moving.
    """
    be = args.traj_offset_east + args.traj_radius * math.cos(phase)
    bn = args.traj_offset_north + args.traj_radius * math.sin(phase)
    return be, bn


def estimate_speed(args: argparse.Namespace, samples: int = 720) -> tuple[float, float]:
    """Numerically estimate (mean, max) ground speed (m/s) over one lap."""
    pts = [beacon_enu(2.0 * math.pi * i / samples, args) for i in range(samples + 1)]
    seglens = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(samples)]
    dt = args.loop_period / samples
    perimeter = sum(seglens)
    v_mean = perimeter / max(1e-6, args.loop_period)
    v_max = max(seglens) / max(1e-6, dt)
    return v_mean, v_max


class FakeBeaconWorld:
    """A beacon on a circle and buoys on perpendicular patrols; range reports at any time asked."""

    def __init__(self, args: argparse.Namespace, rng: random.Random, now: float) -> None:
        """Lay out the buoys from the publisher's ``args``; ``now`` starts the seeding clock and the lap."""
        self.args = args
        self.rng = rng
        self.lap_start = now
        n_units = max(1, args.num_units)
        # The buoys are spread along an East-West baseline ~4x the circle radius (so
        # the triangulation geometry is well-conditioned), centred just north of
        # lolo's start (shiftable E/W via buoy_east_shift). buoy_1 is the WEST buoy
        # patrolling E-W; buoy_2 is the EAST buoy patrolling N-S (axis rotates 90 deg
        # per index), with a quarter-lap phase stagger.
        self.baseline_m = args.buoy_baseline if args.buoy_baseline > 0.0 else 4.0 * args.traj_radius
        start_e, start_n = beacon_enu(0.0, args)
        cluster_e, cluster_n = start_e + args.buoy_east_shift, start_n + args.buoy_north_gap
        self._buoys: list[_Buoy] = []
        for i in range(n_units):
            offset_e = (-0.5 * self.baseline_m + self.baseline_m * i / (n_units - 1)) if n_units > 1 else 0.0
            axis = 0.5 * math.pi * i        # 0, 90, 180, 270 deg -> alternating E-W / N-S
            self._buoys.append(_Buoy(
                name=f'buoy_{i + 1}',
                east_m=cluster_e + offset_e,
                north_m=cluster_n,
                axis_east=math.cos(axis),
                axis_north=math.sin(axis),
                phase=0.5 * math.pi * i,
            ))
        # Seeding is (re)armed on each START: position is reported until both
        # seed_until and seed_remaining (report count) have elapsed.
        started = args.autostart or args.ignore_commands
        self._state = _FakeBeaconState(
            broadcasting=started,
            seed_until=(now + args.seed_seconds) if started else 0.0,
            seed_remaining=args.seed_count if started else 0,
        )
        self._last_position: tuple[float, float, float] | None = None   # (east, north, t) for speed

    @property
    def buoy_names(self) -> list[str]:
        """The surface units' names, west to east; the first one acks commands."""
        return [buoy.name for buoy in self._buoys]

    @property
    def broadcasting(self) -> bool:
        """True between a START (or the start, with autostart) and a STOP."""
        return self._state.broadcasting

    def on_command(self, command: str, now: float) -> bool:
        """Apply START or STOP like the beacon would; True when it switched broadcasting on or off.

        Each START re-arms position seeding (the beacon re-announces its GPS,
        then drops position once seeded), even when already broadcasting.
        Any other word is ignored.
        """
        if command not in ('START', 'STOP'):
            return False
        want = command == 'START'
        switched = want != self._state.broadcasting
        self._state.broadcasting = want
        if want:
            self._state.seed_until = now + self.args.seed_seconds
            self._state.seed_remaining = self.args.seed_count
        return switched

    def step(self, now: float) -> _Epoch | None:
        """Every buoy's range report for a broadcast at ``now``, or None while the beacon is silent."""
        args = self.args
        state = self._state
        if not state.broadcasting:
            # A silent spell breaks the speed estimate: the next broadcast starts from 0.
            self._last_position = None
            return None
        phase = 2.0 * math.pi * ((now - self.lap_start) % args.loop_period) / args.loop_period
        be, bn = beacon_enu(phase, args)
        beacon_lat, beacon_lon = offset_latlon(args.center_lat, args.center_lon, be, bn)

        # Beacon's in-situ sound velocity this cycle (jittered, not frozen).
        svs = args.sound_velocity + self.rng.gauss(0.0, args.svs_drift)

        # Ground speed from successive positions (mimics the beacon's S field).
        last = self._last_position
        if last is not None and now > last[2]:
            speed = math.hypot(be - last[0], bn - last[1]) / (now - last[2])
        else:
            speed = 0.0
        self._last_position = (be, bn, now)

        seeding = (now < state.seed_until) or (state.seed_remaining > 0)
        patrol_w = 2.0 * math.pi / max(1e-6, args.buoy_patrol_period)
        reports, ranges_m = [], []
        for buoy in self._buoys:
            # Patrol back and forth along the buoy's (perpendicular) axis, plus
            # a little bob about the moving point.
            s = args.buoy_patrol * math.sin(patrol_w * now + buoy.phase)
            ue = buoy.east_m + s * buoy.axis_east + self.rng.gauss(0.0, args.buoy_jitter)
            un = buoy.north_m + s * buoy.axis_north + self.rng.gauss(0.0, args.buoy_jitter)
            unit_lat, unit_lon = offset_latlon(args.center_lat, args.center_lon, ue, un)

            horizontal = math.hypot(be - ue, bn - un)
            slant = math.hypot(horizontal, args.depth)
            rng = max(0.0, slant + self.rng.gauss(0.0, args.range_noise))

            # Mirror lolo's on-air sentence: depth (D), svs (C), speed (S),
            # bt (B) every report; position (P) only while seeding.
            telemetry = {
                'depth': round(args.depth, 1),
                'svs': round(svs, 1),
                'speed': round(speed, 2),
                'bt': args.bt_text,
            }
            if seeding:
                telemetry['position'] = {'lat': beacon_lat, 'lon': beacon_lon}

            reports.append(RangeReport(
                surface_unit=buoy.name,
                beacon=args.beacon_name,
                beacon_modem_id=args.beacon_modem_id,
                stamp=now,
                unit_lat=unit_lat,
                unit_lon=unit_lon,
                range_m=round(rng, 2),
                delta_us=round(rng / svs * 1e6 + args.offset_us, 1),
                offset_us=args.offset_us,
                # Fake ranges come straight from geometry, i.e. as if the unit
                # had already auto-calibrated its per-pair offset.
                offset_src=OffsetSource.AUTO_LOCKED,
                sound_velocity=round(svs, 1),
                sound_velocity_src=SoundVelocitySource.BEACON,
                telemetry=telemetry,
            ))
            ranges_m.append(rng)

        if state.seed_remaining > 0:
            state.seed_remaining -= 1
        still_seeding = (now < state.seed_until) or (state.seed_remaining > 0)
        return _Epoch(
            reports=reports,
            ranges_m=ranges_m,
            beacon_lat=beacon_lat,
            beacon_lon=beacon_lon,
            sound_velocity=svs,
            speed_mps=speed,
            seeding=seeding,
            seeding_ended=seeding and not still_seeding,
            seed_seconds_left=max(0.0, state.seed_until - now),
        )
