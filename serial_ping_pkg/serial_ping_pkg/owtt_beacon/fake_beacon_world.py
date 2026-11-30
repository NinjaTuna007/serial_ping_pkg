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

import math
import random
from dataclasses import dataclass

from serial_ping_pkg.common.geo import offset_latlon
from serial_ping_pkg.common.offset_calibration import OffsetSource
from serial_ping_pkg.owtt_beacon.acoustic_sensor import RangeReport, SoundVelocitySource
from serial_ping_pkg.owtt_beacon.agent_map import DEFAULT_BEACON_MODEM_ID, DEFAULT_BEACON_NAME


@dataclass(frozen=True)
class FakeBeaconConfig:
    """The simulated scenario. The fake publisher's options have these names and take these defaults."""

    center_lat: float = 58.82322874  # scenario centre, deg
    center_lon: float = 17.63599778
    traj_radius: float = 30.0  # beacon circle radius, m
    traj_offset_east: float = -90.0  # circle centre from the scenario centre, m
    traj_offset_north: float = -150.0
    loop_period: float = 100.0  # s per lap
    depth: float = 0.0  # beacon depth, m (+down)
    num_units: int = 2  # buoys
    buoy_baseline: float = 0.0  # E-W spread of the buoys, m; 0 = 4x the circle radius
    buoy_north_gap: float = 50.0  # baseline this far north of the beacon's start, m
    buoy_east_shift: float = -30.0  # baseline shifted this far east, m
    buoy_jitter: float = 1.0  # std-dev of each buoy's bob, m
    buoy_patrol: float = 25.0  # patrol amplitude, m
    buoy_patrol_period: float = 90.0  # s per patrol
    range_noise: float = 0.5  # range std-dev, m
    sound_velocity: float = 1481.6  # beacon svs, m/s
    svs_drift: float = 0.5  # svs jitter std-dev, m/s
    offset_us: float = 0.0  # reported offset_us
    seed_seconds: float = 30.0  # seed position this long after each START, s
    seed_count: int = 0  # ...and for at least this many reports
    bt_text: str = 'move_to'  # bt tip in telemetry
    beacon_name: str = DEFAULT_BEACON_NAME
    beacon_modem_id: str = DEFAULT_BEACON_MODEM_ID
    autostart: bool = False  # broadcast from the start, without a START
    ignore_commands: bool = False  # no command channel: broadcast from the start


@dataclass
class _FakeBeaconState:
    """Whether the fake beacon broadcasts, and how long it keeps seeding its position."""

    broadcasting: bool
    seed_until: float        # s, caller's clock: seed position until then...
    seed_remaining: int      # ...and for at least this many more reports
    # Seeding still open after the last broadcast: the time gate can close
    # between broadcasts, and the next one has to say it ended. A START re-arms
    # the window, so a STOP needs no reset.
    seeding_open: bool = False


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
class FakeBeaconEpoch:
    """One broadcast heard by every buoy: the reports, and what the publisher logs about it."""

    reports: list[RangeReport]
    ranges_m: list[float]           # unrounded, one per report, for the status line
    beacon_lat: float
    beacon_lon: float
    sound_velocity: float
    speed_mps: float
    seeding: bool                   # this epoch's telemetry carries the beacon's position
    seeding_ended: bool             # seeding ended with this epoch (count ran out) or since the last one (time ran out)
    seed_seconds_left: float


def beacon_enu(phase: float, config: FakeBeaconConfig) -> tuple[float, float]:
    """Beacon ENU position (m) at trajectory ``phase`` in [0, 2*pi).

    A simple circle of radius ``traj_radius`` centred on the configured offset,
    looping round and round so the beacon (and its estimate) are clearly moving.
    """
    be = config.traj_offset_east + config.traj_radius * math.cos(phase)
    bn = config.traj_offset_north + config.traj_radius * math.sin(phase)
    return be, bn


def estimate_speed(config: FakeBeaconConfig, samples: int = 720) -> tuple[float, float]:
    """Numerically estimate (mean, max) ground speed (m/s) over one lap."""
    pts = [beacon_enu(2.0 * math.pi * i / samples, config) for i in range(samples + 1)]
    seglens = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(samples)]
    dt = config.loop_period / samples
    perimeter = sum(seglens)
    v_mean = perimeter / max(1e-6, config.loop_period)
    v_max = max(seglens) / max(1e-6, dt)
    return v_mean, v_max


class FakeBeaconWorld:
    """A beacon on a circle and buoys on perpendicular patrols; range reports at any time asked."""

    def __init__(self, config: FakeBeaconConfig, rng: random.Random, now: float) -> None:
        """Lay out the buoys from ``config``; ``now`` starts the seeding clock and the lap."""
        self.config = config
        self.rng = rng
        self.lap_start = now
        n_units = max(1, config.num_units)
        # The buoys are spread along an East-West baseline ~4x the circle radius (so
        # the triangulation geometry is well-conditioned), centred just north of
        # lolo's start (shiftable E/W via buoy_east_shift). buoy_1 is the WEST buoy
        # patrolling E-W; buoy_2 is the EAST buoy patrolling N-S (axis rotates 90 deg
        # per index), with a quarter-lap phase stagger.
        self.baseline_m = config.buoy_baseline if config.buoy_baseline > 0.0 else 4.0 * config.traj_radius
        start_e, start_n = beacon_enu(0.0, config)
        cluster_e, cluster_n = start_e + config.buoy_east_shift, start_n + config.buoy_north_gap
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
        started = config.autostart or config.ignore_commands
        self._state = _FakeBeaconState(
            broadcasting=started,
            seed_until=(now + config.seed_seconds) if started else 0.0,
            seed_remaining=config.seed_count if started else 0,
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
            self._state.seed_until = now + self.config.seed_seconds
            self._state.seed_remaining = self.config.seed_count
        return switched

    def step(self, now: float) -> FakeBeaconEpoch | None:
        """Every buoy's range report for a broadcast at ``now``, or None while the beacon is silent."""
        config = self.config
        state = self._state
        if not state.broadcasting:
            # A silent spell breaks the speed estimate: the next broadcast starts from 0.
            self._last_position = None
            return None
        phase = 2.0 * math.pi * ((now - self.lap_start) % config.loop_period) / config.loop_period
        be, bn = beacon_enu(phase, config)
        beacon_lat, beacon_lon = offset_latlon(config.center_lat, config.center_lon, be, bn)

        # Beacon's in-situ sound velocity this cycle (jittered, not frozen).
        svs = config.sound_velocity + self.rng.gauss(0.0, config.svs_drift)

        # Ground speed from successive positions (mimics the beacon's S field).
        last = self._last_position
        if last is not None and now > last[2]:
            speed = math.hypot(be - last[0], bn - last[1]) / (now - last[2])
        else:
            speed = 0.0
        self._last_position = (be, bn, now)

        seeding = (now < state.seed_until) or (state.seed_remaining > 0)
        patrol_w = 2.0 * math.pi / max(1e-6, config.buoy_patrol_period)
        reports, ranges_m = [], []
        for buoy in self._buoys:
            # Patrol back and forth along the buoy's (perpendicular) axis, plus
            # a little bob about the moving point.
            s = config.buoy_patrol * math.sin(patrol_w * now + buoy.phase)
            ue = buoy.east_m + s * buoy.axis_east + self.rng.gauss(0.0, config.buoy_jitter)
            un = buoy.north_m + s * buoy.axis_north + self.rng.gauss(0.0, config.buoy_jitter)
            unit_lat, unit_lon = offset_latlon(config.center_lat, config.center_lon, ue, un)

            horizontal = math.hypot(be - ue, bn - un)
            slant = math.hypot(horizontal, config.depth)
            rng = max(0.0, slant + self.rng.gauss(0.0, config.range_noise))

            # Mirror lolo's on-air sentence: depth (D), svs (C), speed (S),
            # bt (B) every report; position (P) only while seeding.
            telemetry = {
                'depth': round(config.depth, 1),
                'svs': round(svs, 1),
                'speed': round(speed, 2),
                'bt': config.bt_text,
            }
            if seeding:
                telemetry['position'] = {'lat': beacon_lat, 'lon': beacon_lon}

            reports.append(RangeReport(
                surface_unit=buoy.name,
                beacon=config.beacon_name,
                beacon_modem_id=config.beacon_modem_id,
                stamp=now,
                unit_lat=unit_lat,
                unit_lon=unit_lon,
                range_m=round(rng, 2),
                delta_us=round(rng / svs * 1e6 + config.offset_us, 1),
                offset_us=config.offset_us,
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
        # Was open, is closed now: the count gate closes with a broadcast, the
        # time gate between two of them.
        seeding_ended = (seeding or state.seeding_open) and not still_seeding
        state.seeding_open = still_seeding
        return FakeBeaconEpoch(
            reports=reports,
            ranges_m=ranges_m,
            beacon_lat=beacon_lat,
            beacon_lon=beacon_lon,
            sound_velocity=svs,
            speed_mps=speed,
            seeding=seeding,
            seeding_ended=seeding_ended,
            seed_seconds_left=max(0.0, state.seed_until - now),
        )
