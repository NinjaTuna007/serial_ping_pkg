#!/usr/bin/env python3
"""Fake MQTT range-report publisher for exercising the owtt_beacon stack.

Simulates a beacon flying a closed-loop trajectory and N fixed "buoy" surface
units bobbing about their moorings, and publishes JSON range reports in exactly
the schema ``surface_unit_node`` uses, to:

    <topic_prefix>/<beacon>/range/<unit>

so the ``owtt_inference_node`` (and whatever map you point at its ``NavSatFix``
output) can be tested end-to-end with no hardware. It loops until Ctrl+C. The
beacon trajectory is periodic, so every lap starts and ends at the same point;
the buoys only jitter around fixed positions.

The beacon loops a **simple circle** (radius ``--traj-radius``) centred on a
configurable offset from the scenario centre (default 90 m west and 150 m south),
so the beacon -- and its estimate -- are clearly moving round and round.

The simulated telemetry mirrors the beacon's DCCL ``BeaconTelemetry``: it
carries depth, sound velocity and speed every report, and the beacon's own
**position only while seeding** -- the first ``--seed-seconds`` (default 30 s) after each START -- then
drops position (just like the real beacon saving acoustic bytes once seeded).

The buoys are spread on a wide **East-West baseline ~4x the circle radius**
(``--buoy-baseline``), centred just north of lolo's start, so the triangulation
geometry is well-conditioned. Each still **patrols back and forth** along an axis
rotated 90 deg from the previous one (perpendicular tracks), with a quarter-lap
phase stagger.

It models the beacon's **broadcast lifecycle**, so it works with the inference
node's ``/start`` and ``/stop`` services: by default it stays silent until a
START (just like a real beacon with ``autostart:=false``), streams range reports
while started, and goes quiet on STOP. It listens on ``<prefix>/<beacon>/cmd``
and, acting as the beacon, relays an idempotent ``OK`` to
``<prefix>/<beacon>/cmd_ack`` so the service call returns success. Pass
``--autostart`` to stream immediately (old behaviour, for pure inference tests),
or ``--no-command-ack`` when a *real* commander + units close the loop and you
only want the fake range stream to follow the same lifecycle.

It also fills the optional bits the pipeline consumes:
  * telemetry ``svs`` (sound velocity, jittered each report) -> what a real
    surface unit would use for its range conversion instead of a frozen value,
  * telemetry ``depth`` (when ``--depth`` > 0) -> tests slant->horizontal range,
  * telemetry ``position`` for the first ``--seed-count`` reports -> tests the
    branch-locking / reported-position path.

Examples:
    # defaults: local broker localhost:1883, lolo beacon, 2 buoys, ~1.5 m/s circle.
    # Silent until you call the /start service; stops on /stop.
    ros2 run serial_ping_pkg owtt_fake_mqtt

    # stream immediately without waiting for a START (pure inference test)
    ros2 run serial_ping_pkg owtt_fake_mqtt --autostart

    # 3 receivers, GPS-seed first 5 reports, beacon at 12 m
    ros2 run serial_ping_pkg owtt_fake_mqtt --num-units 3 --seed-count 5 --depth 12

    # the shared broker, on purpose (everyone's map sees it): pass its host and
    # port, mqtt_helper.DEFAULT_BROKER_HOST / DEFAULT_BROKER_PORT
    ros2 run serial_ping_pkg owtt_fake_mqtt --mqtt-host <host> --mqtt-port <port>
"""

import argparse
from dataclasses import fields
import json
import random
import signal
import threading
import time

from serial_ping_pkg.owtt_beacon.command_channel import (
    ACK_STATUS_OK,
    BeaconCommandAck,
    BeaconCommandRequest,
    cmd_ack_topic,
    cmd_topic,
    range_topic,
)
from serial_ping_pkg.owtt_beacon.fake_beacon_world import FakeBeaconConfig, FakeBeaconWorld, estimate_speed
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient


class _StdoutLogger:
    """A ``NodeLogger`` that prints, for this script and the MqttClient it runs (no ROS node here)."""

    def _print(self, label: str, message: str) -> None:
        print(f"[{time.strftime('%H:%M:%S')}] {label}: {message}", flush=True)

    def debug(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Print a debug line; nothing here repeats fast enough to throttle."""
        self._print('DEBUG', message)

    def info(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Print an info line."""
        self._print('INFO', message)

    def warning(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Print a warning."""
        self._print('WARN', message)

    def error(self, message: str, *, throttle_duration_sec: float = 0.0) -> None:
        """Print an error line."""
        self._print('ERROR', message)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Publish fake OWTT range reports to MQTT for testing.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    # The scenario's defaults live once, in FakeBeaconConfig.
    scenario = FakeBeaconConfig()

    # MQTT
    # A local broker by default: fake ranges on the shared broker would reach
    # everyone's map. Point it there on purpose with --mqtt-host/--mqtt-port.
    p.add_argument('--mqtt-host', default='localhost', help='MQTT broker host')
    p.add_argument('--mqtt-port', type=int, default=1883, help='MQTT broker port')
    p.add_argument('--username', default='', help='MQTT username (optional)')
    p.add_argument('--password', default='', help='MQTT password (optional)')
    p.add_argument('--topic-prefix', default='tuper/owtt_beacon',
                   help='Report topic prefix: <prefix>/<beacon>/range/<unit>')

    # Scenario identity
    p.add_argument('--beacon-name', default=scenario.beacon_name, help='Beacon name in the topic/report')
    p.add_argument('--beacon-modem-id', default=scenario.beacon_modem_id, help='Beacon modem id in the report')

    # Geometry (centre defaults to the Asko 2026 test spot)
    p.add_argument('--center-lat', type=float, default=scenario.center_lat, help='Scenario centre latitude')
    p.add_argument('--center-lon', type=float, default=scenario.center_lon, help='Scenario centre longitude')
    p.add_argument('--num-units', type=int, default=scenario.num_units, help='Number of surface-unit buoys')
    p.add_argument('--buoy-baseline', type=float, default=scenario.buoy_baseline,
                   help='Separation (m) between buoys, spread E-W (0 = auto = 4x the circle radius)')
    p.add_argument('--buoy-north-gap', type=float, default=scenario.buoy_north_gap,
                   help='Buoy baseline sits this far (m) north of lolo\'s start')
    p.add_argument('--buoy-east-shift', type=float, default=scenario.buoy_east_shift,
                   help='Shift the whole buoy baseline this far (m) east of lolo\'s start (negative = west)')
    p.add_argument('--buoy-jitter', type=float, default=scenario.buoy_jitter,
                   help='Std-dev (m) of each buoy bobbing about its patrol point')
    p.add_argument('--buoy-patrol', type=float, default=scenario.buoy_patrol,
                   help='Amplitude (m) each buoy patrols back and forth (0 = stay put)')
    p.add_argument('--buoy-patrol-period', type=float, default=scenario.buoy_patrol_period,
                   help='Seconds for one full back-and-forth buoy patrol')
    p.add_argument('--traj-radius', type=float, default=scenario.traj_radius,
                   help='Beacon circle radius (m)')
    p.add_argument('--traj-offset-east', type=float, default=scenario.traj_offset_east,
                   help='East offset (m) of the circle centre from the scenario centre (default 90 m west)')
    p.add_argument('--traj-offset-north', type=float, default=scenario.traj_offset_north,
                   help='North offset (m) of the circle centre from the scenario centre (default 150 m south)')
    p.add_argument('--loop-period', type=float, default=scenario.loop_period,
                   help='Seconds for one full circle lap (smaller = faster; keeps speed under ~2 m/s)')
    p.add_argument('--depth', type=float, default=scenario.depth,
                   help='Beacon depth (m); reports slant range + telemetry depth')

    # Measurement / publish behaviour
    p.add_argument('--period', type=float, default=1.0, help='Publish period per unit (s)')
    p.add_argument('--range-noise', type=float, default=scenario.range_noise, help='Std-dev (m) of range noise')
    p.add_argument('--sound-velocity', type=float, default=scenario.sound_velocity,
                   help='Beacon sound velocity (m/s); broadcast in telemetry as svs and used for range')
    p.add_argument('--svs-drift', type=float, default=scenario.svs_drift,
                   help='Std-dev (m/s) of per-report svs jitter (proves it is not frozen)')
    p.add_argument('--offset-us', type=float, default=scenario.offset_us, help='offset_us field in the report (cosmetic)')
    p.add_argument('--seed-seconds', type=float, default=scenario.seed_seconds,
                   help='Include the beacon true GPS in telemetry for the first N seconds after each START (0=disabled)')
    p.add_argument('--seed-count', type=int, default=scenario.seed_count,
                   help='Also seed for at least the first N reports after each START (OR-ed with --seed-seconds; 0=off)')
    p.add_argument('--seed', type=int, default=None, help='RNG seed for reproducible jitter/noise')
    p.add_argument('--autostart', action='store_true', default=scenario.autostart,
                   help='Begin broadcasting immediately instead of waiting for a START command')
    p.add_argument('--ignore-commands', action='store_true', default=scenario.ignore_commands,
                   help='Ignore the START/STOP command channel entirely (implies --autostart)')
    p.add_argument('--no-command-ack', action='store_true',
                   help='Follow the START/STOP lifecycle but do NOT relay the OK ack '
                        '(use when a real commander + units close the loop)')
    p.add_argument('--command-ack-delay', type=float, default=0.4,
                   help='Simulated acoustic round-trip before the OK ack (s)')

    return p.parse_known_args(argv)[0]


def main(argv: list[str] | None = None) -> None:
    # Started in the background from a script, bash hands this process SIGINT
    # ignored, and Python then never turns it into KeyboardInterrupt, so
    # kill -INT would do nothing. The package's nodes install their own handler
    # (common/spin.py run_node); do the same, so Ctrl+C and kill -INT always stop it.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    args = parse_args(argv)
    log = _StdoutLogger()
    # Commands arrive on the paho thread; the loop below reads the same world.
    world_lock = threading.Lock()
    config = FakeBeaconConfig(**{field.name: getattr(args, field.name) for field in fields(FakeBeaconConfig)})
    world = FakeBeaconWorld(config, random.Random(args.seed), time.time())
    n_units = len(world.buoy_names)

    v_mean, v_max = estimate_speed(config)
    log.info(f"Beacon circle r={config.traj_radius:.0f} m, centre offset "
             f"({config.traj_offset_east:+.0f} E, {config.traj_offset_north:+.0f} N) m, "
             f"lap={config.loop_period:.0f} s -> speed {v_mean:.2f} m/s, depth {config.depth:.1f} m.")
    if v_max > 2.0:
        log.warning(f"Beacon speed {v_max:.2f} m/s exceeds the XUUV's ~2 m/s cap; "
                    "the inference motion clamp may lag. Raise --loop-period or lower --traj-radius.")
    baseline = world.baseline_m
    log.info(f"{n_units} buoys on a {baseline:.0f} m E-W baseline (~{baseline / config.traj_radius:.0f}x the "
             f"circle radius), {config.buoy_north_gap:.0f} m north of lolo's start, patrolling "
             f"+/-{config.buoy_patrol:.0f} m on perpendicular tracks (period {config.buoy_patrol_period:.0f} s), "
             f"publishing every {args.period:.1f} s to "
             f"{range_topic(args.topic_prefix, config.beacon_name, '<unit>')}. Ctrl+C to stop.")

    mqtt = MqttClient(
        args.mqtt_host, args.mqtt_port,
        username=(args.username or None), password=(args.password or None),
        client_id='owtt_fake_mqtt', logger=log)

    # Model the beacon's broadcast lifecycle so the inference /start /stop
    # services drive the fake stack. The command channel is the inference
    # node's .../cmd; acting as the beacon we relay an idempotent OK on
    # .../cmd_ack (unless --no-command-ack, when a real unit closes the loop).
    request_topic = cmd_topic(args.topic_prefix, config.beacon_name)
    ack_topic = cmd_ack_topic(args.topic_prefix, config.beacon_name)
    ack_unit = world.buoy_names[0]

    def on_cmd(topic: str, payload: str) -> None:
        if topic != request_topic:
            return
        try:
            request = BeaconCommandRequest.from_dict(json.loads(payload))
        except ValueError as e:
            log.warning(f"ignoring command: {e}")
            return
        command, rid = request.command, request.request_id
        if command not in ('START', 'STOP'):
            return
        with world_lock:
            switched = world.on_command(command, time.time())
        if switched:
            log.info(f"{command} (req {rid}) -> {'begin' if command == 'START' else 'stop'} broadcasting.")
        if command == 'START' and (config.seed_seconds > 0 or config.seed_count > 0):
            log.info(f"seeding position for the next {config.seed_seconds:.0f} s "
                     f"(and >= {config.seed_count} reports).")
        # Relay the beacon's OK (idempotent: ack every valid command).
        if not args.no_command_ack:
            time.sleep(max(0.0, args.command_ack_delay))   # fake acoustic round-trip
            ack = BeaconCommandAck(
                command=command,
                status=ACK_STATUS_OK,
                unit=ack_unit,
                beacon=config.beacon_name,
                beacon_modem_id=config.beacon_modem_id,
                request_id=rid,
                stamp=time.time(),
            )
            mqtt.publish(ack_topic, ack.to_json(), qos=1)
            log.info(f"beacon OK for {command} (req {rid}) -> {ack_topic}")

    if not config.ignore_commands:
        mqtt.set_message_handler(on_cmd)
        mqtt.add_subscription(request_topic, qos=1)
        ack_note = (f"relaying OK on {ack_topic} (ack unit '{ack_unit}')"
                    if not args.no_command_ack else "NOT relaying OK (real unit will)")
        log.info(f"command channel <- {request_topic}; {ack_note}.")
        if not world.broadcasting:
            log.info("Silent until START (call the inference /start service).")
    else:
        log.info("Ignoring the command channel; broadcasting immediately.")

    mqtt.start()

    sent = 0
    try:
        while True:
            with world_lock:
                epoch = world.step(time.time())
            if epoch is None:
                # Beacon is "off" -- emit nothing, just wait for a START.
                time.sleep(0.1)
                continue
            for report in epoch.reports:
                mqtt.publish(range_topic(args.topic_prefix, config.beacon_name, report.surface_unit),
                             report.to_json())
            sent += 1
            # Log the transition when seeding ends (both gates elapsed).
            if epoch.seeding_ended:
                log.info("position seeding done; dropping position from telemetry.")
            if sent % 5 == 1:
                seed_note = f" [seeding {epoch.seed_seconds_left:.0f}s left]" if epoch.seeding else ""
                ranges = ', '.join(f"{report.surface_unit}={range_m:.1f}m"
                                   for report, range_m in zip(epoch.reports, epoch.ranges_m))
                log.info(f"beacon @ ({epoch.beacon_lat:.6f}, {epoch.beacon_lon:.6f})  "
                         f"svs={epoch.sound_velocity:.1f} m/s  "
                         f"spd={epoch.speed_mps:.2f} m/s  {ranges}{seed_note}")
            time.sleep(args.period)
    except KeyboardInterrupt:
        log.info("Ctrl+C received; stopping.")
    finally:
        mqtt.stop()


if __name__ == '__main__':
    main()
