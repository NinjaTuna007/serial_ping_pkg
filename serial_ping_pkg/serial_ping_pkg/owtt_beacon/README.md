# owtt_beacon

A one-way-travel-time (OWTT) **beacon localisation** stack built on the same
Teensy 4.1 + Succorfish front-end as `tuper_owtt`.

A single **beacon** broadcasts a tiny telemetry frame over the acoustic link.
Two **surface units** decode that telemetry, measure their OWTT range to the
beacon, and push a JSON range report (own GPS + range + telemetry) to an MQTT
broker. An **inference node** subscribes to those reports and triangulates the
beacon, publishing a `sensor_msgs/NavSatFix` for visualisation (e.g. Foxglove).

```
                    acoustic
  beacon (lolo)  ───────────────►  surface_unit_1  ─┐  MQTT (JSON)
  Teensy=TX                        Teensy=RX         ├──────────────►  inference_node
   $K<telemetry>                   surface_unit_2  ─┘                   triangulate
                                   Teensy=RX                            -> NavSatFix
```

## Data flow

1. **Beacon** subscribes to its telemetry sources, encodes the enabled fields
  (default: bt tip only) into a compact payload, and sends `$K<nn><payload>` to
   its Teensy (transmitter mode). The Teensy stores those bytes as-is and
   broadcasts `$Bnn<envelope><payload>` on its PPS/OCXO schedule.
2. **Surface units** (receiver mode) get the relayed broadcast
  `#B<id><nn><envelope><payload>` followed by the timing line `#I<delta_us>`. They
   decode the telemetry **in memory** (a Python dict — they do not parse their
   own ROS JSON topic to compute range). They compute
   `range = (delta_us - offset_us) * 1e-6 * c`, publish range on ROS, and
   publish a JSON **range report** (own GPS + range + that dict) to MQTT.
3. **Inference node** does **not** subscribe to the surface ROS telemetry
   String. It `json.loads` the MQTT range reports and reads the embedded
   `telemetry` object (depth, optional GPS seed, svs already applied on the
   surface). It republishes a JSON String on `owtt_beacon/<beacon>/telemetry`
   for Foxglove.

## Telemetry frame

The application after the Teensy's timestamp envelope is DCCL
`BeaconTelemetry` (id 124) plus a CRC-8-ATM trailer.

Schema: [`proto/dccl_acoustic.proto`](../../proto/dccl_acoustic.proto). Why
`14.2334` as glyphs is not the same as DCCL bits, and how that differs from
the driver byte pipe:
[`proto/README.md`](../../proto/README.md). Optional fields are lat/lon, depth
0–3000 m, svs, speed, and bt. Bounds live in that proto. Relay ASCII
decimals stay in `ascii_on_air.py` (relay padded `DDD.DD` is still 999.99 m).

Decoded fields stay a Python dict. The surface unit does **not** invent a ROS
`.msg` for them. It publishes JSON `std_msgs/String` for humans/Foxglove; the
inference hop consumes the same object inside the MQTT range-report JSON.

START_TELEMETRY, STOP_TELEMETRY, abort, enough, and OK are DCCL `Command` (id 126). Enough asks that vehicle to drop its current WARAPS mission. It is not an abort.

Keep it small — the Succorfish NM3 caps a packet at **64 bytes** (timestamp
envelope + DCCL + CRC-8). The beacon enforces this via
`max_onair_bytes`. To save bytes the `bt` tip is reduced to the action-client
name (`bt_name_only`), last path segment (`bt_basename`), with `A_` stripped
(`bt_strip_prefix`). Proto `max_length` for `bt` is 16. The **default field
set is `bt` only**.

> Firmware note: `$K` is the host→Teensy command prefix (it would collide with
> the modem's own `$T`). The Teensy shunts those opaque bytes on air (envelope
> + application). Type is the DCCL id byte. `#I` is emitted for any
> timestamped broadcast once UTC is bound.

## Serial link (succorfish_driver)

The serial-facing nodes (`owtt_beacon_node`, `owtt_surface_unit_node`) do not
open a serial port. [`succorfish_driver`](../../../succorfish_driver/README.md)
owns the Teensy port and must be running. The nodes talk to it over ROS through
`DriverClient`, using the driver's **relative** topic/service names (from
`succorfish_msgs/Topics`):

- `succorfish/tx` (`std_msgs/String`) — outbound command, client→driver (the
  driver appends the terminator)
- `succorfish/rx` (`succorfish_msgs/SerialLine`) — inbound lines, driver→clients
- `succorfish/connected` (`std_msgs/Bool`, latched) — link up/down
- `succorfish/send_command` (`succorfish_msgs/SendCommand` service) — synchronous
  request/response

Because the names are relative, a node and its driver line up by **namespace**.
The beacon stack uses the Teensy front-end (115200-baud `/dev/ttyACM*` profile),
selected by which `succorfish_driver` config you launch (vs. the 9600-baud
`/dev/ttyUSB*` Succorfish profile). The serial port/baud are configured on the
driver, not here, so there are no `serial_port`/`serial_baudrate` args on these
nodes anymore. The MQTT/inference nodes (`owtt_inference_node`,
`owtt_fake_mqtt`) never touched serial and are unaffected.

## Nodes

### `owtt_beacon_node` (beacon / transmitter)

Subscribes, relative to the `robot_name` namespace the launch puts it in:

- `smarc/latlon` (`geographic_msgs/GeoPoint`) — if `position` enabled
- `smarc/depth` (`std_msgs/Float32`, m +down) — if `depth` enabled
- `smarc/sound_velocity` (`std_msgs/Float64`, m/s) — if `svs` enabled
- `smarc/speed` (`std_msgs/Float32`) — if `speed` enabled
- `waraps/sensor/bt` (`std_msgs/String` JSON, field `tip`) — if `bt` enabled
- `acoustic_telemetry` (`std_msgs/String`) — `START_TELEMETRY` / `STOP_TELEMETRY`
  from `acoustic_cmd_node`

Sends `$Y…T…` (transmitter config) then periodic `$K<payload>` once the modem
confirms with `#A<own_id>`. Outbound commands go via `DriverClient.write` to
`succorfish/tx`; inbound lines (the `#A` confirmation, control broadcasts)
arrive on the `succorfish/rx` callback. On any
exit it returns the Teensy to WIRE mode by publishing `$Y<own_id>W` on
`succorfish/tx`, flushed before shutdown (see *Serial link*).

`position_seed_count` (default 0): force-include the beacon's own GPS in the
first N broadcasts even if `position` isn't a permanent field, then drop it —
just enough to seed the inference node's branch lock before going silent on
position (handy if the beacon surfaces for a GPS fix and then dives).

**Telemetry command channel.** The beacon does **not** broadcast telemetry
until commanded (unless `autostart:=true`). It listens — even in transmitter
mode the Teensy forwards received broadcasts to the host — for a DCCL
`Command` addressed to its own modem id:


| heard command                         | effect                       | ack                                      |
| ------------------------------------- | ---------------------------- | ---------------------------------------- |
| `START_TELEMETRY` with `dest` = this beacon | begin broadcasting telemetry | DCCL `OK` back to the commander (`$B`) |
| `STOP_TELEMETRY` with `dest` = this beacon  | stop broadcasting telemetry  | DCCL `OK` back to the commander (`$B`) |


A command whose `dest` is some other modem is ignored, so one start does not
turn on every beacon in range. The ack is **idempotent**: the beacon replies
`OK` to every valid command, even when its state doesn't change. The surface
units / inference service re-send until they hear an `OK`. By default any
sender is accepted; restrict with `commander_modem_ids:="['067','069']"`.
The ack goes out immediately (not on the PPS schedule). After a stop, the
Teensy's stored telemetry ages out within a few epochs, so a few residual
broadcasts may still go out before it falls silent.

### `owtt_surface_unit_node` (surface unit / receiver)

Subscribes, relative to its `robot_name` namespace: `smarc/latlon` (own GPS)
and `smarc/sound_velocity` (`std_msgs/Float64`). For the travel-time → range
conversion it prefers the **beacon's broadcast `svs`** (from telemetry) and only
falls back to its own `smarc/sound_velocity` / `owtt.default_sound_velocity`
when the beacon doesn't send one.
Publishes, relative to the same namespace:

- `owtt_beacon/<beacon>/range` (`std_msgs/Float32`)
- `owtt_beacon/<beacon>/telemetry` (`std_msgs/String` JSON of the
  decoded dict — **viz / `ros2 topic echo` only**; inference does not subscribe)
- `waraps/sensor/acoustic` (`std_msgs/String` JSON contact document, see *MQTT*)
- MQTT `→ <topic_prefix>/<beacon>/range/<unit_name>` (JSON range report;
  **this** is what inference `json.loads`)

It also takes part in the **command channel** (see *Command orchestration*):
it subscribes MQTT `<topic_prefix>/<beacon>/cmd`, and — if `commander:=true` —
transmits the acoustic `START`/`STOP` keyword. Whichever unit hears the beacon's
`OK` relays an ack to MQTT `<topic_prefix>/<beacon>/cmd_ack`.

### `owtt_inference_node` (laptop)

Subscribes MQTT `<topic_prefix>/<beacon>/range/+` (range reports) and
`<topic_prefix>/<beacon>/cmd_ack` (command acks). Publishes, relative to its
namespace (`robot_name`, empty by default so the names sit at the root where
the Foxglove layout reads them):

- `owtt_beacon/<beacon>/estimate` (`sensor_msgs/NavSatFix`) — triangulated fix (or single-receiver EKF fix)
- `owtt_beacon/<beacon>/estimate_alt` (`NavSatFix`) — mirror fix (2-receiver case, if `publish_both`)
- `owtt_beacon/<beacon>/reported` (`NavSatFix`) — beacon's self-reported pos (if telemetry carries position)
- `owtt_beacon/<beacon>/receiver/<unit>` (`NavSatFix`) — each surface receiver's own GPS, read from MQTT and re-published (one per reporting unit, independent of whether a usable range exists)
- `owtt_beacon/<beacon>/telemetry` (`std_msgs/String` JSON republished from the
  latest MQTT report's `telemetry` object — not a subscribe of the surface topic)
- MQTT `→ <topic_prefix>/<beacon>/cmd` (START/STOP requests)

Services (call from Foxglove / CLI):

- `owtt_beacon/<beacon>/start` (`std_srvs/Trigger`)
- `owtt_beacon/<beacon>/stop` (`std_srvs/Trigger`)

Abort and enough are not services here; they go through `acoustic_action_node`
(`acoustic_abort`, `acoustic_enough`, ...).

The ROS names in this package are constants in
`serial_ping_interfaces/msg/Topics` (`OWTT_BEACON_*_TOPIC`,
`OWTT_BEACON_START_SERVICE`, `WARA_PS_SENSOR_ACOUSTIC_TOPIC`, ...) and
`smarc_msgs/msg/Topics`.

## MQTT

Reports are JSON strings, mirroring the smarc2 `str_json_mqtt_bridge`
convention. Without `mqtt_host`/`mqtt_port` the nodes use the smarc / WARA-PS
broker, `20.240.40.232:1884`; pass them to use another one, for example
`mqtt_host:=localhost mqtt_port:=1889` for a local mosquitto. Topics live under the `**tuper`**
context in an `**owtt_beacon`** subcontext:

```
tuper/owtt_beacon/<beacon>/range/<surface_unit>      (publish: each surface unit)
tuper/owtt_beacon/<beacon>/range/+                   (subscribe: inference node)
tuper/owtt_beacon/<beacon>/cmd                        (publish: inference node — START/STOP)
tuper/owtt_beacon/<beacon>/cmd_ack                    (publish: whichever unit heard the beacon OK)
```

The same range is also published on the stick's WARA-PS agent as
`waraps/sensor/acoustic` (one JSON document, a contact per underwater
agent). The stick bridge forwards it to
`<context>/unit/surface/real/<user>_<stick>/sensor/acoustic`. Inference
subscribes to `+/unit/surface/+/+/sensor/acoustic` as well as the legacy
range topics. `owtt_vehicle_relay` is the single writer that copies a
contact's lat, lon, depth, and speed onto that vehicle's sensor topics
while the vehicle heartbeat is stale. Vehicles besides the beacon go in the
`agents:` table of `config/owtt_beacon/owtt_beacon_config.yaml`.

Acoustic commands for the broker are action servers (`acoustic_abort`,
`acoustic_abort_all`, `acoustic_start_telemetry`, `acoustic_stop_telemetry`,
`acoustic_enough`, `acoustic_enough_task`) from `acoustic_actions.launch`.
`acoustic_enough` drops the vehicle's whole WARA-PS queue.
`acoustic_enough_task` enoughs only the task that vehicle is running.
The goal JSON is
`{"target": "lolo"}`. The stick's `waraps_officer` (smarc2) lists each server
as a task from its heartbeat and starts one only while `acoustic_action_node`
reports vehicle health READY, which it does while `acoustic_cmd_node`'s service
is up. `stick_bringup.sh` starts the action servers by default;
`ENABLE_WARAPS_COMMANDS=false` keeps the level-1 sensor agent.

The subscribe `+` wildcard means the inference node automatically picks up
**every** surface unit that publishes — add more units (each with a distinct
`unit_name`) and they show up with no config change. Range report payload:

```json
{
  "surface_unit": "floatsam_usv_1", "beacon": "lolo", "beacon_modem_id": "101",
  "stamp": 1781020261.2, "unit_lat": 58.82, "unit_lon": 17.63,
  "range_m": 62.3, "delta_us": 813649.0, "offset_us": 771600.0,
  "sound_velocity": 1481.6, "sound_velocity_src": "beacon",
  "telemetry": {"bt": "A_Chilling (Status.RUNNING)", "svs": 1481.6}
}
```

`stamp` is the surface unit's **local time when the range was measured**. The
inference node uses it (not the MQTT arrival time) as the measurement epoch, so
slow/jittery MQTT links don't mis-time a range — a report that takes several
seconds to arrive is still placed at the moment it was actually measured
(`inference.use_report_stamp`, default on). This drives the freshness window,
the motion-tracker `dt`, the single-receiver EKF `dt`, and the smooth
extrapolation. It assumes the units' clocks are roughly NTP-synced to the
inference host; if a report's `stamp` lands more than
`inference.max_clock_skew_s` (default 30 s) from arrival, the clock is treated
as unsynced and arrival time is used instead.

## Launch

Acoustic send and receive is `acoustic_cmd.launch`, one process next to the
driver. The beacon, surface, and ranging launches do not start it. The beacon's
copy sets `handle_telemetry:=true` so `START_TELEMETRY` and `STOP_TELEMETRY`
are published on `acoustic_telemetry`. A stick or LoLo copy leaves that flag
false. `telemetry_senders` is the beacon's `commander_modem_ids` list; empty
means anyone.

```bash
# Beacon (on the beacon vehicle, e.g. lolo). Position, depth, sound velocity,
# speed, and the behaviour-tree tip go out on every broadcast.
ros2 launch serial_ping_pkg acoustic_cmd.launch \
    robot_name:=lolo own_modem_id:=007 handle_telemetry:=true
ros2 launch serial_ping_pkg owtt_beacon_node.launch \
    beacon_name:=lolo own_modem_id:=007 \
    telemetry_fields:="['position','depth','svs','speed','bt']" \
    position_seed_count:=0 \
    send_period_s:=0.2 broadcast_interval_s:=5 \
    commander_modem_ids:="[]"


# Surface unit 1 — the designated COMMANDER (only one unit gets commander:=true)
ros2 launch serial_ping_pkg owtt_surface_unit_node.launch \
    robot_name:=floatsam_usv_0 unit_name:=floatsam_usv_0 own_modem_id:=067 \
    beacon_name:=lolo beacon_modem_id:=007 commander:=false

# Surface unit 2 — a listener (commander defaults to false)
ros2 launch serial_ping_pkg owtt_surface_unit_node.launch \
    robot_name:=floatsam_usv_1 unit_name:=floatsam_usv_1 own_modem_id:=069 \
    beacon_name:=lolo beacon_modem_id:=007 commander:=true

# Inference (laptop) — hosts the /start /stop services
ros2 launch serial_ping_pkg owtt_inference_node.launch \
    robot_name:=control_center beacon_name:=lolo command_repeat_s:=4.0

# From Foxglove (service-call panels) or the laptop. Each waits for the
# beacon's acoustic OK, relayed by a surface unit.
ros2 service call /control_center/owtt_beacon/lolo/start  std_srvs/srv/Trigger
ros2 service call /control_center/owtt_beacon/lolo/stop   std_srvs/srv/Trigger
```

### In simulation (SMaRC Unity)

Run the same nodes with no driver. In the Unity sim each vehicle's acoustic
transceiver serves the `succorfish/*` topics and the `send_command` service under
the vehicle's name, as a Teensy front-end over an NM3 on vehicles that carry one
(LoLo, FloatsamUSV) and a plain NM3 otherwise. The OWTT range falls out of the
sim geometry. Launch each node with `start_driver:=false`, `robot_name:=` the
vehicle's name, and `use_sim_time:=true`.

```bash
# Beacon on LoLo
ros2 launch serial_ping_pkg acoustic_cmd.launch \
    robot_name:=lolo_auv_v1 own_modem_id:=007 handle_telemetry:=true use_sim_time:=true
ros2 launch serial_ping_pkg owtt_beacon_node.launch \
    robot_name:=lolo_auv_v1 start_driver:=false use_sim_time:=true \
    own_modem_id:=007 beacon_name:=lolo autostart:=true

# Surface unit on a FloatsamUSV tracking LoLo. Sim travel time is exact, so
# offset 0 and no auto-calibrate; MQTT on so the inference node can read the reports.
ros2 launch serial_ping_pkg owtt_surface_unit_node.launch \
    robot_name:=floatsam_1 start_driver:=false use_sim_time:=true \
    own_modem_id:=002 beacon_name:=lolo beacon_modem_id:=007 \
    owtt_offset_us:=0.0 auto_calibrate:=false unit_name:=floatsam_1
```

Notes:
- The beacon only transmits when it has telemetry, so enable a field the sim
  actually publishes under `robot_name` (e.g. `smarc/depth`).
- A modem only works under water. LoLo's sits on top of its hull, so it hears
  nothing while LoLo floats at the surface.
- The inference node ingests range reports over MQTT only, so a single receiver
  needs a seed (`inference.initial_lat/lon`, a seeded beacon GPS, or a second
  receiver for a multilateration fix) before it can start its range-only filter.

Each node's defaults are in its code, next to where each parameter is read. The
arguments below are the ones you change in the field; set any other parameter
with `--ros-args -p`.

### `owtt_beacon_node.launch` arguments


| arg                                              | default                                                | meaning                                                              |
| ------------------------------------------------ | ------------------------------------------------------ | -------------------------------------------------------------------- |
| `own_modem_id`                                   | `101`                                                  | beacon's own modem address (`$Y`)                                    |
| `listen_for_modem_id`                            | `000`                                                  | modem id to wait for before TX; `000` = go first                     |
| `broadcast_interval_s`                           | `5`                                                    | Teensy on-air cadence in PPS epochs (firmware accepts 1..3600)       |
| `mode`                                           | `transmitter`                                          | `transmitter`                                                        |
| `beacon_name`                                    | `lolo`                                                 | beacon name in logs and the agent table (sources are under `robot_name`) |
| `telemetry_fields`                               | `position`, `depth`, `svs`, `speed`, `bt`              | subset of those five; position stays in every packet                 |
| `send_period_s`                                  | `0.2`                                                  | how often the host pushes a fresh `$K` to the Teensy                 |
| `position_seed_count`                            | `0`                                                    | extra GPS bursts only when `position` is not already in the field list |
| `autostart`                                      | `false`                                                | begin broadcasting without waiting for `START`                       |
| `commander_modem_ids`                            | `[]`                                                   | modem ids allowed to command; `**[]` = anyone**                      |


Shaping the `bt` text has no launch argument; set these parameters with
`--ros-args -p` when needed: `beacon.bt_json_field` (`tip`, the field pulled
from the `waraps/sensor/bt` JSON), `beacon.bt_name_only` (`true`, drop
`(Status.RUNNING)`), `beacon.bt_basename` (`true`, `/lolo/move_to`→`move_to`),
`beacon.bt_strip_prefix` (`A_`), `beacon.max_bt_len` (`32`; the DCCL proto caps
`bt` at 16) and `beacon.max_onair_bytes` (`64`, the modem packet cap the
encoded payload is trimmed to).

> The on-air cadence is `broadcast_interval_s` (PPS-locked, set on the Teensy).
> `send_period_s` is how often the host pushes a new `$K` over the cable. The
> Teensy drops a stored packet one PPS epoch after it arrived, so the host
> push stays faster than that epoch. The packet that goes on the air is the
> one pushed in the last fraction of a second, not the one from the previous slot.

### `owtt_surface_unit_node.launch` arguments


| arg                                              | default                                                | meaning                                                                       |
| ------------------------------------------------ | ------------------------------------------------------ | ----------------------------------------------------------------------------- |
| `own_modem_id`                                   | `067`                                                  | this unit's own modem address (`$Y`)                                          |
| `mode`                                           | `receiver`                                             | `receiver`                                                                    |
| `owtt_offset_us`                                 | `771600.0`                                             | constant offset subtracted from delta (µs); fallback when not auto-calibrated |
| `auto_calibrate`                                 | `true`                                                 | learn `offset_us` per modem pair from the beacon's seeded GPS                 |
| `default_sound_velocity`                         | `1500.0`                                               | fallback c if neither the beacon nor `smarc/sound_velocity` gives one         |
| `unit_name`                                      | `surface_unit`                                         | this unit's name in MQTT reports (own GPS is `smarc/latlon` under `robot_name`) |
| `commander`                                      | `false`                                                | **exactly one** unit `true`: only it transmits acoustic START/STOP            |
| `beacon_name`                                    | `lolo`                                                 | beacon being tracked                                                          |
| `beacon_modem_id`                                | `101`                                                  | beacon address for telemetry commands and frames; empty accepts any telemetry |
| `mqtt_enabled`                                   | `true`                                                 | publish range reports to MQTT                                                 |
| `mqtt_host` / `mqtt_port`                        | empty / `0`                                            | broker; empty / 0 = the smarc / WARA-PS broker                                |
| `mqtt_username` / `mqtt_password`                | `/`                                                    | broker auth (optional)                                                        |
| `mqtt_topic_prefix`                              | `tuper/owtt_beacon`                                    | report topic context/subcontext                                               |


Parameters without a launch argument (set with `--ros-args -p`):
`owtt.delta_prefix` (`#I`), `owtt.min_range_m` / `owtt.max_range_m` (`0.0` /
`0.0`: drop ranges outside this band; negative = bad offset or sync, max 0 = no
cap), `owtt.calib_min_samples` (`5`, seeded samples whose median becomes the
locked offset), `mqtt.qos` (`0`; the command channel always uses QoS 1) and
`mqtt.keepalive` (`30` s).

> Sound velocity priority at the surface unit: **beacon's broadcast `svs`** →
> own `smarc/sound_velocity` → `default_sound_velocity`. Enable `svs` on the beacon to use
> the in-situ value.

> **Auto-calibrated offset (per modem pair).** Rather than trusting a fixed
> (and easily wrong) `owtt_offset_us`, each surface unit self-calibrates while
> the beacon **seeds its GPS** in telemetry (`position_seed_count`). Knowing the
> true range (own GPS ↔ beacon GPS, slant-corrected with depth) and the measured
> `delta_us`, it solves `offset_us = delta_us − true_slant / c · 1e6`, folds it
> into a running median, **locks** after `calib_min_samples`, and uses that value
> for the rest of the run (when the beacon stops sending position). The chosen
> offset and its source appear in the report as `offset_us` / `offset_src`
> (`config` → `auto-provisional` → `auto-locked`). Set `position_seed_count ≥ calib_min_samples` on the beacon so every pair has enough seeds to lock.
> Auto-calibration only removes a *constant* bias — it cannot fix `delta_us` that
> drifts because the two modems aren't sharing a PPS-disciplined epoch.

### `owtt_inference_node.launch` arguments


| arg                                 | default             | meaning                                                         |
| ----------------------------------- | ------------------- | --------------------------------------------------------------- |
| `robot_name`                        | (required)          | node namespace, `control_center` on the laptop                  |
| `beacon_name`                       | `lolo`              | beacon being triangulated; empty = any                          |
| `mqtt_host` / `mqtt_port`           | empty / `0`         | broker; empty / 0 = the smarc / WARA-PS broker                  |
| `mqtt_username` / `mqtt_password`   | empty               | broker auth (optional)                                          |
| `mqtt_topic_prefix`                 | `tuper/owtt_beacon` | report and command topic prefix                                 |
| `first_fix_prefer`                  | `north`             | which of two mirror fixes the first fix takes                   |
| `assumed_depth_m`                   | `0.0`               | beacon depth when its telemetry carries none                    |
| `motion_model`                      | `true`              | two-hypothesis tracker that rejects the mirror over time        |
| `single_receiver`                   | `true`              | track from one receiver with the range-only EKF                 |
| `initial_lat` / `initial_lon`       | `0.0` / `0.0`       | known start for the range-only EKF; 0, 0 = none                 |
| `command_timeout_s`                 | `10.0`              | `start` `stop` give up if no beacon `OK` within this            |
| `command_repeat_s`                  | `1.5`               | re-publish the MQTT command this often until acked              |

The other `inference.*` parameters (periods, freshness window, `min_units`,
`frame_id`, `publish_both`, `max_speed_mps`, `use_reported_position`, the EKF
noise terms, `use_report_stamp`, `max_clock_skew_s`) are set with
`--ros-args -p`; their defaults are in `InferenceConfig` (`beacon_locator.py`).


## Command orchestration (START / STOP)

You drive the beacon from one place — the inference node — via two ROS services,
so a Foxglove **Call Service** panel (or `ros2 service call`) is all you need.
The acoustic side is handled automatically: exactly one surface unit
(`commander:=true`) transmits, and *any* unit that hears the beacon's `OK` closes
the loop. The service blocks until the beacon confirms, or times out.

```
Foxglove ──service──▶ inference_node
                          │  publishes {command, request_id} to .../cmd  (QoS 1, repeats every command_repeat_s)
                          ▼
                  all surface units (sub .../cmd)
                          │  COMMANDER transmits acoustic START/STOP → beacon
                          ▼
                       beacon  ──acoustic OK──▶  any surface unit in range
                          │                          │ publishes {status:OK, request_id} to .../cmd_ack
                          ▼                          ▼
                  inference_node  ◀──── matches request_id ──── service returns success=True
```

Key properties:

- **One transmitter.** Only `commander:=true` sends acoustics, so two units never
talk over each other. Pick whichever unit has the best link to the beacon.
- **Any acker.** The beacon's `OK` is an omnidirectional broadcast; whichever unit
hears it relays the ack, so the commander doesn't have to be the one that hears
back. Reliability scales with the number of units.
- **Idempotent + retried.** The inference node re-publishes the command every
`command_repeat_s` until it sees a matching `cmd_ack`; the beacon always re-acks.
Lost commands/acks simply get re-sent within `command_timeout_s`.
- **De-duped.** Each command carries a `request_id`; units ignore a request they've
already acked, and the service matches the ack by `request_id`.
- **Serialized.** A second `/start` while one is in flight returns `success=False`
("already in progress") rather than racing.
- **Fresh start.** A successful `/start` **re-initialises the filter**: the
two-hypothesis tracker, last published fix, and all buffered range reports are
cleared, so each run begins estimation from scratch (no stale pre-START data).
`/stop` leaves the filter state untouched.

Returns `std_srvs/Trigger`: `success=True` with the acking unit on confirmation,
or `success=False` with a timeout message after `command_timeout_s`.

## Testing without hardware

`owtt_fake_mqtt` simulates the whole acoustic side: a beacon looping a **simple
circle** (`--traj-radius`) and N "buoy" surface units spread on a wide **East-West
baseline ~4x the circle radius** (`--buoy-baseline`) just north of lolo's start,
each **patrolling back and forth** along perpendicular tracks (`--buoy-patrol`,
`--buoy-patrol-period`). The wide baseline keeps the triangulation geometry
well-conditioned. The circle is centred on a configurable offset from the
scenario centre (default **90 m west and 150 m south**). Its telemetry mirrors the beacon's real on-air sentence
(`P;D;C;S;B` = position, depth, svs, speed, bt): depth/svs/speed/bt every report,
and **position only while seeding** — the first `--seed-seconds` (default 30 s)
after each START, then position is dropped (as the real beacon does to save
acoustic bytes).
It publishes JSON range reports in the exact `surface_unit_node` schema to
`<topic_prefix>/<beacon>/range/<unit>`, so you can exercise the inference node
and your map view with no Teensy/modem. It loops until Ctrl+C, and the trajectory
is periodic (each lap starts/ends at the same point).

```bash
# Terminal 1 — fake data (defaults: smarc broker, lolo, 2 buoys, ~1.5 m/s).
# --autostart streams immediately; drop it to drive via the /start /stop services.
ros2 run serial_ping_pkg owtt_fake_mqtt --autostart
# Terminal 2 — the real inference node, same broker/beacon
ros2 launch serial_ping_pkg owtt_inference_node.launch robot_name:=control_center beacon_name:=lolo
# then watch /control_center/owtt_beacon/lolo/estimate (+ estimate_alt, reported) in Foxglove
```

It also **models the command lifecycle**, so the `/start` `/stop` services drive
it just like a real beacon. By default it is **silent until a START**: it
subscribes `<topic_prefix>/<beacon>/cmd`, begins streaming range reports on
START and stops on STOP, and — acting as the beacon — relays an idempotent `OK`
to `…/cmd_ack` (after `--command-ack-delay`, default 0.4 s) so the service call
returns success. So the self-contained test is:

```bash
# Terminal 1 — fake beacon + buoys (silent until /start)
ros2 run serial_ping_pkg owtt_fake_mqtt
# Terminal 2 — inference node (hosts the services)
ros2 launch serial_ping_pkg owtt_inference_node.launch robot_name:=control_center beacon_name:=lolo
# Terminal 3 — drive it (or use a Foxglove Call Service panel)
ros2 service call /control_center/owtt_beacon/lolo/start std_srvs/srv/Trigger   # ranges start flowing
ros2 service call /control_center/owtt_beacon/lolo/stop  std_srvs/srv/Trigger   # ranges cease
```

Command-channel flags:

- `--autostart` — stream immediately without waiting for a START (old behaviour,
for pure inference/visualization tests).
- `--no-command-ack` — still follow the START/STOP lifecycle, but let a **real**
commander + units relay the `OK` (use when testing real surface units against a
fake range stream).
- `--ignore-commands` — ignore the command channel entirely (implies `--autostart`).

Other useful flags: `--num-units 1` (test the **single-receiver range-only EKF**),
`--num-units 3` (test multilateration / unique fix), `--depth 12` (reports slant
range + telemetry depth → exercises the slant→horizontal path), `--seed-count 5`
(beacon broadcasts its true GPS for the first 5 reports → exercises branch-locking
/ EKF bootstrap), `--mqtt-host localhost --mqtt-port 1889` (local mosquitto),
`--loop-period`/`--traj-radius` (circle period/size → beacon speed),
`--traj-offset-east`/`--traj-offset-north` (move the circle centre),
`--buoy-baseline`/`--buoy-patrol`/`--buoy-north-gap` (buoy separation / patrol size / distance north of lolo).
Run `ros2 run serial_ping_pkg owtt_fake_mqtt --help` for the full list.

## Visualization

The inference node publishes plain `sensor_msgs/NavSatFix`, so the default path
is **Foxglove**: open the *Map* panel and add the `estimate`, `estimate_alt`,
`reported`, and the per-receiver `…/receiver/<unit>` topics (the node re-publishes
each surface unit's own GPS from MQTT, so the receivers and the beacon estimate
share one map without any extra ROS plumbing). Foxglove's Map panel
renders over **OpenStreetMap** tiles by default and also supports custom/Mapbox
tile sources (Google's tile API needs a key + has usage terms, so OSM is the
zero-setup choice). RViz `NavSatFix` (rviz_satellite) is an alternative.

No bespoke GUI ships with this package. If you want a standalone web map (e.g.
Leaflet over OSM/Google tiles, subscribing to the same MQTT range reports), it
can be added as a separate, ROS-free viewer.

## Triangulation, scaling & ambiguity

The inference node scales to **any number of receivers** (`min_units` ≥ 2,
default 2):

- **2 receivers:** the two range circles generally meet at two points — a
genuine two-fold ambiguity. The `estimate` topic carries the primary fix
(disambiguated by the motion-model prediction, or `inference.first_fix_prefer`
on the first fix), and with `inference.publish_both` (default on) the mirror
is also published on `estimate_alt` so **both candidates show on the map**.
- **3+ receivers:** it solves a least-squares **multilateration** over *all*
fresh reports (Gauss-Newton, seeded by the disambiguated fix of the
best-separated pair). The fix is unique — no mirror is published.
- **1 receiver:** triangulation is impossible, but a single range still
constrains the beacon to a circle. With `inference.single_receiver` (default on)
the node falls back to a **range-only EKF** — see below.

### Single receiver (range-only EKF)

When only one unit reports, the node runs a constant-velocity **EKF** on state
`[E, N, vE, vN]`: it predicts with the vehicle model (velocity capped at
`inference.max_speed_mps`) and corrects with each measured (depth-corrected)
range to the receiver's current position. It is bootstrapped from a **known
initial position** — `inference.initial_lat`/`initial_lon` if set, else the
beacon's reported GPS (telemetry seed), else the last multi-receiver fix — and
while ≥2 units are available it is kept warm from the triangulated fix so the
hand-off is seamless when units drop out. Tunables: `inference.range_std_m` (R),
`inference.single_init_pos_std_m`/`single_init_vel_std_mps` (P₀),
`inference.process_accel_std_mps2` (Q).

> **Observability caveat:** range-only single-receiver tracking is only
> well-observed when the beacon's *bearing* (as seen from the receiver) changes
> appreciably — i.e. the receiver is reasonably close, the receiver moves, or the
> beacon manoeuvres across the line of sight. The radial (range) direction is
> always observed; the tangential one is not. A target far from a single fixed
> buoy moving in a tight pattern is weakly observable and the cross-range estimate
> can drift. It converges to sub-metre accuracy under good geometry and is best
> treated as a graceful **degraded mode** between multi-receiver fixes.

### Slant vs. horizontal range (depth)

The acoustic OWTT range is a **slant** range to a possibly-submerged beacon, but
the triangulation is 2-D. Each slant range `s` is converted to a horizontal
range `sqrt(s² - d²)` using the beacon depth `d` — taken from telemetry (enable
the `depth` field) or from `inference.assumed_depth_m`. With `d = 0` ranges are
treated as horizontal (the previous behaviour). At short range / large depth the
correction is significant (e.g. `s=50 m, d=30 m → 40 m`).

### Resolving the mirror over time (two-hypothesis tracker)

The mirror reflects the beacon across the **baseline** joining the two units. As
the units move, that baseline rotates, so the **ghost jumps around while the
true position stays put** (or moves smoothly within the ≤2 m/s budget). With
`inference.motion_model` on (default), the node keeps **both branches as
hypotheses**, propagates each with a constant-velocity model capped at
`inference.max_speed_mps`, and scores them by accumulated motion-consistency
(prediction error + an over-speed penalty). The ghost accrues cost and is
demoted to `estimate_alt`; the survivor becomes `estimate`. This also recovers
from a wrong initial lock once the geometry changes (validated: recovers within
~3 epochs after ~24° of baseline rotation), and the CV clamp rejects single bad
fixes (frozen/outlier ranges). Set `motion_model:=false` for a memoryless fix.

### Position seeding (lock the branch instantly)

If the beacon broadcasts its own GPS (telemetry `position`), the tracker locks
onto the branch nearest it (`inference.use_reported_position`, default on). This
pairs with the beacon's `position_seed_count`: include the real GPS in the
**first N broadcasts** (e.g. while surfaced, before diving) to seed the fix, then
drop position to save acoustic bytes and let the converged tracker continue.

### Smooth output (prediction between fixes)

Ranges only arrive about once per second, so a fix published on each measurement
would visibly *jump*. Instead the node hands the latest fix **and its velocity**
(from the winning hypothesis, or the range-only EKF) to a fast publish timer that
re-emits `estimate` every `inference.publish_period_s` (default 0.1 s), dead-
reckoning the position forward along the velocity. The result glides smoothly and
snaps to each new measurement; if reports stop for longer than the freshness
window it stops extrapolating rather than flying off. The `estimate_alt` mirror
is still published at the (slower) update rate.

Reports are keyed by `surface_unit`, and only those within
`inference.freshness_window_s` are used, so units can come and go. A good
`owtt.offset_us` calibration matters: a wrong offset biases every range and
shifts the fix.