# tuper_owtt

One-way-travel-time (OWTT) acoustic ranging. Leaders broadcast their position
and each receiver derives range from the one-way acoustic travel time measured
by a **Teensy 4.1** front-end.

The ROS nodes never talk to the Succorfish modem directly.
`succorfish_driver` owns the Teensy link (115200 baud / `/dev/ttyACM*`, its
`teensy` profile) and the nodes here talk to it over ROS (see
[Talking to the driver](#talking-to-the-driver)). The Teensy does the precise
timing (PPS + OCXO disciplined), relays to/from the modem, and is configured
into one of three modes by a `$Y` command.

---

## Talking to the driver

These nodes do **not** open a serial port. Start the
[`succorfish_driver`](../../../succorfish_driver/README.md) with its **`teensy`**
profile first and keep it in the same namespace as the node:

```bash
# namespace is that node's robot_name
ros2 launch succorfish_driver succorfish_driver.launch profile:=teensy namespace:=stick_1
```

Everything the nodes send/receive travels over the driver's relative ROS
interface (from `succorfish_msgs/Topics`):

| Name | Type | Direction | Use |
|------|------|-----------|-----|
| `succorfish/tx` | `std_msgs/String` | node → driver | raw outbound command, e.g. `$Y…` (driver appends the terminator) |
| `succorfish/rx` | `succorfish_msgs/SerialLine` | driver → node | inbound **text** lines (`#A…`, printable `#B…`, `#I…`) |
| `succorfish/rx_bytes` | `succorfish_msgs/SerialFrame` | driver → node | every inbound frame as bytes (binary `#B`/`#U` live here) |
| `succorfish/tx_bytes` | `succorfish_msgs/SerialFrame` | node → driver | raw UART bytes, no terminator |
| `succorfish/connected` | `std_msgs/Bool` (latched) | driver → node | link up/down |
| `succorfish/send_command` | `succorfish_msgs/SendCommand` (service) | node ↔ driver | synchronous request/response |

---

## Data flow

```
            ROS (leader)                              ROS (follower / receiver)
 ┌───────────────────────────────┐            ┌────────────────────────────────────┐
 │ smarc/latlon                  │            │  owtt/m<modem_id>/latlon (pos)     │
 │            │ (tf base→modem)  │            │  owtt/m<modem_id>/range  (range)   │
 │            ▼                  │            │            ▲          ▲            │
 │     owtt_leader_node          │            │      owtt_follower_node            │
 └────────────┬──────────────────┘            └────────────┬───────────────────────┘
   $YT… (cfg) │ $K + DCCL Pose                $YR (cfg)    │ reads #B + #I
              │ 115200                                     │ 115200
        ┌─────▼──────┐                                  ┌────▼───────┐
        │  Teensy 4.1│  ⇄  Succorfish  (acoustic)  ⇄   │ Teensy 4.1 │
        │ (PPS/OCXO) │                                  │  (timing)  │
        └────────────┘                                  └────────────┘
```

- **Leader:** reads its modem's lat/lon from tf (`<robot_name>/modem_link` in
  the `utm_<zone>_<band>` frame, through smarc_georef_cpp's `GeorefUtils`),
  packs DCCL `Pose` (id 125) on the host, and feeds `$K<nn><bytes>`
  to the Teensy. It pushes one again in the moment before the key, so the
  bytes on the air are the position then. The Teensy stores those bytes and
  broadcasts `$B…` (timestamp envelope + application) on the PPS schedule.
- **Follower:** reads the relayed `#B` (DCCL Pose after the envelope) and
  the Teensy's one-way time delta `#I<delta_us>`,
  converts the delta to a range, and republishes position + range.

Range conversion:

```
range_m = (delta_us - offset_us) * 1e-6 * sound_velocity
```

`offset_us` is this clock against the leaders' shared PPS, one number for
every leader. The follower learns it (`owtt.auto_calibrate`), by default from
the NM3 ping (`owtt.calib_truth: ping`): `owtt.ping_modem_ids` lists every follower
that sends `$P`, this one included, the same list on each of them. Sorted, this
modem's index is its turn, so one follower pings every leader slot and several
followers never share one. In its turn it pings the
next known leader whose exchange fits before the next broadcast, `$P<id>`.
The NM3 answers `#R<id>T<ticks>`, the one-way flight in 31.25 µs counts, and
`offset = delta - flight` with the delta interpolated to the ping's time from
that leader's broadcasts before and after it. Samples from every leader go in
the one window. No GPS, tf or odometry goes in, and sound speed only gates the
range rate, so LoLo can calibrate too. A ping sample is dropped when the range
changes faster than 1 m/s, or the closer is later than the first key after
the modem's 4 s ping timeout. A miss does not clear the samples already in. Once the offset
locks, it pings every seventh of its own turns and only logs the drift. With
`owtt.calib_truth: gps` each sample is instead the delta less the GPS range
between the two modems, while this vehicle's hAcc is good.

---

## Teensy serial protocol

The config command is `$Y<own_id(3)><mode><args>`, where `own_id` is the modem
address to set on this node.

| Direction | Message | Meaning |
|-----------|---------|---------|
| host → Teensy | `$Y<own_id>R` | configure as **receiver** (forced non-broadcasting follower); e.g. `$Y101R` |
| host → Teensy | `$Y<own_id>T<listen_id(3)><epochs>s` | configure as **transmitter**; e.g. `$Y042T0001s` (listen `000` = go first, every 1 epoch), `$Y042T0074s` (wait to hear modem `007`, every 4 epochs) |
| host → Teensy | `$Y<own_id>W` | configure as **wire** (transparent passthrough; Teensy "switched off"); e.g. `$Y007W` |
| host → Teensy | `$K<nn><payload>` | store opaque telemetry (stick GPS is host-packed DCCL Pose); Teensy broadcasts as-is on the PPS schedule |
| host → Teensy | `$G<lat>,<lon>` | ASCII GPS store (firmware still accepts it; the OWTT leader does not send it) |
| host → Teensy | *(any classic Succorfish cmd)* | passed straight through to the modem |
| Teensy → modem | `$Bnn<envelope><payload>` | automatic scheduled broadcast of the stored `$K` or `$G` bytes |
| Teensy → host | `#B<modem(3)><nn(2)><data>` | relayed broadcast (envelope + DCCL, or an ASCII control word) |
| Teensy → host | `#I<delta_us>` | one-way travel-time delta, sent right after a timed modem line |

The driver appends `\r\n` to every text command (its own `command_terminator` setting).

On a valid `$Y`, the Teensy negotiates the new modem address with the modem
(`$A<own_id>` → `#A<own_id>`) and rejects host commands with `BUSY` until it is
confirmed; the new config is only applied on confirmation.

### Wire-safe shutdown

Both nodes **always reset the Teensy to wire mode (`$Y<id>W`) on exit** — clean
shutdown, Ctrl-C, an unhandled crash, or SIGTERM. The `succorfish_driver` owns
the port, so this is covered by **two complementary mechanisms**, whichever
process dies first. A node that dies while it is still being built (a crash
or SIGTERM in its startup) has only the second:

1. **Node-side (node exits, driver stays up).** `common/spin.py` (`run_node`)
   disables rclpy's default signal handlers and drives the node from a manual
   spin loop, then calls the node's `to_wire_mode`, so on a signal the
   wire-mode command is **published to the driver** (`$Y<id>W` on
   `succorfish/tx`) and flushed *before* the context is torn down.
2. **Driver-side (driver exits, or both are torn down together).** At startup the
   node **registers** `$Y<id>W` with the driver via
   `DriverClient.register_shutdown_command(...)` (a latched publish to
   `succorfish/shutdown_command`). The driver replays that command to the wire as
   the last thing it does before closing the port. Since this is registered up
   front, there is **no shutdown race** — the driver, the guaranteed last holder
   of the open port, always delivers it.

So the Teensy is left as a tame wire, ready for the next run, no matter the
shutdown ordering. (Only `SIGKILL` / power loss can bypass this. If the driver
was never up, there is no port to reset in the first place.) The driver itself
stays protocol-agnostic — it just replays the opaque string the node registered.

---

## Nodes & topics

### `owtt_leader_node` (transmitter)

| Direction | Topic | Type | Notes |
|-----------|-------|------|-------|
| Subscribe | `smarc/latlon` (`smarc_msgs` `POS_LATLON_TOPIC`, in the `robot_name` namespace) | `geographic_msgs/GeoPoint` | GPS liveness only: pushes stop after `leader.max_position_age_s` of silence |
| Subscribe | `smarc/depth` (`DEPTH_TOPIC`) | `std_msgs/Float32` | depth (+down) packed into the Pose when a sample has arrived |
| tf | `<robot_name>/modem_link` (`serial_ping_interfaces` `Links.MODEM_LINK`) in `utm_<zone>_<band>` | | modem position |
| Driver out | `$K<nn><dccl pose>` on `succorfish/tx_bytes` | `succorfish_msgs/SerialFrame` | modem position, packed as DCCL Pose + CRC-8 ([proto/README.md](../../proto/README.md)) |

On startup it sends `$Y<own_id>T…` and then **waits for `#Y,OK,<own_id>`**
before sending any `$K` — the Teensy only applies the new config once confirmed.

The modem position is the `<robot_name>/modem_link` origin converted to lat/lon
by `GeorefUtils`, so the lever arm from the GPS antenna and the vehicle's
orientation are whatever the tf tree says. Until tf has the utm frame and the
modem link, the leader warns (throttled) and pushes nothing.

### `owtt_follower_node` (receiver)

| Direction | Topic | Type | Notes |
|-----------|-------|------|-------|
| Subscribe | `smarc/sound_velocity` (`SOUND_VELOCITY_TOPIC`) | `std_msgs/Float64` | live sound speed in m/s; `owtt.default_sound_velocity` until one arrives |
| Subscribe | `smarc/depth` (`DEPTH_TOPIC`) | `std_msgs/Float32` | GPS auto-cal only: own depth (+down) for the slant range; 0 (at the surface) until one arrives |
| Subscribe | `smarc/odom` (`ODOM_TOPIC`) | `nav_msgs/Odometry` | GPS auto-cal only: own horizontal accuracy, `sqrt(cov_xx + cov_yy)` of the pose covariance (on a stick the u-blox receiver's; on LoLo the INS's, all zero for now, so LoLo stays on the configured offset); with none, all zero, or older than 2 s there is no auto-cal |
| tf | `<robot_name>/modem_link` in `utm_<zone>_<band>` | | GPS auto-cal only: own modem position; samples are skipped until it is available |
| Publish | `owtt/m<modem_id>/latlon` (`OWTT_LEADER_LATLON_TOPIC`) | `GeoPoint` | reconstructed leader position |
| Publish | `owtt/m<modem_id>/range` (`OWTT_LEADER_RANGE_TOPIC`) | `std_msgs/Float32` | OWTT-derived range in metres |

All names are relative to the `robot_name` namespace the launch puts the node
in. The `owtt/...` templates are in `serial_ping_interfaces/msg/Topics`.

Each `#I` delta is paired with the immediately preceding `#B` broadcast to know
which leader it belongs to.

---

## Parameters

Each default is in the node. The launch files take the values an operator
changes in the field as arguments; any other parameter can still be set with
`--ros-args -p`.

### Common (Teensy)

> The serial device and baudrate are **not** configured here anymore — they live
> on the `succorfish_driver` (`teensy` profile). Launch the driver for the port.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `teensy.own_modem_id` | `101` (follower) / `007` (leader) | this node's own modem address, set via `$Y<own_id><mode>` |
| `teensy.mode` | `receiver` / `transmitter` | per-node; set to `wire` for a passive transparent run |

### `owtt_leader_node`

| Parameter | Default | Description |
|-----------|---------|-------------|
| `teensy.listen_for_modem_id` | `000` | modem id to wait for before broadcasting (`000` = go first) |
| `teensy.broadcast_interval_s` | `4` | broadcast cadence in PPS/holdover epochs (1..3600) |
| `robot_name` | (empty, required) | tf prefix of this vehicle's links; the modem frame is `<robot_name>/modem_link` |
| `leader.send_period_s` | `1.0` | how often to push a DCCL Pose (`$K`) between keys. The pose the modem sends is pushed again in the 0.2 s before the key |

> The tf tree needs one `utm_<zone>_<band>` frame above `<robot_name>/modem_link`.

### `owtt_follower_node`

| Parameter | Default | Description |
|-----------|---------|-------------|
| `owtt.offset_us` | `78076.0` | offset subtracted from every delta (µs) until the one auto-cal locks |
| `owtt.auto_calibrate` | `true` | learn the one `offset_us` from every leader |
| `owtt.calib_truth` | `ping` | what auto-cal measures against: `ping` (the NM3 ping, no GPS) or `gps` (the GPS range between the modems) |
| `owtt.ping_modem_ids` | (empty) | followers that send `$P`, this one included, the same list on every follower; required when `owtt.calib_truth` is `ping` |
| `owtt.calib_min_samples` | `5` | accepted samples in the one lock window; a miss does not clear them |
| `owtt.calib_max_hacc_m` | `0.5` | GPS auto-cal takes a sample only while this vehicle's own horizontal accuracy (m, from `smarc/odom`) is under this, so a float fix that is metres off but steady never calibrates. Leader and follower may move: each sample stands on its own. The leader's accuracy is not in its broadcast yet, so only this end is checked |
| `owtt.calib_max_offset_mad_us` | `100.0` | auto-cal locks only once the last `owtt.calib_min_samples` offsets agree within this (µs, 1.4826 · MAD, so most of them agreeing is enough); the lock log gives the MAD (and hAcc for GPS) |
| `owtt.default_sound_velocity` | `1500.0` | sound speed (m/s) until `smarc/sound_velocity` publishes one |
| `acoustic.broadcast_interval_s` | `4` | seconds between leader broadcasts on the air (bringup passes 2 with two leaders); the first `$Y` and each retry keep out of each, with 1 s clear before the next |
| `acoustic.broadcast_offset_s` | `0.0` | seconds after a UTC second divisible by the interval that a leader broadcast starts |

How long each broadcast keeps the modems busy is not a parameter. It is the vendor air time of the longest leader frame heard in the last four periods, plus the key delay and a short margin: 0.745 s for a locked 24-byte pose, 0.858 s for a 33-byte holdover one, and the holdover length until a leader frame is heard.

The follower does not take a leader list. The first broadcast from a modem opens `owtt/m<modem_id>/latlon` and `owtt/m<modem_id>/range` (for example `/lolo/owtt/m067/range`). A later modem does the same. The id is the three-digit address on the `#B` frame. The `m` is there because a ROS topic name cannot start with a digit.

---

## Dependencies

- ROS 2 (rclpy), `geographic_msgs`, `sensor_msgs`, `std_msgs`, `tf2_ros`
- `smarc_msgs` (vehicle topic names) and `serial_ping_interfaces` (this package's topic names)
- `succorfish_driver` / `succorfish_msgs` — the serial bridge these nodes talk to
  (run the driver's `teensy` profile)
- A Teensy 4.1 front-end on the serial port (owned by the driver), bridging to a
  Succorfish modem.

---

## One-shot serial commands (`teensy_cmd`)

Sometimes you just want to fire a single command at the Teensy/modem — set wire
mode, provision a modem id, send a ping or a broadcast — **without running a
node**. `teensy_cmd` does exactly that through the running `succorfish_driver`
over the `succorfish/send_command` service. It writes the command (the driver
appends the terminator), optionally collects the reply for a few seconds,
prints it, and exits. Safe to run while the driver and other nodes are live.

The driver must be running. To target a specific driver, launch the tool in the
same namespace (e.g. `--ros-args -r __ns:=/teensy`).

It accepts **any raw command string**; the `--wire / --receiver / --transmitter`
flags are optional convenience builders that just assemble the `$Y…` string for
you.

```bash
# Provision wire mode + modem id 101 (raw string, or the convenience flag)
ros2 run serial_ping_pkg teensy_cmd '$Y101W'
ros2 run serial_ping_pkg teensy_cmd --wire --id 101

# Build other $Y configs without remembering the format
ros2 run serial_ping_pkg teensy_cmd --receiver --id 101
ros2 run serial_ping_pkg teensy_cmd --transmitter --id 042 --listen 007 --epochs 4

# Any arbitrary command — ping, broadcast, classic Succorfish, etc.
ros2 run serial_ping_pkg teensy_cmd '$P002'
ros2 run serial_ping_pkg teensy_cmd '$B05HELLO'

# Send raw (no terminator), wait longer for a reply, or skip reading entirely
ros2 run serial_ping_pkg teensy_cmd '$P002' --no-terminator
ros2 run serial_ping_pkg teensy_cmd '$P002' --read 3
ros2 run serial_ping_pkg teensy_cmd '$Y101W' --read 0

# Target a namespaced driver
ros2 run serial_ping_pkg teensy_cmd '$P002' --ros-args -r __ns:=/teensy
```

| Option | Default | Description |
|--------|---------|-------------|
| `command` (positional) | — | raw command string, e.g. `$Y101W`, `$P002`, `$B05HELLO` |
| `--no-terminator` | off | ask the driver not to append its line terminator |
| `--read` | `1.5` | seconds to collect and print reply lines (`0` = don't read) |
| `--connect-timeout` | `5.0` | seconds to wait for the driver's `SendCommand` service |
| `--wire` / `--receiver` / `--transmitter` | — | build a `$Y<id><mode>` command instead of a raw string |
| `--id` | `101` | own modem id for the builder flags |
| `--listen` | `000` | transmitter: modem id to wait for (`000` = go first) |
| `--epochs` | `1` | transmitter: broadcast cadence in epochs (1..3600) |

> The serial device/baud are set on the driver, not here. If the driver isn't
> running, `teensy_cmd` reports the service is unavailable and exits non-zero.

---

## Launch

> Launch **argument** names differ from the internal parameter names (e.g. the
> launch arg `own_modem_id` → `teensy.own_modem_id`; `robot_name` is both the
> node's namespace and its `robot_name` parameter). Use the launch-argument names below on the command
> line. A parameter you do not set keeps the default in the node's code; set
> any parameter without a launch argument with `--ros-args -p`.

### Leader (transmitter) — the arguments you usually set

```bash
ros2 launch serial_ping_pkg owtt_leader_node.launch \
    robot_name:=stick_1 \
    own_modem_id:=007 \
    listen_for_modem_id:=000 \
    broadcast_interval_s:=4 \
    send_period_s:=1.0 \
    mode:=transmitter
```

> The baud comes from the `succorfish_driver` profile (`teensy`). With
> `start_driver:=true`, `serial_port:=` sets the driver's port, e.g. a
> `/dev/serial/by-id/…` path (LoLo's Teensy is on an FTDI); empty keeps the
> profile's default.

| Arg | Default | Notes |
|-----|---------|-------|
| `own_modem_id` | `007` | this leader's modem address → `$Y007T…` |
| `listen_for_modem_id` | `000` | `000` = go first; else wait to hear this modem id |
| `broadcast_interval_s` | `4` | broadcast cadence in PPS/holdover epochs (1..3600) |
| `robot_name` | (required) | node and driver namespace, and the tf prefix of `modem_link`; GPS is `smarc/latlon` in it. |
| `send_period_s` | `1.0` | how often a Pose is pushed between keys; the one on the air is pushed again in the 0.2 s before the key |
| `mode` | `transmitter` | `transmitter` or `wire` (passive passthrough) |
| `serial_port` | (empty) | driver port with `start_driver:=true`; empty = the profile's default |
| `max_position_age_s` | `5.0` | stop `$K` if `smarc/latlon` has been silent this long |
| `payload_ttl_epochs` | `1` | Teensy `$ZPAYLOADTTL`: expire a stored `$K` after this many PPS epochs (0 = never) |
| `start_driver` | `false` | also launch `succorfish_driver` in `driver_namespace` |
| `driver_profile` | `teensy` | `teensy` (115200/ttyACM) or `succorfish` (9600/ttyUSB) |
| `driver_namespace` | `robot_name` | namespace of that driver |
| `use_sim_time` | `false` | run on `/clock` |

### Follower (receiver) — the arguments you usually set

```bash
ros2 launch serial_ping_pkg owtt_follower_node.launch \
    owtt_offset_us:=78076.0 \
    auto_calibrate:=true \
    calib_truth:=ping \
    ping_modem_ids:=101 \
    calib_max_hacc_m:=0.5 \
    calib_max_offset_mad_us:=100.0 \
    robot_name:=lolo \
    default_sound_velocity:=1500.0 \
    own_modem_id:=101 \
    mode:=receiver
```

> The baud comes from the `succorfish_driver` profile (`teensy`). With
> `start_driver:=true`, `serial_port:=` sets the driver's port, e.g. a
> `/dev/serial/by-id/…` path (LoLo's Teensy is on an FTDI); empty keeps the
> profile's default.

| Arg | Default | Notes |
|-----|---------|-------|
| `owtt_offset_us` | `78076.0` | offset subtracted from every delta (µs) until the one auto-cal locks |
| `auto_calibrate` | `true` | `owtt.auto_calibrate` |
| `calib_truth` | `ping` | `owtt.calib_truth` |
| `ping_modem_ids` | (empty) | followers that send `$P`, this modem included; required when `calib_truth` is `ping` |
| `calib_max_hacc_m` | `0.5` | `owtt.calib_max_hacc_m` |
| `calib_max_offset_mad_us` | `100.0` | `owtt.calib_max_offset_mad_us` |
| `robot_name` | (required) | node and driver namespace, where it reads `smarc/sound_velocity`, and the tf prefix of its `modem_link` for GPS auto-cal |
| `default_sound_velocity` | `1500.0` | sound speed (m/s) until `smarc/sound_velocity` publishes one |
| `own_modem_id` | `101` | this receiver's modem address → `$Y101R` |
| `mode` | `receiver` | `receiver` or `wire` (passive passthrough) |
| `serial_port` | (empty) | driver port with `start_driver:=true`; empty = the profile's default |
| `broadcast_interval_s` | `4` | seconds between leader broadcasts; `$Y` retries keep out of each one |
| `broadcast_offset_s` | `0.0` | seconds after a UTC second divisible by `broadcast_interval_s` that a leader broadcast starts |
| `ignore_pps_after_s` | `0` | holdover: seconds after which the Teensy ignores PPS (0 = never) |
| `sound_velocity_robot` | (empty) | whose `smarc/sound_velocity` to read; empty = this robot |
| `start_driver` | `false` | also launch `succorfish_driver` in `driver_namespace` |
| `driver_profile` | `teensy` | `teensy` (115200/ttyACM) or `succorfish` (9600/ttyUSB) |
| `driver_namespace` | `robot_name` | namespace of that driver |
| `driver_backend` | `serial` | `serial` (real port) or `test` |
| `use_sim_time` | `false` | run on `/clock` |

### Common recipes

```bash
# One driver per vehicle, in that vehicle's namespace.
ros2 launch succorfish_driver succorfish_driver.launch profile:=teensy namespace:=stick_3
ros2 launch serial_ping_pkg owtt_follower_node.launch robot_name:=stick_3 ping_modem_ids:=101

ros2 launch succorfish_driver succorfish_driver.launch profile:=teensy namespace:=leader1
ros2 launch serial_ping_pkg owtt_leader_node.launch robot_name:=leader1

# Real bring-up over a non-default port (the config file owns port/baud now;
# copy succorfish_driver/config/teensy.yaml, edit serial.port, and pass it in):
#   ros2 launch succorfish_driver succorfish_driver.launch \
#       profile:=teensy config_file:=/abs/path/to/my_teensy.yaml
ros2 launch serial_ping_pkg owtt_leader_node.launch robot_name:=leader1

# Leader, broadcast every 4 epochs, faster GPS push to the Teensy
ros2 launch serial_ping_pkg owtt_leader_node.launch \
    robot_name:=leader1 broadcast_interval_s:=4 send_period_s:=0.5

# Second leader: only starts broadcasting after hearing modem 007
ros2 launch serial_ping_pkg owtt_leader_node.launch \
    robot_name:=sam own_modem_id:=011 listen_for_modem_id:=007

# Follower. Each heard modem publishes owtt/m<modem_id>/latlon and range.
ros2 launch serial_ping_pkg owtt_follower_node.launch \
    robot_name:=stick_3 owtt_offset_us:=12345.0 ping_modem_ids:=101

# "Switch off" the Teensy and talk to the modem transparently (either node)
ros2 launch serial_ping_pkg owtt_follower_node.launch robot_name:=stick_3 mode:=wire
ros2 launch serial_ping_pkg owtt_leader_node.launch robot_name:=stick_1 mode:=wire
```

> To stop either node, press **Ctrl-C**. The node publishes `$Y<id>W` before it exits.
