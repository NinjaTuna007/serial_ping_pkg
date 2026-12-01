# acoustic_relay

Relay a robot's navigation state to other robots over the acoustic modem. One
vehicle **broadcasts** its position (lat/lon/depth/heading) as a compact `$B`
frame; one **receiver** per relayed vehicle decodes that vehicle's frames and
republishes its position (and depth/heading) on the smarc topics of its relay
namespace (`/relay_lolo/smarc/latlon`).

This is a thin, transparent relay over a raw Succorfish modem (9600 baud) — it
does no ranging itself; it just moves SMARC nav data across the acoustic link.

---

## Nodes / executables

| Executable | Source | Role |
|------------|--------|------|
| `smarc_pos_broadcast_node` | `smarc_pos_broadcast_node.py` | Subscribes to one robot's SMARC nav topics and broadcasts a `$B` position frame on each fresh fix. |
| `smarc_pos_receiver_node` | `smarc_pos_receiver_node.py` | Reads `#B` frames from one modem id and republishes that vehicle's position in its namespace. |

Pure wire-format logic lives in `pos_protocol.py` (`build_pos_broadcast`,
`parse_pos_broadcast`) and is unit-tested in `test/test_acoustic_relay.py`.

### Serial wire format

```
broadcast out: $B<nn><lat>,<lon>[,<depth>[,<heading>]]     (nn = payload length)
receive in:    #B<modem-id(3)><nn><lat>,<lon>[,<depth>[,<heading>]]\r\n
```

Depth goes out once the vehicle has published it. Heading goes out only after a depth has arrived; a heading on its own stays off the frame. Until then the frame carries lat/lon, or lat/lon/depth.

Lat/lon are 7 decimal places (~1 cm), depth is centimetres (`DDD.DD`), heading
is integer degrees. Defaults live in `serial_ping_pkg.common.ascii_on_air`.
This path stays **ASCII digits** (not DCCL); see
[`proto/README.md`](../../proto/README.md).

---

## Running it

> **Serial link is owned by the driver.**
> [`succorfish_driver`](../../../succorfish_driver/README.md) owns the modem
> and must be running. Nodes talk to it over ROS via `DriverClient`
> (`serial_ping_pkg/common/driver_client.py`):
> outbound `$B` frames go to `succorfish/tx`, inbound lines arrive on
> `succorfish/rx`. These names are relative, so the node and driver line up when
> they share a namespace. The link profile (9600-baud `/dev/ttyUSB*` Succorfish
> vs 115200-baud `/dev/ttyACM*` Teensy) is chosen by which driver config you
> launch, not by these nodes.

### Broadcaster

```bash
ros2 launch serial_ping_pkg smarc_pos_broadcast_node.launch \
  robot_name:=lolo start_driver:=true
```

Runs in the `robot_name` namespace and subscribes to `smarc/latlon`,
`smarc/depth`, and `smarc/heading` there (`/lolo/smarc/latlon` and so on);
broadcasts over the modem (rate-limited to ~once every 3 s). The driver goes in
the same namespace (`driver_namespace` defaults to `robot_name`).

### Receiver — one per relayed vehicle

Each receiver runs in its relay agent's namespace and republishes the frames
from one modem. Several receivers share one modem, so one driver: the first
receiver starts it, and every receiver names its namespace.

```bash
ros2 launch serial_ping_pkg smarc_pos_receiver_node.launch \
  robot_name:=relay_lolo modem_id:=007 \
  start_driver:=true serial_port:=/dev/ttyUSB0 driver_namespace:=acoustic_relay
ros2 launch serial_ping_pkg smarc_pos_receiver_node.launch \
  robot_name:=relay_sam modem_id:=111 driver_namespace:=acoustic_relay
```

`modem_id` is zero-padded to three digits on use. A frame from another modem
is left to that vehicle's receiver. Bare run:
`ros2 run serial_ping_pkg smarc_pos_receiver_node --ros-args -r __ns:=/relay_lolo -p modem_id:=7`
(driver in the same namespace).

---

## Parameters

Each parameter's default is in the node; the launch args above set the ones a
vehicle changes.

### `smarc_pos_broadcast_node`

No parameters. The launch arg `robot_name` is the node's namespace.

### `smarc_pos_receiver_node`

| Parameter | Launch arg | Default | Notes |
|-----------|-----------|---------|-------|
| `modem_id` | `modem_id` | `007` | modem whose frames this receiver relays |
| `use_sim_time` | `use_sim_time` | `false` | standard ROS sim-time flag |

Launch-only args: `robot_name` (namespace, default `relay_lolo`),
`driver_namespace` (where the shared driver runs, default `robot_name`),
`start_driver`, `driver_profile`, `serial_port`.

---

## Topics

All names are relative to the node's namespace.

`smarc_pos_broadcast_node`
- Subscribes: `smarc/latlon` (`geographic_msgs/GeoPoint`),
  `smarc/depth` and `smarc/heading` (`std_msgs/Float32`).
- Publishes: none (each `$B` frame is sent to the driver via `DriverClient.write`
  onto `succorfish/tx`).

`smarc_pos_receiver_node`
- Subscribes: `succorfish/rx` (`succorfish_msgs/SerialLine`) via `DriverClient`,
  remapped by the launch into `driver_namespace`.
- Publishes: `smarc/latlon` (`geographic_msgs/GeoPoint`), and `smarc/depth` /
  `smarc/heading` (`std_msgs/Float32`) when the frame carries them.
