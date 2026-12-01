# common

Pieces shared by the OWTT, beacon and relay stacks: the driver client, the DCCL
codec, and the acoustic command node. Everything talks to the modem through
`succorfish_driver` over ROS.

> Driver requirement: a `succorfish_driver` node must be running. These nodes
> reach it through the relative names `succorfish/tx` (`std_msgs/String`, raw
> outbound command — the driver appends the line terminator), `succorfish/rx`
> (`succorfish_msgs/SerialLine`, inbound text lines), `succorfish/tx_bytes` and
> `succorfish/rx_bytes` (`succorfish_msgs/SerialFrame`, raw UART bytes for binary
> `$B`/`$U`), `succorfish/connected`
> (`std_msgs/Bool`, latched link state) and the `succorfish/send_command`
> service (`succorfish_msgs/SendCommand`, synchronous write-and-wait-for-reply).
> Because the names are relative, a node lines up with its driver when they
> share a namespace. The driver also picks the serial profile (9600-baud
> `/dev/ttyUSB*` Succorfish or 115200-baud `/dev/ttyACM*` Teensy) via the config
> you launch. See [`succorfish_driver`](../../../succorfish_driver/README.md).

A thin helper, `serial_ping_pkg/common/driver_client.py` (`DriverClient`),
wraps these topics/service for every node in the package.

Shared, hardware-free wire-format helpers:

| File | Role |
|------|------|
| [`ascii_on_air.py`](ascii_on_air.py) | ASCII decimal catalog (relay `$B`) |
| [`dccl_codec.py`](dccl_codec.py) | libdccl `pack`/`unpack` + CRC-8-ATM |
| [`dccl_acoustic_pb2.py`](dccl_acoustic_pb2.py) | generated stubs, do not edit |
| [`../../proto/dccl_acoustic.proto`](../../proto/dccl_acoustic.proto) | DCCL schema |
| [`acoustic_command.py`](acoustic_command.py) | DCCL `Command` frame and its accept rules |
| [`broadcast_slot.py`](broadcast_slot.py) | `BroadcastSlot` and `quiet_at`: when the leader's broadcast keeps the modems busy |
| [`geo.py`](geo.py) | `geodesic_m`, `offset_latlon` and its inverse `enu_from_latlon` on WGS84 (GeographicLib) |

See [`proto/README.md`](../../proto/README.md) for the codec map (ASCII digits
vs packed DCCL bits). The driver `tx` vs `tx_bytes` table is the UART pipe,
not that codec.

---

## `acoustic_cmd_node`

Sends and receives addressed acoustic commands (DCCL `Command`, one-shot `$B`).
Bringup starts one per stick, beside the driver:

```bash
ros2 launch serial_ping_pkg acoustic_cmd.launch robot_name:=stick_3 own_modem_id:=003
```

Services, in the node's namespace:

| Service | Type | What it does |
|---------|------|--------------|
| `acoustic_command` | `serial_ping_interfaces/AcousticCommand` | Send `abort`, `abort_all`, `enough`, `enough_task`, `start_telemetry` or `stop_telemetry` to a modem and wait for its `OK` (`abort_all` is shouted and not acked). |

On receipt, a command addressed to this modem is acted on and acked:
`ABORT` publishes `smarc/abort`, `ENOUGH` publishes the WARA-PS `signal-unit`
`$enough` on `waraps/tst/command`, `ENOUGH_TASK` sends `signal-task` `$enough`
for the running task on `waraps/exec/command`, and with `handle_telemetry` set,
telemetry start/stop goes to the beacon on `acoustic_telemetry`.
`allowed_senders` limits who may command this vehicle. See the module docstring
for the details.

Every frame it sends waits until the leader's broadcast is over, with a second
of quiet ahead
(`acoustic.broadcast_interval_s` 4, `acoustic.broadcast_offset_s` 0.0;
bringup passes the combined interval, 2 with two leaders), then waits about a
second for the modem's `$B<nn>` echo. How long a broadcast keeps the modems
busy follows the longest leader frame heard in the last four periods: 0.745 s
for a locked 24-byte pose, 0.858 s for a 33-byte holdover one. Until a leader
frame is heard, and on a leader, which does not hear its own, it is the
holdover length. The service reply says how many sends the modem took.
