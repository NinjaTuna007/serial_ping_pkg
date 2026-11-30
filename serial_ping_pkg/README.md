# serial_ping_pkg

Underwater acoustic communication and ranging with Succorfish Delphis / NM3
modems (and a Teensy 4.1 front-end for one-way travel time): one-way ranging,
beacon telemetry and triangulation, acoustic commands, and position relay.

Each scenario has its own code, config, launch files, and README, sharing one
`ament_python` package.

---

## One-way travel time (Teensy)

A leader broadcasts its position. Each receiver gets the range from the
one-way acoustic travel time, timed by a Teensy 4.1 (PPS + OCXO). The position
on air is a packed DCCL `Pose`. Start here:
[`tuper_owtt`](serial_ping_pkg/tuper_owtt/README.md). Beacon telemetry on the
same front-end is [`owtt_beacon`](serial_ping_pkg/owtt_beacon/README.md).

---

## Sub-packages

| Sub-package | What it does | README |
|-------------|--------------|--------|
| `common` | Driver client, DCCL codec, and the acoustic command node shared by the stacks below. | [serial_ping_pkg/common/README.md](serial_ping_pkg/common/README.md) |
| `acoustic_relay` | Relay a robot's position over the modem: one node broadcasts, others receive and republish per robot. | [serial_ping_pkg/acoustic_relay/README.md](serial_ping_pkg/acoustic_relay/README.md) |
| `tuper_owtt` | One-way travel time with a PPS/OCXO-disciplined Teensy front-end. Position on air is DCCL `Pose`. | [serial_ping_pkg/tuper_owtt/README.md](serial_ping_pkg/tuper_owtt/README.md) |
| `owtt_beacon` | OWTT beacon telemetry (DCCL) + surface-unit reception + MQTT-fed triangulation. | [serial_ping_pkg/owtt_beacon/README.md](serial_ping_pkg/owtt_beacon/README.md) |

Shared config loading lives in `serial_ping_pkg/utils.py`. Nodes talk to the
modem through `succorfish_driver` via `serial_ping_pkg/common/driver_client.py`
(`DriverClient`) — they don't open the serial port themselves.

Every position the nodes publish (`GeoPoint`, `NavSatFix`) carries its
altitude up from the sea surface, not the WGS84 ellipsoid: a vehicle at depth
d is at -d, and an unknown depth is 0.

---

## Talking to the modem (the driver)

The physical link (Succorfish modem or Teensy front-end) is owned by
[`succorfish_driver`](../succorfish_driver/README.md). Nodes here talk to it
over a small ROS interface (names from `succorfish_msgs/Topics`, relative so
they line up by namespace):

| Name | Type | Direction | Use |
|------|------|-----------|-----|
| `succorfish/tx` | `std_msgs/String` | node → driver | raw outbound command (driver appends the terminator) |
| `succorfish/rx` | `succorfish_msgs/SerialLine` | driver → nodes | inbound **text** lines (printable `#B`/`#U` included) |
| `succorfish/tx_bytes` | `succorfish_msgs/SerialFrame` | node → driver | raw UART bytes, no terminator (binary `$B`/`$U`) |
| `succorfish/rx_bytes` | `succorfish_msgs/SerialFrame` | driver → nodes | every inbound frame as bytes |
| `succorfish/connected` | `std_msgs/Bool` (latched) | driver → nodes | link up/down |
| `succorfish/send_command` | `succorfish_msgs/SendCommand` (service) | node ↔ driver | synchronous request/response (write + wait for a reply matching a regex within a timeout) |

Those `tx` / `tx_bytes` rows are the **UART pipe** (text line vs raw bytes,
including a payload that contains `0x0A`). How a float is written *inside* the
acoustic blob — glyphs `14.2334` vs packed DCCL bits — is
[`proto/README.md`](proto/README.md).

The package's own topic names are constants in `serial_ping_interfaces/msg/Topics`
and the vehicle topics come from `smarc_msgs/Topics`. All are relative: each
launch puts its node in the `robot_name` namespace, so `smarc/latlon` is
`/<robot_name>/smarc/latlon`. Templates such as `owtt/m{modem_id}/range` are
filled at the call site. No node takes a topic name as a parameter.

So **start the driver first**, picking the profile that matches your hardware —
`profile:=succorfish` (9600-baud `/dev/ttyUSB*`) or `profile:=teensy`
(115200-baud `/dev/ttyACM*`) — and keep node + driver in the same namespace.
See the [driver README](../succorfish_driver/README.md) for its parameters and
the two config profiles.

For a quick single-node run, `owtt_leader_node`, `owtt_follower_node`,
`owtt_beacon_node`, `owtt_surface_unit_node` and the two relay launches accept
`start_driver:=true`, which brings up a co-located `succorfish_driver` (right
profile and namespace for that node) so you don't have to launch it yourself. Leave it `false` (the default) in
multi-node setups and run **one** shared driver separately — otherwise each launch
would spawn its own driver all contending for the one serial port. The
`driver_profile` and `driver_namespace` args let you override the picked profile
or namespace.

---

## Layout

```
serial_ping_pkg/
├── proto/                     # on-air codecs (ASCII digits vs DCCL bits)
├── serial_ping_pkg/           # python source
│   ├── utils.py               # shared config loader
│   ├── common/                # driver_client.py, dccl_codec.py, acoustic commands
│   ├── acoustic_relay/        # position broadcast/receive (+ pos_protocol.py)
│   ├── tuper_owtt/            # OWTT leader/follower (Teensy front-end)
│   └── owtt_beacon/           # OWTT beacon telemetry + inference
├── config/<subpkg>/
├── launch/<subpkg>/
├── test/
└── package.xml  setup.py  setup.cfg
```

The serial driver, vendor manuals, and Teensy sketches sit next to this package
in the [repo root](../README.md).

---

## Install & build

### Clone with submodules

```bash
git clone --recurse-submodules https://github.com/NinjaTuna007/serial_ping_pkg.git
# already cloned?
git submodule update --init --recursive
```

### Dependencies

ROS 2 Python deps are in `package.xml`. From the workspace root:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

The beacon telemetry, the leader's position and the acoustic commands are DCCL, which needs **libdccl**, which
is **not** in Ubuntu/rosdep. Add the [GobySoft release repo](https://packages.gobysoft.org/ubuntu/release/)
and install `python3-dccl4` + `libdccl4` ([upstream steps](https://libdccl.org/4.0/)):

```bash
export COMPONENT=release
export GOBYSOFT_SIGNING_KEY=19478082E2F8D3FE
sudo install -d -m 0755 /etc/apt/keyrings
gpg --keyserver keyserver.ubuntu.com --recv-keys ${GOBYSOFT_SIGNING_KEY} \
  && gpg --export ${GOBYSOFT_SIGNING_KEY} | sudo tee /etc/apt/keyrings/gobysoft.gpg >/dev/null
echo "deb [signed-by=/etc/apt/keyrings/gobysoft.gpg] http://packages.gobysoft.org/$(. /etc/os-release; echo "$ID")/${COMPONENT}/ $(. /etc/os-release; echo "$VERSION_CODENAME")/" \
  | sudo tee /etc/apt/sources.list.d/gobysoft_${COMPONENT}.list
sudo apt update
sudo apt install python3-dccl4 libdccl4
```

`rosdep -r` will warn that it cannot resolve `python3-dccl4` / `libdccl4`; that
is expected. Install it when you run OWTT (stick GPS and beacon telemetry).
The position relay is ASCII and runs without it.

If apt is not an option, extract the GobySoft debs to `~/.local/opt/dccl4` (or
set `DCCL4_PREFIX`) so `dccl_codec` can find `libdccl.so` and the Python
extension. `setup.py` cannot pip-install libdccl.

### Build

```bash
colcon build --packages-select succorfish_msgs succorfish_driver serial_ping_interfaces serial_ping_pkg
source install/setup.bash
```

---

## Quickstart

Start the `succorfish_driver` first (it owns the serial port), then bring up the
node(s) you need in the same namespace. Launch files take `arg:=value` overrides;
a bare `ros2 run` uses the defaults in each node's code. See each sub-package
README for the full command lines, and the
[driver README](../succorfish_driver/README.md) for its profiles. A few entry
points:

```bash
# 0) The serial bridge (pick the profile for your hardware) -- keep it running
ros2 launch succorfish_driver succorfish_driver.launch                 # 9600 / ttyUSB (Succorfish)
ros2 launch succorfish_driver succorfish_driver.launch profile:=teensy # 115200 / ttyACM (OWTT stack)

# Relay one robot's position over the modem (acoustic_relay)
ros2 launch serial_ping_pkg smarc_pos_broadcast_node.launch robot_name:=lolo
ros2 launch serial_ping_pkg smarc_pos_receiver_node.launch robot_name:=relay_lolo modem_id:=007

# OWTT leader / follower (tuper_owtt, Teensy front-end)
ros2 launch serial_ping_pkg owtt_leader_node.launch robot_name:=stick_1
ros2 launch serial_ping_pkg owtt_follower_node.launch robot_name:=stick_3
```

### No hardware? Run against a fake modem or the sim

The driver's `backend` decides where the bytes come from, so the nodes run
unchanged with no modem attached. The beacon, surface unit and follower launches
can also bring up the driver (`start_driver:=true`, in the node's `robot_name`
namespace) and forward the backend choice:

```bash
# In-memory pretend modem (no hardware, deterministic replies)
ros2 launch serial_ping_pkg owtt_beacon_node.launch start_driver:=true driver_backend:=test
```

In the SMaRC Unity sim no driver runs: each vehicle's acoustic transceiver serves
the same `succorfish/*` topics and `send_command` service under the vehicle's name
(a Teensy front-end on vehicles that carry one, a plain NM3 otherwise). Launch the
nodes with `start_driver:=false`, the vehicle's name and the sim clock:

```bash
ros2 launch serial_ping_pkg owtt_beacon_node.launch \
    robot_name:=lolo_auv_v1 start_driver:=false use_sim_time:=true \
    own_modem_id:=007 autostart:=true
```

See the [driver README](../succorfish_driver/README.md#backends-where-the-bytes-come-from)
for the `test` backend's replies and knobs.

---

## Testing

Pure-logic tests live in `test/` (wire-format encode/decode, telemetry,
acoustic commands). The OWTT protocol
tests also run *full-stack*: they spin up the real `succorfish_driver` bound to a
pseudo-terminal and the application node together, and assert the traffic over
the driver's ROS interface (so the driver must be built/sourced for those):

```bash
# Logic + full-stack tests directly
python3 -m pytest test/ -q

# Or via colcon
colcon test --packages-select serial_ping_pkg
```

---

## Hardware notes

The Succorfish Delphis modems connect over USB serial (default 9600 baud; the
Teensy bridge runs at 115200). The serial port itself is configured on the
`succorfish_driver` (port/baudrate live in its config profiles, not here).
Useful checks:

```bash
ls /dev/ttyUSB*                 # find the modem port
sudo screen /dev/ttyUSB0 9600   # talk to the modem directly
```

In a `screen` session you can drive the modem by hand, e.g. broadcast a
13-character message to everyone:

```
$B13Hello, World!
```

If the port is permission-denied, add yourself to the `dialout` group
(`sudo usermod -a -G dialout $USER`, then re-login). For air testing, align the
modems to face each other; underwater, mind sound-velocity settings and avoid
bubbles. Firmware, flashing tools, and the full Delphis manuals are in the
`vendor/succorfish` submodule.

---

## Maintainer & license

**Shekhar Devm Upadhyay** (sdup@kth.se) — MIT License.

Thanks to the Succorfish team for hardware support and documentation, and the
SMARC project for integration standards.
