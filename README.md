<p align="center">
  <img src="./docs/UMR_logo_01.jpg" alt="Unified Mocap Router" width="680">
</p>

# Unified Mocap Router

**Unified Mocap Router** (`mocap-router`) is a fast, dependency-light C++ bridge between motion capture systems and robot autopilots, middleware, and loggers.

Give it a motion capture stream on one side and your favorite robotics stack on the other—it handles coordinate-frame gymnastics (`ENU` / `NED`, custom North, rigid-body nose offsets), differentiates 6-DOF velocities and exact $SO(3)$ body angular rates, optionally smooths them at full camera frame rate with zero-overshoot $\Delta t$-adaptive low-pass filtering, aligns hardware camera mid-exposure timestamps, and forwards clean packets at whatever rate your vehicle prefers.

```
┌─────────────────┐            ┌──────────────────────────┐             ┌───────────────────┐
│  Motion Capture │  TCP / UDP │                          │  Ivy / ROS2 │  Paparazzi / PX4  │
│  • OptiTrack    ├───────────►│   Unified Mocap Router   ├────────────►│  ArduPilot / UDP  │
│  • Qualisys     │◄───────────┤   • Frame transforms     │  MAVLink    │  ROS 2 / CSV / UI │
│  • Test (6-DOF) │  Timesync  │   • Twist + IIR filter   │  UDP / CSV  └───────────────────┘
└─────────────────┘            └──────────────────────────┘
```

---

## Table of Contents

- [Unified Mocap Router](#unified-mocap-router)
  - [Table of Contents](#table-of-contents)
  - [30-Second Quick Start (No Cameras Required!)](#30-second-quick-start-no-cameras-required)
  - [Supported MoCap Systems \& Agents](#supported-mocap-systems--agents)
    - [Supported Platforms](#supported-platforms)
    - [Motion Capture Backends (`MOCAP`)](#motion-capture-backends-mocap)
    - [Output Agents (`AGENT`)](#output-agents-agent)
  - [Arena Orientation \& Coordinate Frames (Propeller-Saving Guide)](#arena-orientation--coordinate-frames-propeller-saving-guide)
    - [The 30-Second Pre-Flight Sanity Check (Motors Disarmed!)](#the-30-second-pre-flight-sanity-check-motors-disarmed)
  - [Copy-and-Fly Examples](#copy-and-fly-examples)
    - [1. Desk Check \& Filtered 6-DOF CSV Recording (`test` -\> `log`)](#1-desk-check--filtered-6-dof-csv-recording-test---log)
    - [2. Paparazzi UAV over Ivy — Single Drone \& Multi-Drone Swarm (`optitrack` -\> `ivy`)](#2-paparazzi-uav-over-ivy--single-drone--multi-drone-swarm-optitrack---ivy)
    - [3. PX4 Autopilot via MAVLink — UDP, Direct Client, TCP, \& Swarms (`optitrack` -\> `mavlink`)](#3-px4-autopilot-via-mavlink--udp-direct-client-tcp--swarms-optitrack---mavlink)
      - [A) Local `mavlink-router` / SITL / Companion UDP Server Mode (waits for heartbeat on `127.0.0.1:14551`)](#a-local-mavlink-router--sitl--companion-udp-server-mode-waits-for-heartbeat-on-12700114551)
      - [B) Direct Wi-Fi Streaming to a Vehicle IP (no local port bind or heartbeat wait needed)](#b-direct-wi-fi-streaming-to-a-vehicle-ip-no-local-port-bind-or-heartbeat-wait-needed)
      - [C) Multi-Vehicle Swarm over a Shared `mavlink-router` Endpoint (UDP or `--tcp`)](#c-multi-vehicle-swarm-over-a-shared-mavlink-router-endpoint-udp-or---tcp)
    - [4. ArduCopter via MAVLink (`optitrack` -\> `mavlink`)](#4-arducopter-via-mavlink-optitrack---mavlink)
    - [5. ROS 2 `PoseStamped` + `TwistStamped` (`optitrack` -\> `ros2`)](#5-ros-2-posestamped--twiststamped-optitrack---ros2)
    - [6. PX4 via ROS 2 / uXRCE-DDS (`optitrack` -\> `ros2px4`)](#6-px4-via-ros-2--uxrce-dds-optitrack---ros2px4)
    - [7. Qualisys QTM by Rigid-Body Name (`qualisys` -\> `mavlink` / `ros2`)](#7-qualisys-qtm-by-rigid-body-name-qualisys---mavlink--ros2)
    - [8. Low-Latency Binary UDP Stream + Python Receiver (`udp`)](#8-low-latency-binary-udp-stream--python-receiver-udp)
  - [Velocity \& Body-Rate Low-Pass Filtering](#velocity--body-rate-low-pass-filtering)
  - [Clock \& Timestamp Synchronization](#clock--timestamp-synchronization)
  - [Building from Source (100% Offline Capable)](#building-from-source-100-offline-capable)
    - [Prerequisites](#prerequisites)
    - [`Makefile` Targets \& Custom Builds](#makefile-targets--custom-builds)
  - [Complete CLI Reference \& Keyboard Shortcuts](#complete-cli-reference--keyboard-shortcuts)
    - [Interactive Runtime Keys](#interactive-runtime-keys)
    - [Common Options (All `<MOCAP> <AGENT>` Pairs)](#common-options-all-mocap-agent-pairs)
    - [MoCap-Specific Options](#mocap-specific-options)
    - [Agent-Specific Options](#agent-specific-options)
  - [Troubleshooting \& FAQ](#troubleshooting--faq)
  - [Extending Unified Mocap Router](#extending-unified-mocap-router)
    - [Adding a Custom Agent](#adding-a-custom-agent)
    - [Adding a Motion Capture System](#adding-a-motion-capture-system)
  - [Structure, Authors, \& License](#structure-authors--license)
    - [Repository Layout](#repository-layout)
    - [Authors](#authors)
    - [License](#license)

---

## 30-Second Quick Start (No Cameras Required!)

You can build and test the entire pipeline at your desk—even on airplane Wi-Fi or inside a concrete basement flight arena with zero internet access:

```shell
# 1. Build (auto-detects available SDKs, compiles 100% offline in under a second)
make

# 2. Check the build version
./build/mocap-router -v

# 3. Stream synthetic 200 Hz 6-DOF motion, low-pass filtered at 10 Hz, printed at 5 Hz
./build/mocap-router test console \
    --test_freq 200 --test_motion \
    -f 5 --filter_twist 10 \
    -c ned -r far -s 1 -n far
```

While it is running:
* Press **`t`** to toggle live pose (`x, y, z, qx, qy, qz, qw`) and twist (`vx, vy, vz, wx, wy, wz`) printing in your terminal.
* Press **`q`** (or **`Ctrl+C`**) to shut down cleanly and restore your terminal settings.

---

## Supported MoCap Systems & Agents

### Supported Platforms

* **Linux (`x86_64` and `aarch64` / ARM64)** — tested from **Ubuntu 20.04** (GCC 9, CMake 3.16) through **Ubuntu 26.04+** (GCC 16, CMake 4.2).
* **Zero Boost dependencies, 100% offline builds**: NatNet (`x86_64` + `aarch64`), Qualisys C++ SDK, MAVLink v2 C headers, and `px4_msgs` are all vendored in [`third_party/`](./third_party).
* **ROS 2 (`ros2` and `ros2px4` agents)**: Tested on ROS 2 Humble, Jazzy, and Kilted/Lyrical.

### Motion Capture Backends (`MOCAP`)

| `MOCAP` | System | Rigid-Body Selection | Notes |
| :---: | --- | --- | --- |
| `optitrack` | NaturalPoint **OptiTrack** (Motive 2.x+ / NatNet >= 3.0) | `-s <id ...>` | Auto-discovers server (Multicast or Unicast) and Up-Axis (`X`, `Y`, `Z`). |
| `qualisys` | **Qualisys** Track Manager (QTM RT protocol) | `--streaming_names <name ...>` | Streams 6-DOF bodies via TCP/UDP from `--mocap_ip`. |
| `test` | Built-in synthetic generator | `-s <id ...>` or `--streaming_names <name ...>` | Static pose by default, or smooth 6-DOF orbital/attitude motion with `--test_motion`. |

### Output Agents (`AGENT`)

| `AGENT` | What It Publishes | Recommended `-c` | Multi-Body Support |
| :---: | --- | :---: | :---: |
| `ivy` | Paparazzi UAV `EXTERNAL_POSE` datalink messages on an Ivy bus | `enu` | Yes (`--ac_id 10 11 ...`) |
| `mavlink` | MAVLink v2 (`VISION_POSITION_ESTIMATE`, `ATT_POS_MOCAP`, `GPS_INPUT`) + `TIMESYNC` over UDP or TCP | `ned` | Yes (`--system_ids 1 2 ...`) |
| `ros2` | `geometry_msgs/PoseStamped` (`<topic>/pose`) & `geometry_msgs/TwistStamped` (`<topic>/twist`) | `enu` or `ned` | Yes (`-t /uav1 /uav2 ...`) |
| `ros2px4` | `px4_msgs/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry` + `/fmu/out/timesync_status` lock | `ned` | Yes (`-o /px4_1/... /px4_2/...`) |
| `udp` | Compact 76-byte binary datagram (`uint32_t ac_id` + `pose_t` + `twist_t`) | `enu` or `ned` | Single body |
| `log` | High-speed 64 KiB-buffered CSV file (`pose` + world velocity + body angular rates) | `enu` or `ned` | Yes (`RBid` column) |
| `console` | Terminal-only sink (press **`t`** to inspect live values) | `enu` or `ned` | Yes |

> **Tip:** Help is context-aware! Pass your chosen `<MOCAP>` and `<AGENT>` followed by `--help` to see every flag supported by that exact pair:
> ```shell
> ./build/mocap-router optitrack mavlink --help
> ```

---

## Arena Orientation & Coordinate Frames (Propeller-Saving Guide)

Ninety percent of indoor flight mishaps happen because the MoCap arena and the autopilot disagree on where "North" or "Forward" is. Taking 30 seconds with the diagram below saves both propellers and ceiling tiles.

Stand on the **observer (`near`)** side of your flight arena and look across the volume:

```
                   FAR
        ┌───────────────────────┐
        │                       │
        │        ▲              │
  LEFT  │        │ Nose = far   │  RIGHT
        │    ◄───┼───►          │
        │        │              │
        └────────┴──────────────┘
                 NEAR
          (You stand here 👀)
```

Every `optitrack`, `qualisys`, or `test` session uses up to **four** intuitive orientation settings:

1. **`-l, --long_edge <right|far|left|near>`** *(OptiTrack & Qualisys; default: `right`)*
   Which way the **long edge** of the calibration square/wand pointed when you calibrated the MoCap ground plane, viewed from where you stand (`near`).
2. **`-r, --coordinate_north <far|right|left|near|deg>`** *(Required)*
   Which direction in the arena you want your output coordinate system's **North** axis to point (`far`, `right`, `left`, `near`, or a non-zero right-handed angle in degrees from `far`, e.g. `-35.0`).
3. **`-n, --craft_noses <right|far|left|near ...>`** *(Required; one per tracked rigid body)*
   Which way each vehicle's **physical nose** was pointing in the arena at the moment you clicked *"Create Rigid Body"* in Motive / QTM.
4. **`-c, --coordinate_system <enu|ned>`** *(Required)*
   * **`enu`**: World position & linear velocity `(vx, vy, vz)` in **East-North-Up**; attitude quaternion & body angular rates `(wx, wy, wz)` in **RFU** (Right-Forward-Up). Standard for **Paparazzi (`ivy`)** and **ROS 2 (`ros2`)**.
   * **`ned`**: World position & linear velocity `(vx, vy, vz)` in **North-East-Down**; attitude quaternion & body angular rates `(wx, wy, wz)` in **FRD** (Forward-Right-Down roll/pitch/yaw rates $p, q, r$). Standard for **PX4 (`mavlink`, `ros2px4`)** and **ArduPilot (`mavlink`)**.

### The 30-Second Pre-Flight Sanity Check (Motors Disarmed!)

Run your command in a terminal, press **`t`** to turn on live telemetry printing, pick up the vehicle by hand, and check:
1. **Walk 1 m toward your chosen North (`-r`)**:
   * In `ned`: **`x` increases** by `+1.0`.
   * In `enu`: **`y` increases** by `+1.0`.
2. **Lift the vehicle 1 m straight up**:
   * In `ned`: **`z` becomes more negative** (`-1.0`, since Down is positive).
   * In `enu`: **`z` increases** (`+1.0`, since Up is positive).
3. **Point the vehicle's nose toward North (`-r`) and hold it level**:
   * Quaternion approaches identity: `qw ≈ ±1.000`, `qx ≈ 0`, `qy ≈ 0`, `qz ≈ 0`.
4. **Pitch the nose smoothly upward** (`ned` mode):
   * Body pitch rate `wy` goes **positive** while tilting up.

If all four match, your frames agree—happy flying!

---

## Copy-and-Fly Examples

### 1. Desk Check & Filtered 6-DOF CSV Recording (`test` -> `log`)

Record 6-DOF synthetic motion generated at `240 Hz`, filtered with separate cutoffs (`15 Hz` velocity, `8 Hz` body rates, 2nd-order anti-aliasing), downsampled to `50 Hz` into a CSV file:

```shell
./build/mocap-router test log \
    --test_freq 240 --test_motion \
    -f 50 --filter_vel 15 --filter_rate 8 --filter_order 2 \
    -c ned -r far -s 1 -n far \
    -o ./flight_log.csv
```

The resulting CSV contains exact microsecond timestamps, positions, quaternions, world velocities, and body-frame angular rates:
```text
timestamp[us],RBid,x[m],y[m],z[m],qx,qy,qz,qw,vx[m/s],vy[m/s],vz[m/s],wxbody[rad/s],wybody[rad/s],wzbody[rad/s]
```

---

### 2. Paparazzi UAV over Ivy — Single Drone & Multi-Drone Swarm (`optitrack` -> `ivy`)

Stream OptiTrack rigid body `1` (created with its nose pointing `right`) to Paparazzi Aircraft ID `42` at `20 Hz` in `ENU` with `10 Hz` velocity filtering:

```shell
./build/mocap-router optitrack ivy \
    -f 20 --filter_twist 10 \
    -c enu -r far \
    -s 1 -n right \
    --ac_id 42
```

**Flying two Paparazzi drones at once** (Motive Streaming IDs `1` and `2` $\to$ Aircraft IDs `42` and `43`, custom Ivy broadcast subnet):

```shell
./build/mocap-router optitrack ivy \
    -f 20 --filter_twist 10 \
    -c enu -r far \
    -s 1 2 -n right far \
    --ac_id 42 43 \
    -b 192.168.1.255
```

---

### 3. PX4 Autopilot via MAVLink — UDP, Direct Client, TCP, & Swarms (`optitrack` -> `mavlink`)

#### A) Local `mavlink-router` / SITL / Companion UDP Server Mode (waits for heartbeat on `127.0.0.1:14551`)
```shell
./build/mocap-router optitrack mavlink \
    -f 50 -c ned -r far \
    -s 1 -n far \
    --system_ids 1 --autopilot px4
```

#### B) Direct Wi-Fi Streaming to a Vehicle IP (no local port bind or heartbeat wait needed)
If `-i` is a remote vehicle IP (or if you pass `--udp_client`), `mocap-router` streams UDP datagrams straight to the target and automatically answers incoming `TIMESYNC` (`#111`) packets with `CLOCK_MONOTONIC` timestamps:

```shell
./build/mocap-router optitrack mavlink \
    -f 50 -c ned -r far \
    -s 1 -n far \
    -i 192.168.1.120 -p 14550 --udp_client \
    --system_ids 1 --autopilot px4
```

#### C) Multi-Vehicle Swarm over a Shared `mavlink-router` Endpoint (UDP or `--tcp`)
Track three drones simultaneously with independent, contiguous per-vehicle MAVLink sequence counters:

```shell
./build/mocap-router optitrack mavlink \
    -f 50 -c ned -r far \
    -s 1 2 3 -n far far right \
    --system_ids 1 2 3 --autopilot px4 \
    -i 127.0.0.1 -p 5760 --tcp
```

> **Important PX4 Parameter Note:** When feeding PX4 via MAVLink (`VISION_POSITION_ESTIMATE`), set [`EKF2_EV_NOISE_MD = 1`](https://docs.px4.io/main/en/advanced_config/parameter_reference.html#EKF2_EV_NOISE_MD) on the autopilot so PX4 uses its static noise parameters ([`EKF2_EVA_NOISE`](https://docs.px4.io/main/en/advanced_config/parameter_reference.html#EKF2_EVA_NOISE) and [`EKF2_EVP_NOISE`](https://docs.px4.io/main/en/advanced_config/parameter_reference.html#EKF2_EVP_NOISE)), as `mocap-router` marks the covariance matrix `NaN` (unestimated).

---

### 4. ArduCopter via MAVLink (`optitrack` -> `mavlink`)

Publishes `ATT_POS_MOCAP` (`#138`) in `NED` + automatic `TIMESYNC` (`#111`) responses:

```shell
./build/mocap-router optitrack mavlink \
    -f 50 -c ned -r far \
    -s 1 -n far \
    -i 192.168.1.150 -p 14550 --udp_client \
    --system_ids 1 --autopilot arducopter
```

---

### 5. ROS 2 `PoseStamped` + `TwistStamped` (`optitrack` -> `ros2`)

Build once with ROS 2 enabled (`make ros2`), source ROS 2, and publish `/drone1/pose`, `/drone1/twist`, `/drone2/pose`, and `/drone2/twist` at `100 Hz` with filtered velocities and body rates:

```shell
make ros2
. scripts/source_ros_and_msgs.sh

./build/mocap-router optitrack ros2 \
    -f 100 --filter_vel 20 --filter_rate 10 \
    -c enu -r far \
    -s 1 2 -n far right \
    -t /drone1 /drone2
```

*(If `-t` is omitted for a single rigid body, topics default to `/mocap/pose` and `/mocap/twist`.)*

---

### 6. PX4 via ROS 2 / uXRCE-DDS (`optitrack` -> `ros2px4`)

Publishes `px4_msgs/msg/VehicleOdometry` (`POSE_FRAME_NED`, `VELOCITY_FRAME_NED`, and FRD body-fixed `angular_velocity`) on `/fmu/in/vehicle_visual_odometry` while subscribing to `/fmu/out/timesync_status` so `timestamp` and `timestamp_sample` lock directly to PX4's boot clock:

```shell
make ros2
. scripts/source_ros_and_msgs.sh

./build/mocap-router optitrack ros2px4 \
    -f 100 --filter_vel 20 --filter_rate 10 \
    -c ned -r far \
    -s 1 -n far
```

For multiple PX4 vehicles with namespaced topics:
```shell
./build/mocap-router optitrack ros2px4 \
    -f 100 --filter_twist 15 \
    -c ned -r far \
    -s 1 2 -n far far \
    -o /px4_1/fmu/in/vehicle_visual_odometry /px4_2/fmu/in/vehicle_visual_odometry \
    --timesync_topic /px4_1/fmu/out/timesync_status
```

---

### 7. Qualisys QTM by Rigid-Body Name (`qualisys` -> `mavlink` / `ros2`)

Qualisys identifies 6-DOF rigid bodies by their **QTM name** (`--streaming_names` instead of `-s`):

```shell
./build/mocap-router qualisys mavlink \
    --mocap_ip 192.168.1.10 \
    -f 50 --filter_twist 10 \
    -c ned -r far \
    --streaming_names Crazyflie_1 \
    -n far --system_ids 1 --autopilot px4
```

> **No Qualisys cameras nearby?** Run `python3 scripts/qualisys_dummy_server.py` locally to test the QTM protocol against `--mocap_ip 127.0.0.1`.

---

### 8. Low-Latency Binary UDP Stream + Python Receiver (`udp`)

Stream compact 76-byte binary packets (`ac_id` + `pose_t` + `twist_t`) over UDP to a custom controller, Simulink model, or Python script.

**Terminal 1 — Start the router (using synthetic 6-DOF motion or `optitrack`):**
```shell
./build/mocap-router test udp \
    --test_freq 200 --test_motion \
    -f 50 --filter_twist 10 \
    -c ned -r far -s 1 -n far \
    -i 127.0.0.1 -p 5005 --ac_id 42
```

**Terminal 2 — Run the included zero-dependency Python receiver:**
```shell
python3 scripts/udp_receiver_example.py --port 5005
```

---

## Velocity & Body-Rate Low-Pass Filtering

Finite-differencing sub-millimeter camera positions at `180–360 Hz` amplifies high-frequency measurement noise (`+20 dB/decade`), especially on small micro-drone marker baselines. If you downsample straight from `240 Hz` MoCap to a `20 Hz` agent without filtering first, that high-frequency noise folds right into your autopilot's control band.

`mocap-router` runs an **exact Zero-Order Hold (step-invariant) IIR low-pass filter on every incoming MoCap frame**, automatically adapting to each frame's exact hardware $\Delta t$ (no need to specify or guess the MoCap camera frame rate) and cleanly resetting across blind-spot occlusions so stale chord velocities never leak out:

```shell
# Simple single knob: 10 Hz 1st-order low-pass filter on both velocity and body rates
--filter_twist 10

# Independent cutoffs: 20 Hz for linear velocity, tighter 8 Hz for noisier micro-drone angular rates
--filter_vel 20 --filter_rate 8

# High-rate MoCap (240-360 Hz) anti-aliasing: 2nd-order critically-damped cascade
# (exact -3 dB at cutoff, -40 dB/decade roll-off, 0% step overshoot)
--filter_vel 20 --filter_rate 10 --filter_order 2
```

---

## Clock & Timestamp Synchronization

Accurate state estimation requires knowing **when the cameras exposed the markers**, not when Wi-Fi finally delivered the packet:

* **OptiTrack (`optitrack`)**: Uses NatNet's `SecondsSinceHostTimestamp(CameraMidExposureTimestamp)` in Live mode to map camera mid-exposure directly into local `CLOCK_MONOTONIC` / `CLOCK_REALTIME` with sub-millisecond accuracy, and automatically falls back to a lock-free minimum-delay clock estimator (`MinDelayClockSync`) during `.tak` Edit/Replay playback.
* **Qualisys (`qualisys`)**: Maps `rtPacket->GetTimeStamp()` into local monotonic/system time via `MinDelayClockSync` plus a configurable camera-to-wire floor (`--mocap_proc_delay_ms`, default `4.0 ms`), tracking clock skew (`±500 ppm`) while rejecting OS scheduling spikes.
* **MAVLink (`mavlink`)**: Automatically responds to incoming `TIMESYNC` (`#111`) probes (`tc1 == 0`) on both UDP and TCP using `CLOCK_MONOTONIC` nanoseconds and stamps outgoing pose messages in that same monotonic clock domain (falling back to UNIX epoch microseconds on passive one-way links).
* **ROS 2 (`ros2` & `ros2px4`)**: `ros2` stamps `header.stamp` with nanosecond exposure `RCL_SYSTEM_TIME`; `ros2px4` locks onto `/fmu/out/timesync_status` to populate both `timestamp` and `timestamp_sample` in PX4's boot-clock microseconds (leaving them `0` until synced so `uxrce_dds_client` never rejects startup frames).

---

## Building from Source (100% Offline Capable)

Running `make` in the repository root configures CMake (in `Release` `-O3` mode), auto-detects optional system packages (`ivy-c-dev`, ROS 2), and compiles `./build/mocap-router` across all CPU cores.

### Prerequisites

| Component | Required System Packages (Ubuntu / Debian) |
| --- | --- |
| Core + `optitrack`, `qualisys`, `test`, `udp`, `mavlink`, `console`, `log` | `sudo apt install build-essential cmake` *(nothing else—all SDKs & headers are in `third_party/`)* |
| `ivy` *(optional, auto-detected)* | `sudo add-apt-repository ppa:paparazzi-uav/ppa && sudo apt update && sudo apt install ivy-c-dev` |
| `ros2` / `ros2px4` *(optional)* | `ros-$ROS_DISTRO-ros-base` (plus `ros-$ROS_DISTRO-rosidl-default-generators` for `ros2px4`) |

### `Makefile` Targets & Custom Builds

```shell
make                                      # Default: auto-detect & build ./build/mocap-router
make help                                 # Show all targets, variables, and examples
make pprz                                 # Build with Paparazzi UAV agents (ivy, udp, mavlink, console, log)
make ros2                                 # Auto-source /opt/ros/<distro>/setup.bash and build with ros2 & ros2px4
make debug                                # Build with Debug symbols (-g)
make MOCAPS=optitrack AGENTS=console,ivy  # Compile only specific mocaps/agents (comma- or semicolon-separated)
make reconfigure                          # Re-run CMake capability auto-detection and rebuild
make clean                                # Remove ./build
```

Prefer raw CMake? That works directly too:
```shell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMOCAPS="optitrack;qualisys;test" -DAGENTS="console;udp;mavlink"
cmake --build build --parallel 8
```

---

## Complete CLI Reference & Keyboard Shortcuts

### Interactive Runtime Keys

| Key | Action |
| :---: | --- |
| **`t`** | Toggle live pose & twist printing to stdout *(disabled when `--quiet` / `-q` is set)* |
| **`q`** or **`Ctrl+C`** | Cleanly stop all receiver/publisher threads and restore terminal settings *(double `Ctrl+C` forces immediate exit)* |

### Common Options (All `<MOCAP> <AGENT>` Pairs)

| Option | Required? | Description |
| --- | :---: | --- |
| `-v, --version` | — | Print `UnifiedMocapRouter <tag \| Git SHA>` and exit. |
| `-h, --help` | — | Print help for the selected `<MOCAP> <AGENT>` pair and exit. |
| `-f, --publish_frequency <Hz>` | `-f` and/or `-d` | Publish at up to `<Hz>` per rigid body when new frames arrive. |
| `-d, --publish_divisor <N>` | `-f` and/or `-d` | Publish every `<N>`-th valid MoCap frame. |
| `-c, --coordinate_system <ned\|enu>` | **Yes** | Output frame: `enu` (ENU world + RFU body rates) or `ned` (NED world + FRD body rates). |
| `-r, --coordinate_north <dir\|deg>` | **Yes** | North direction from observer (`far`, `right`, `left`, `near`, or non-zero degrees from `far`). |
| `-s, --streaming_ids <id ...>` | `-s` xor `--streaming_names` | Numeric Rigid Body ID(s) to track (used by `optitrack` and `test`). |
| `--streaming_names <name ...>` | `-s` xor `--streaming_names` | Rigid Body name(s) to track (required by `qualisys`; also usable with `test`). |
| `-n, --craft_noses <dir ...>` | **Yes** | Nose direction (`right`, `far`, `left`, `near`) when each Rigid Body was created. Must match count of `-s` / `--streaming_names`. |
| `--filter_twist <Hz>` | No | Low-pass filter cutoff `<Hz>` for both linear velocity and body angular rates. |
| `--filter_vel <Hz>` | No | Override/set linear-velocity low-pass cutoff `<Hz>` (`0` disables). |
| `--filter_rate <Hz>` | No | Override/set body-angular-rate low-pass cutoff `<Hz>` (`0` disables). |
| `--filter_order <1\|2>` | No | Filter order: `1` (default single-pole) or `2` (overshoot-free critically-damped cascade). |
| `--mocap_update_rate <Hz>` | No | Legacy compatibility flag (ignored; filter adapts automatically from frame timestamps). |
| `-q, --quiet` | No | Suppress ASCII banners and disable `t` live-print toggling. |

### MoCap-Specific Options

| MoCap | Option | Default | Description |
| :---: | --- | :---: | --- |
| `optitrack` | `-l, --long_edge <dir>` | `right` | Direction (`right`, `far`, `left`, `near`) of the Motive calibration triangle's long edge. |
| `qualisys` | `--mocap_ip <ip>` | *(Required)* | IPv4 address of the Qualisys Track Manager (QTM) server. |
| `qualisys` | `--mocap_base_port <port>` | `22222` | QTM TCP command port. |
| `qualisys` | `--mocap_stream_port <port>` | `12345` | Local UDP port (`1024..65535`) to receive QTM 6-DOF frames. |
| `qualisys` | `--mocap_proc_delay_ms <ms>` | `4.0` | Baseline QTM camera-to-network processing floor (`0..500 ms`). |
| `qualisys` | `-l, --long_edge <dir>` | `right` | Ground-plane calibration long-edge direction (`right`, `far`, `left`, `near`). |
| `test` | `--test_freq <Hz>` | *(Required)* | Synthetic sample rate in Hz (`>= 1`). |
| `test` | `--test_motion` | `false` | Generate smooth 6-DOF orbital + attitude motion instead of a static pose. |

### Agent-Specific Options

| Agent | Option | Default | Description |
| :---: | --- | :---: | --- |
| `ivy` | `--ac_id <id ...>` *(or `-ac`)* | *(Required)* | Paparazzi Aircraft ID(s) corresponding to each tracked rigid body. |
| `ivy` | `-b, --broadcast_address <ip>` | `127.255.255.255` | Ivy bus broadcast address (e.g. `192.168.1.255`). |
| `mavlink` | `-a, --autopilot <type>` | *(Required)* | Target autopilot: `px4`, `arducopter`, or `arduplane` *(experimental)*. |
| `mavlink` | `-i, --client_ip <ip>` | `127.0.0.1` | Local IP to bind (UDP server) or remote target IP (TCP / direct UDP streaming). |
| `mavlink` | `-p, --port <port>` | `14551` (UDP) / `5760` (TCP) | Destination or bind port (`1..65535`). |
| `mavlink` | `--tcp` | `false` | Connect as a TCP client (`TCP_NODELAY`, non-blocking auto-reconnect). |
| `mavlink` | `--udp_client` | `false` | Stream UDP datagrams directly to `client_ip:port` without binding locally or waiting for a heartbeat. |
| `mavlink` | `--system_ids <id ...>` *(or `-sid`)* | `42` | MAVLink system ID(s) (`1..255`, unique, matching count of tracked bodies). |
| `ros2` | `-t, --publish_topics <topic ...>` | `/mocap` | Base ROS 2 topic(s); publishes `<topic>/pose` and `<topic>/twist` for each body. |
| `ros2px4` | `-o, --px4_topics <topic ...>` | `/fmu/in/vehicle_visual_odometry` | ROS 2 `VehicleOdometry` topic(s), one per tracked body. |
| `ros2px4` | `--timesync_topic <topic>` | `/fmu/out/timesync_status` | PX4 `TimesyncStatus` topic used to lock onto PX4's boot clock. |
| `udp` | `-i, --client_ip <ip>` | *(Required)* | Destination IPv4 address (unicast or broadcast). |
| `udp` | `-p, --port <port>` | `5005` | Destination UDP port. |
| `udp` | `--ac_id <id>` *(or `-ac`)* | `0` | Optional integer Aircraft ID prefixed to each 76-byte UDP packet. |
| `log` | `-o, --filename <path>` | *(Required)* | Output log file path. |
| `log` | `-t, --logtype <type>` | `csv` | Log file format (`csv`). |

---

## Troubleshooting & FAQ

* **OptiTrack: `Discovering NatNet servers (timeout 1000ms)... Failed: more than 1 server found`**
  Your laptop is connected to the Motive network over **both** Ethernet and Wi-Fi at the same time, so broadcast discovery hears the same Motive server twice. Disconnect Wi-Fi (or the redundant interface) and run again.

* **OptiTrack: `Discovering NatNet servers (timeout 1000ms)... Failed: No servers found`**
  1. In Motive's **Data Streaming Pane**, verify **Local Interface** is set to the Motive PC's LAN IP—**not** `Loopback` (`127.0.0.1`).
  2. Check that Rigid Body streaming is enabled in Motive and that your Linux firewall (`ufw`) isn't blocking UDP ports `1510`/`1511` or multicast `239.255.42.99`.
  3. Running Linux inside a **Virtual Machine**? Switch the VM network adapter from `NAT` to **Bridged** mode (or pass through a dedicated USB-Ethernet dongle).

* **Connected to Motive, no errors, but pressing `t` prints `...rigid bodies for host time: ..., but none are tracked`**
  Your `-s <id>` does not match the **Streaming ID** assigned to that Rigid Body in Motive's properties pane (or the rigid body markers are currently occluded/untracked in the arena).

* **Qualisys: Rigid body isn't picked up**
  Qualisys 6-DOF packets match bodies by **name**, not numeric ID. Pass `--streaming_names YourBodyName` (case-sensitive, matching QTM) rather than `-s`.

* **MAVLink UDP mode sits at `Waiting for heartbeat...`**
  By default on a local IP (like `127.0.0.1`), UDP mode binds the port as a server and waits for `mavlink-router` or SITL to send a heartbeat so it learns the peer's source port. If you want to push MAVLink UDP straight to a listening port without waiting for a heartbeat, add `--udp_client`.

* **ROS 2: `'ros2' not in Available AGENTs` or missing shared library at runtime**
  Rebuild with `make ros2` (which automatically finds and sources `/opt/ros/<distro>/setup.bash`), and before running in a fresh shell, source ROS 2 with `. scripts/source_ros_and_msgs.sh`.

---

## Extending Unified Mocap Router

### Adding a Custom Agent

1. Create `src/agents/my_agent.hpp` inheriting from `Agent` (see [`src/agents/console_agent.hpp`](./src/agents/console_agent.hpp) or [`src/agents/udp_agent.hpp`](./src/agents/udp_agent.hpp)):
   ```cpp
   class MyAgent : public Agent
   {
   public:
       MyAgent() { this->name = "myagent"; }

       void add_extra_po(po::options_description &desc) override;
       void parse_extra_po(const po::variables_map &vm) override;
       void pre_start() override;    // Open sockets/files, then set this->initialized.store(true)
       void post_start() override;   // Optional blocking event loop (check lifecycle::shutdown_requested())
       void request_stop() override; // Optional hook to wake post_start() on Ctrl+C / 'q'

       bool publish_data(int idx, pose_t &pose, twist_t &twist) override;
   };
   ```
2. Add `myagent` to `ALL_AGENTS` (and any optional library detection) in [`CMakeLists.txt`](./CMakeLists.txt).
3. Guard `#ifdef USE_AGENT_MYAGENT` in [`src/main.cpp`](./src/main.cpp) to instantiate `MyAgent`.

### Adding a Motion Capture System

Inherit from `Mocap` ([`include/mocap.hpp`](./include/mocap.hpp)), populate `pose_t` in ENU (`+X` East, `+Y` Far/North, `+Z` Up) along with `time_sync::SampleTiming`, and push updates via `rb.setNewPoseENU_NorthFarSide(pose, timing)` followed by `this->agent->new_data_available(this->RBs)`—or open an issue and we'll happily help!

---

## Structure, Authors, & License

### Repository Layout

```
.
├── cmake            # Build-time Git tag / SHA version header generator
├── docs             # Documentation assets & logo
├── include          # Core headers (CLI parser, lifecycle, time sync, rigid body, pose math)
├── scripts          # Helper & example scripts (ROS 2 env, UDP Python receiver, QTM dummy server)
├── src              # Main router, MoCap receivers (src/mocaps/), and Agents (src/agents/)
├── third_party      # Vendored offline SDKs & headers (NatNet, Qualisys, MAVLink v2, px4_msgs)
├── CMakeLists.txt   # Offline-first CMake configuration with auto-detection
├── Makefile         # Top-level build wrapper ('make', 'make help', 'make ros2', 'make pprz')
└── README.md
```

### Authors

* Anton Bredenbeck ([@antbre](https://github.com/antbre), Delft University of Technology, `a.bredenbeck - @ - tudelft.nl`)
* Till Blaha ([@tblaha](https://github.com/tblaha), Delft University of Technology, `t.m.blaha - @ - tudelft.nl`)

### License

The contents of this repository are licensed under **GNU General Public License v3.0** (see [`LICENSE`](./LICENSE)). Vendored third-party SDKs and message definitions in [`third_party/`](./third_party) retain their respective upstream licenses.

Technische Universiteit Delft hereby disclaims all copyright interest in the
program “Unified Mocap Router" (one line description of the content or function)
written by the Author(s).

Henri Werij, Dean of the Faculty of Aerospace Engineering

© 2024–2026 Anton Bredenbeck, Till Blaha, and Contributors

