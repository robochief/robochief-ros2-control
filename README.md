# robochief_ros2_control

## 1. Project Summary

This package (`robochief_ros2_control`) implements a complete `ros2_control` hardware interface and controller for a holonomic 3-wheel omni-directional mobile robot. The robot uses three brushless hub motors with hall sensors, each driven by a VESC motor controller. One VESC connects to the host SBC via USB CDC; the other two are daisy-chained over CAN at 1 Mbps. The package exposes `/cmd_vel` (`geometry_msgs/Twist`) and publishes `/odom` (`nav_msgs/Odometry`), and is designed to integrate cleanly with `robot_localization` for IMU fusion. It targets ROS 2 Humble on Ubuntu 22.04 and Jazzy on Ubuntu 24.04, building identically on x86_64 developer workstations and aarch64 NVIDIA Jetson Orin Nano.

---

## 2. Hardware Topology

```
[Jetson Orin Nano] ──USB CDC── [VESC #1, can_id=1] ──CAN @ 1 mbps── [VESC #2, can_id=2]
                                                                     └─ [VESC #3, can_id=3]
```

Three omni wheels at 120° spacing:
- Wheel 1 at **0°** (front)
- Wheel 2 at **120°** (rear-left)
- Wheel 3 at **240°** (rear-right)

Angles measured counter-clockwise from the robot's +x axis (REP-103 convention). All three VESCs sit on one CAN bus (1 Mbit/s, ids 1/2/3), which the host joins through a USB-CAN adapter (TB-MKSCAN-Pro, `gs_usb` driver) as SocketCAN `can0`. `SET_RPM` is one CAN frame per wheel; telemetry is a `GET_VALUES_SELECTIVE` round-robin (current, rpm, V_in, tachometer, controller id), ~333 Hz per wheel at ~1 ms round trip.

---

## 3. VESC Tool Prerequisites Checklist

Before launching any ROS 2 nodes, ensure each VESC is configured in VESC Tool:

- [ ] Run the **motor detection** wizard for each VESC individually
- [ ] Run **hall sensor detection** for each VESC
- [ ] Set CAN IDs: VESC #1 → `1`, VESC #2 → `2`, VESC #3 → `3`
- [ ] Set CAN baud rate: **1 Mbps** on all VESCs
- [ ] Set **App to Use**: PPM and UART (or None + UART) — the ROS driver communicates over UART/USB
- [ ] Set **command timeout** in VESC Tool to **200 ms** (matches the software watchdog in this package)
- [ ] From VESC #1, run a **CAN scan** and confirm VESCs #2 and #3 appear

---

## 4. Build Instructions

These commands are **identical on x86_64 and aarch64**. No architecture-specific flags or steps are required.

```bash
# Install ROS 2 Humble dependencies
sudo apt install \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-realtime-tools \
  ros-humble-tf2-ros \
  ros-humble-xacro

# Clone into your workspace
mkdir -p ~/robot_ws/src && cd ~/robot_ws/src
git clone https://github.com/your-org/robochief-ros2-control.git

# Install rosdep dependencies
cd ~/robot_ws
rosdep install --from-paths src --ignore-src -r -y

# Build (same on x86_64 and aarch64)
colcon build --packages-select robochief_ros2_control --symlink-install

# Source the workspace
source install/setup.bash

# Run tests
colcon test --packages-select robochief_ros2_control
colcon test-result --all
```

> **Note**: The `colcon build` and `colcon test` commands above work identically on x86_64 Ubuntu workstations and aarch64 Jetson Orin Nano running JetPack 6.x. No `#ifdef`, `-march=native`, or cross-compilation flags are used anywhere in the source tree.

---

## 5. CAN Interface Setup

The adapter shows up as `can0`. It must be up at the VESCs' CAN baud, 1 Mbit/s — at any other rate it sees only error frames and goes error-passive. The udev rule does this every time the adapter is plugged in:

```bash
sudo cp src/robochief-ros2-control/udev/80-can.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
# replug the adapter, then:
ip -details link show can0    # state UP, bitrate 1000000, ERROR-ACTIVE
```

By hand: `sudo ip link set can0 up type can bitrate 1000000`. The `gs_usb` driver cannot auto-restart from bus-off; if `can0` reports `BUS-OFF`, take it down and up again.

`udev/99-vesc.rules` (`/dev/vesc0`) is only needed for the USB diagnostic scripts (`motor_check.py`, `telemetry_rate_test.py`), with a USB cable to a VESC.

---

## 6. PREEMPT_RT Installation

PREEMPT_RT is recommended for best real-time performance but is not required. The package runs on a stock kernel with slightly higher control loop jitter.

### On NVIDIA Jetson Orin Nano (aarch64, JetPack 6.x)

NVIDIA provides a real-time kernel for JetPack 6.x through the Jetson Linux BSP. Follow the official NVIDIA documentation for your specific JetPack version. The RT kernel can be installed via NVIDIA SDK Manager or manually from the Jetson Linux BSP package. After installation:

```bash
uname -v | grep PREEMPT_RT
```

Refer to the NVIDIA Jetson Linux Developer Guide for the exact procedure for your JetPack release.

### On Stock Ubuntu x86_64 (Developer Workstation)

```bash
sudo apt install linux-image-rt-generic linux-headers-rt-generic
sudo reboot

# After reboot, verify:
uname -v | grep PREEMPT_RT
```

With PREEMPT_RT, set the `thread_priority: 50` in `controllers.yaml` and grant `SCHED_FIFO` permissions:
```bash
sudo setcap cap_sys_nice+ep $(which ros2_control_node)
# or configure /etc/security/limits.conf for your user
```

---

## 7. Bring-up Checklist

1. Confirm all three VESCs respond to VESC Tool individually before going to ROS.
2. Set CAN IDs 1/2/3 and CAN baud 1 Mbps in VESC Tool. Confirm CAN scan from VESC #1 sees the others.
3. Install `udev/80-can.rules`, replug the USB-CAN adapter, confirm `can0` is UP at 1 Mbit/s.
4. `colcon build && colcon test` — all tests pass.
5. Launch bringup, then `ros2 control list_hardware_interfaces` — three velocity command interfaces; state interfaces are position + velocity per wheel (6), `battery/voltage|current` (2) and `vesc/telemetry_stamp_1..3` + `vesc/write_us` (4), plus seven `imu/*` with `use_crazyflie_imu:=true`.
6. **Verify `pole_pairs × gear_ratio` with a tachometer**, robot lifted — see [§8](#verifying-pole_pairs--gear_ratio-with-a-tachometer). Do not skip this: a wrong value is invisible from ROS.
7. `ros2 topic pub /cmd_vel geometry_msgs/Twist '{linear: {x: 0.1}}'` — robot moves forward; verify `/odom` updates accordingly.
8. Drive a 1 m square open-loop on the floor; record odom drift. If yaw drift is large, recheck wheel angle convention.

Launch command:
```bash
ros2 launch robochief_ros2_control bringup.launch.py
```

---

## 8. Parameter Calibration

| Parameter | Default | How to calibrate |
|---|---|---|
| `pole_pairs` | `2` | Motor datasheet: 4 poles → 2 pole pairs. **Verify with a tachometer** (below) — *not* with VESC Tool's motor detection, which reported 7 on rc99 and was wrong. |
| `wheel_radius` | `0.0485` m | Measure the omni wheel contact-patch radius with calipers. |
| `base_radius` | `0.165` m | Measure the distance from robot center to each wheel contact patch. |
| `wheel_angles_deg` | `[0, 120, 240]` | Verify by commanding `vx=0.1, vy=0, wz=0`: wheel 1 (front, 0°) should not rotate; wheels 2 and 3 should rotate with equal speed and opposite sign. |
| `gear_ratio` | `4.3` | 4.3:1 planetary gearbox. Rated output: 930 RPM, 10.2 kg·cm @ 24 V / 7 A. Verified together with `pole_pairs` by the tachometer test below — only their product matters. |

### Verifying `pole_pairs × gear_ratio` with a tachometer

ERPM is sensed on the motor's ungeared rear shaft, so the wheel turns at `erpm / (pole_pairs × gear_ratio)` — `erpm / 8.6` with the values above. **ROS cannot detect a wrong value here on its own:** `VescSystemHardware` converts commands *and* feedback with the same factor, so the error cancels and `/joint_states` reports exactly what was commanded while the wheel physically turns at a different speed. Only an external measurement catches it.

With the robot lifted, launch the stack:

```bash
ros2 launch robochief_ros2_control bringup.launch.py \
    use_crazyflie_imu:=true use_joy:=false use_rviz:=false
```

(`use_crazyflie_imu:=true` because `closed_loop_yaw` is on in `controllers.yaml`; without the IMU interface the omni controller will not activate.)

In a second terminal on the same `ROS_DOMAIN_ID`, hand the wheels to the per-wheel controller and run the test, holding the tachometer on the wheel under test:

```bash
ros2 control set_controller_state omni_drive_controller inactive
ros2 run controller_manager spawner wheel_velocity_controller
ros2 run robochief_ros2_control test_pole_pairs.py --wheel 1 --rpm 120,240,600
```

The script spins that wheel at each RPM, prints what ROS reports, then asks for the tachometer reading and computes `implied = configured × rpm_cmd / rpm_tacho`. Repeat for `--wheel 2` and `--wheel 3`.

| Result | Meaning |
|---|---|
| implied ≈ 8.6 at every speed | configuration is correct |
| implied constant across speeds, but ≠ 8.6 | pure scale error — set `pole_pairs`/`gear_ratio` to match the implied product |
| `tacho / cmd` varies with speed | not a scale error — look for slip, current limiting or a speed cap |

The ROS-reported RPM will match the command in every case; that is expected and proves nothing. The script's `--pole-pairs`/`--gear-ratio` defaults must match the xacro, since the verdict is computed relative to them.

Reference (rc99, 2026-09-22): implied product 8.48–8.53 from 120 to 1200 RPM against 8.6 from the datasheet. The previous `7 × 1.0`, taken from VESC Tool's detection, had every wheel turning at `7 / 8.6 = 0.81×` of command, and scaled odometry by the same factor.

Velocity verification:
```bash
# Command pure forward motion
ros2 topic pub --once /cmd_vel geometry_msgs/Twist '{linear: {x: 0.1}}'

# Watch joint states — wheel_1 velocity should be ~0
ros2 topic echo /joint_states
```

---

## 9. Vicon Motion Capture Integration

The `robochief-vicon-subscriber-ros2` package bridges Vicon to ROS 2. Two launch modes exist: direct SDK connection (`vicon.launch.py`) and MQTT bridge (`mqtt.launch.py`). The direct connection is preferred when the robot PC can reach the Vicon PC over the network.

### Setup

1. Set the Vicon subject name in `config/config.yaml`:
   ```yaml
   vicon_names:
     rc02: ""   # key = Vicon subject name, value = ROS name override (empty = use as-is)
   ```

2. Launch the Vicon bridge first:
   ```bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch vicon_subscriber vicon.launch.py
   ```

3. Launch the robot with Vicon as the pose source:
   ```bash
   ROBOCHIEF_NAME=rc02 ros2 launch robochief_ros2_control bringup.launch.py \
     use_namespace:=true use_planner:=true use_vicon:=true
   ```

### Topics Published (per robot)

| Topic | Type | Description |
|---|---|---|
| `/{robot_name}/odom_vicon` | `nav_msgs/Odometry` | Pose in Vicon world frame — used by planner |
| `/{robot_name}/vicon_pose` | `geometry_msgs/PoseStamped` | Raw Vicon pose |
| TF | — | `map → {robot}/odom → {robot}/base_footprint` |

### TF Tree with Vicon Active

```
map
└── rc02/odom              ← identity (Vicon world = map frame)
    └── rc02/base_footprint
        └── base_link      ← static identity bridge (vicon_base_link_bridge)
            ├── wheel_1_link
            ├── wheel_2_link
            └── wheel_3_link
```

### Coordinate Frame Notes

- The Vicon world origin is whatever was calibrated in Vicon Tracker. Position the robot there before zeroing.
- `odom_origin` is set to identity at startup — the published pose is the raw Vicon world position. **Restart the bridge after re-calibrating the Vicon origin.**
- When `use_vicon:=true`, `bringup.launch.py` automatically sets `plan_frame` to `map` so path visualisation markers in RViz display in the correct frame.

### ROS Domain ID

All nodes launched via `bringup.launch.py` run on `ROS_DOMAIN_ID=130`. Set this in your shell before using `ros2` CLI commands on the robot:

```bash
export ROS_DOMAIN_ID=130
```

### Time Sync

Vicon timestamps must be synchronised with the robot PC. Add to `/etc/chrony/chrony.conf` on the robot:

```
server cris.local iburst minpoll 5 maxpoll 6
```

---

## 10. robot_localization Integration Note

When adding an EKF node from `robot_localization`, disable the controller's TF broadcast so the EKF owns the `odom → base_link` transform:

```yaml
# config/controllers.yaml
omni_drive_controller:
  ros__parameters:
    publish_tf: false   # EKF publishes odom -> base_link
    publish_odom: true  # Keep publishing /odom for EKF to consume
```

The EKF node should subscribe to `/odom` as one of its inputs and fuse it with IMU data to produce the final odometry estimate and TF.

---

## 11. Known Limitations

- **Hall sensor quantization**: At low wheel speeds (< ~0.5 rad/s), hall sensor step quantization causes noisy velocity readings. Consider a low-pass filter on the state if needed for your application.
- **CAN-forward latency**: Commands to VESCs #2 and #3 have ~1–2 ms additional latency compared to the USB-connected VESC #1. This is negligible at 100 Hz control rate but worth noting for tight timing analysis.
- **No per-wheel current limiting**: Current limits must be configured in VESC Tool firmware settings. This package does not implement software current limiting.
- **Odometry drift**: Open-loop odometry drifts on slippery surfaces. Use `robot_localization` EKF fusion with an IMU (see §9) to mitigate yaw and position drift.
- **No simulation support**: Gazebo plugins are out of scope. Use the mock hardware interface from `ros2_control` for development without hardware.
