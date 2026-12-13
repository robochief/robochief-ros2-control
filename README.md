# robochief_ros2_control

`ros2_control` hardware interface, controllers and bringup for RoboChief, a holonomic robot with three
omni wheels (kiwi drive). Each wheel is driven by a brushless motor on a VESC-compatible motor controller.

- **`VescSystemHardware`**: wheel velocity commands and telemetry over SocketCAN, or USB serial
- **`OmniDriveController`**: `/cmd_vel` in, `/odom` and TF out, optional closed-loop yaw on a gyro
- **`CrazyflieImuHardware`**: gyro and accelerometer of a Bitcraze Crazyflie / Bolt over USB (optional)
- **`BatteryStateBroadcaster`**: battery voltage and current from the motor controllers

Developed on ROS 2 Humble (Ubuntu 22.04), x86_64 and aarch64.

> **Safety.** RoboChief is fast: the default gamepad mapping commands up to 4 m/s, and up to 12 m/s in turbo.
> Make the first tests with the wheels off the ground, lower `scale_linear*` in `launch/bringup.launch.py`
> for the first drive, and keep an independent emergency stop within reach. The software comes without
> warranty (see the license).

## Contents

- [Quick start without hardware](#quick-start-without-hardware)
- [Hardware](#hardware)
- [Motor controller setup](#motor-controller-setup)
- [CAN interface](#can-interface)
- [Bring-up](#bring-up)
- [Calibration](#calibration)
- [External pose source](#external-pose-source)
- [Real-time kernel](#real-time-kernel)
- [Known limitations](#known-limitations)

## Quick start without hardware

```bash
mkdir -p ~/robochief_ws/src && cd ~/robochief_ws/src
git clone https://github.com/robochief/robochief-ros2-control.git
cd ~/robochief_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
ros2 launch robochief_ros2_control bringup.launch.py use_mock_hardware:=true use_joy:=false
```

In a second terminal, drive the mock robot and watch it in RViz:

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}, angular: {z: 0.3}}'
```

For a physics simulation with sensors and navigation, see
[robochief-gazebo](https://github.com/robochief/robochief-gazebo) and
[robochief-nav2](https://github.com/robochief/robochief-nav2).

## Hardware

```
                        ┌── VESC 1 (CAN id 1)
[Computer] ──USB── [USB-CAN adapter] ── CAN, 1 Mbit/s ──┼── VESC 2 (CAN id 2)
                        └── VESC 3 (CAN id 3)
```

The omni wheels sit at 0° (front), 120° (rear left) and 240° (rear right), counter-clockwise from the
robot's +x axis (REP 103). The computer joins the CAN bus through a USB-CAN adapter supported by the Linux
`gs_usb` driver, as SocketCAN interface `can0`.

Alternatively, `vesc_transport:=serial` connects by USB to VESC 1 (`/dev/vesc0`), which forwards to VESCs 2
and 3 over CAN.

## Motor controller setup

In VESC Tool, for each controller:

- [ ] Run the motor detection and the Hall sensor detection
- [ ] Set the CAN ids to 1, 2 and 3, and the CAN baud rate to 1 Mbit/s
- [ ] Set the current limits for your motors and battery
- [ ] Set the command timeout to 200 ms (the watchdog of this package uses the same value)
- [ ] Run a CAN scan and check that all three controllers appear

## CAN interface

The udev rule brings `can0` up at 1 Mbit/s whenever the adapter is plugged in:

```bash
sudo cp src/robochief-ros2-control/udev/80-can.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
# replug the adapter, then:
ip -details link show can0    # expected: UP, bitrate 1000000, ERROR-ACTIVE
```

By hand: `sudo ip link set can0 up type can bitrate 1000000`. If `can0` reports `BUS-OFF`, take it down and
up again. `udev/99-vesc.rules` creates `/dev/vesc0` for the serial transport and the diagnostic scripts; put
your controller's serial number in it. `udev/99-bitcraze.rules` gives access to the Crazyflie.

## Bring-up

1. Check that every motor controller responds in VESC Tool.
2. Install the CAN udev rule and check that `can0` is up.
3. Run the tests: `colcon test --packages-select robochief_ros2_control && colcon test-result --verbose`.
4. With the wheels off the ground, launch the robot:
   ```bash
   ros2 launch robochief_ros2_control bringup.launch.py
   ```
5. Check `ros2 control list_hardware_interfaces`: three velocity command interfaces, and the state interfaces
   of the wheels, battery and motor controllers.
6. [Verify `pole_pairs × gear_ratio` with a tachometer](#verifying-pole_pairs--gear_ratio-with-a-tachometer).
   A wrong value cannot be noticed from ROS.
7. On the floor, command a low speed, for example `{linear: {x: 0.1}}`, and compare `/odom` with the motion.

| Launch argument | Default | Meaning |
|---|---|---|
| `use_mock_hardware` | `false` | Run without motor controllers |
| `vesc_transport` | `can` | `can` or `serial` |
| `use_crazyflie_imu` | `false` | Closed-loop yaw and the wheel + IMU velocity EKF (`/odometry/filtered`) |
| `use_joy` | `true` | Gamepad teleoperation, with a deadman button |
| `use_rviz` | `true` | Start RViz |
| `use_planner` | `false` | Simple spline planner that follows RViz goals, without obstacle avoidance |
| `use_vicon`, `vicon_pose_topic` | `false` | Localize with an [external pose source](#external-pose-source) |
| `use_namespace` | `false` | Prefix the topics with `/$ROBOCHIEF_NAME` |

The gamepad axes and buttons in `bringup.launch.py` fit an Xbox Wireless Controller; check yours with `jstest`.

## Calibration

Wheel geometry is in `config/controllers.yaml`, the drive train in `description/robochief.ros2_control.xacro`.

| Parameter | Default | How to calibrate |
|---|---|---|
| `pole_pairs` | `2` | Motor datasheet (4 poles are 2 pole pairs). Verify with a tachometer; do not rely on the pole count from VESC Tool's motor detection. |
| `gear_ratio` | `4.3` | Gearbox datasheet. Only the product with `pole_pairs` matters. |
| `wheel_radius` | `0.0485` m | Effective rolling radius of the omni wheel. |
| `base_radius` | `0.165` m | Effective distance from the robot centre to the wheel contact patch. |
| `wheel_angles_deg` | `[0, 120, 240]` | Command `vx = 0.1`: wheel 1 must stand still, wheels 2 and 3 turn equally fast in opposite directions. |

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

Reference measurement: implied product 8.48–8.53 from 120 to 1200 RPM, against 8.6 from the datasheet.

Velocity verification:
```bash
# Command pure forward motion
ros2 topic pub --once /cmd_vel geometry_msgs/Twist '{linear: {x: 0.1}}'

# Watch joint states — wheel_1 velocity should be ~0
ros2 topic echo /joint_states
```

## External pose source

Any localization that publishes the robot's pose in the `map` frame as
`geometry_msgs/PoseWithCovarianceStamped`, such as a motion capture system, can provide the `map → odom`
transform:

```bash
ros2 launch robochief_ros2_control bringup.launch.py use_vicon:=true vicon_pose_topic:=/my_robot/pose
```

`vicon_map_odom.py` then publishes `map → odom` so that `map → base_link` equals that pose. The clocks of the
robot and the pose source must be synchronised, for example with chrony.

When another node, such as a `robot_localization` EKF, should own `odom → base_link`, set `publish_tf: false`
for `omni_drive_controller` in `config/controllers.yaml`.

## Real-time kernel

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

## Known limitations

- Without an IMU, odometry drifts when the wheels slip. Closed-loop yaw needs `use_crazyflie_imu:=true`.
- At low wheel speeds, below about 0.5 rad/s, Hall sensor quantisation makes the velocity feedback noisy.
- Current limits are not handled here; set them in the motor controllers.
- Wheel geometry is the effective, calibrated one, and differs from the CAD values in robochief_description.

## RoboChief repositories

| Repository | Contents |
|---|---|
| [robochief-ros2-control](https://github.com/robochief/robochief-ros2-control) | Hardware interface, drive controller and robot bringup |
| [robochief-description](https://github.com/robochief/robochief-description) | URDF and meshes |
| [robochief-gazebo](https://github.com/robochief/robochief-gazebo) | Gazebo Classic simulation |
| [robochief-nav2](https://github.com/robochief/robochief-nav2) | Nav2 bringup, docking, RViz panel |
| [robochief-nav2-plugins](https://github.com/robochief/robochief-nav2-plugins) | Nav2 controller, planner and costmap plugins |

Project page: [robochief.github.io](https://robochief.github.io)

## License

Copyright 2026 TU Dortmund University. Licensed under the [Apache License 2.0](LICENSE). See [NOTICE](NOTICE) for third-party material.

VESC is a registered trademark of Benjamin Vedder. This project is not affiliated with or endorsed by the VESC project.
