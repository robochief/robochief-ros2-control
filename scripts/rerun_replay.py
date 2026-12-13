#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Replay a robochief bag in Rerun: URDF + velocity arrows + command-vs-actual plots.

    source /opt/ros/humble/setup.bash && source ~/robochief_ws/install/setup.bash
    python3 scripts/rerun_replay.py BAG
    python3 scripts/rerun_replay.py BAG --save run.rrd     # write a file instead of spawning

Three velocities, each in the body frame, per axis (vx, vy, wz):

  command  /cmd_vel held for cmd_vel_timeout, as the controller sees it
  wheels   forward kinematics of the measured wheel speeds (what the wheels claim)
  IMU      wz = Crazyflie gyro-z. vx/vy = accelerometer dead-reckoning, pulled toward
           the wheel estimate with time constant --tau (a complementary filter)

wheels - command = tracking error; IMU - wheels = slip. The accelerometer alone drifts
within seconds, so vx/vy "IMU" only sees slip on time scales shorter than --tau (a slide,
a launch, a spin-out); a slip that lasts much longer than tau reads as wheel speed.
Bags without imu/* interfaces (before the Crazyflie was connected) just lack the IMU
traces.

Accelerometer corrections: the at-rest mean (gravity leaking through mount tilt) is
subtracted, and the IMU's lever arm from base_link (centripetal w^2 r and tangential
dw/dt x r) is fitted from rotation-in-place samples and removed. Both are printed.
"""
import argparse
import subprocess
import sys

import numpy as np
import rerun as rr
import rerun.blueprint as rrb
import rerun.urdf as rru
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

# Must match config/controllers.yaml (omni_drive_controller).
WHEEL_RADIUS = 0.0485
BASE_RADIUS = 0.165
WHEEL_ANGLES = np.radians([0.0, 120.0, 240.0])
CMD_VEL_TIMEOUT = 0.5
# Controller wheel_N_joint -> URDF joint (0, 120, 240 deg).
URDF_WHEELS = ["wheel_front_joint", "wheel_rear_left_joint", "wheel_rear_right_joint"]

# Default categorical palette (dataviz skill), fixed order.
CMD, IMU, WHEELS = [0x2A, 0x78, 0xD6], [0xEB, 0x68, 0x34], [0x1B, 0xAF, 0x7A]
DEV = {"vx": [0xED, 0xA1, 0x00], "vy": [0xE8, 0x7B, 0xA4], "wz": [0x00, 0x83, 0x00]}


def read_bag(path):
    r = SequentialReader()
    r.open(StorageOptions(uri=path, storage_id="sqlite3"), ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    ticks, cmds = [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == "/dynamic_joint_states":
            m = deserialize_message(data, get_message(types[topic]))
            d = {}
            for name, iv in zip(m.joint_names, m.interface_values):
                for k, v in zip(iv.interface_names, iv.values):
                    d[f"{name}/{k}"] = v
            ticks.append((t * 1e-9, d))
        elif topic == "/cmd_vel":
            m = deserialize_message(data, get_message(types[topic]))
            cmds.append((t * 1e-9, m.linear.x, m.linear.y, m.angular.z))
    if not ticks:
        sys.exit(f"{path}: no /dynamic_joint_states -- nothing to replay")
    return ticks, np.array(cmds).reshape(-1, 4)


def wheel_fk(w):
    """Body twist (vx, vy, wz) from wheel speeds, same model as omni_kinematics."""
    J = np.array([[-np.sin(a), np.cos(a), BASE_RADIUS] for a in WHEEL_ANGLES])
    return np.linalg.solve(J, (w * WHEEL_RADIUS).T).T


def imu_velocity(T, acc, gz, v_wheel, cmd, tau):
    """Accelerometer dead-reckoning in the body frame, complementary-filtered to wheels."""
    dt = np.r_[np.median(np.diff(T)), np.diff(T)]
    rest = (np.abs(v_wheel[:, :2]).max(1) < 0.01) & (np.abs(gz) < 0.02) & (np.abs(cmd).max(1) == 0)
    bias = acc[rest].mean(0) if rest.sum() > 50 else acc[:200].mean(0)
    a = acc - bias
    alpha = np.gradient(np.convolve(gz, np.ones(5) / 5, "same"), T)
    # Lever arm r = (rx, ry): a_x = -w^2 rx - alpha ry,  a_y = -w^2 ry + alpha rx,
    # fitted where the robot spins in place (no commanded translation).
    spin = (np.abs(cmd[:, :2]).max(1) == 0) & (np.abs(gz) > 0.5)
    r = np.zeros(2)
    if spin.sum() > 100:
        w2 = gz[spin] ** 2
        A = np.block([[-w2[:, None], -alpha[spin][:, None]], [alpha[spin][:, None], -w2[:, None]]])
        r = np.linalg.lstsq(A, np.r_[a[spin, 0], a[spin, 1]], rcond=None)[0]
    a[:, 0] -= -gz**2 * r[0] - alpha * r[1]
    a[:, 1] -= -gz**2 * r[1] + alpha * r[0]
    v = np.zeros((len(T), 2))
    for k in range(1, len(T)):
        vx, vy = v[k - 1]
        vx += dt[k] * (a[k, 0] + gz[k] * vy)
        vy += dt[k] * (a[k, 1] - gz[k] * vx)
        g = min(dt[k] / tau, 1.0)
        v[k] = (vx + g * (v_wheel[k, 0] - vx), vy + g * (v_wheel[k, 1] - vy))
    return v, bias, r, rest.sum(), spin.sum()


def selftest():
    """Synthetic check of imu_velocity: lever-arm fit and body-frame integration."""
    T = np.arange(0, 20, 0.005)
    n = len(T)
    gz, acc, cmd = np.zeros(n), np.zeros((n, 2)), np.zeros((n, 3))
    v_true = np.zeros((n, 2))
    spin = (T > 2) & (T < 8)                       # rotate in place, IMU at r = (0.05, -0.02)
    gz[spin] = 4.0 * np.sin(np.pi * (T[spin] - 2) / 6)
    alpha = np.gradient(gz, T)
    rx, ry = 0.05, -0.02
    acc[:, 0] = -gz**2 * rx - alpha * ry
    acc[:, 1] = -gz**2 * ry + alpha * rx
    cmd[spin, 2] = 1.0
    drive = (T > 10) & (T < 12)                    # then accelerate straight at 2 m/s^2
    acc[drive, 0] += 2.0
    v_true[:, 0] = np.clip((T - 10) * 2.0, 0, 4.0)
    cmd[T > 10, 0] = 4.0
    v_wheel = np.c_[np.zeros(n), np.zeros(n), gz]  # wheels claim no translation at all
    v, _, r, _, _ = imu_velocity(T, acc + [0.3, -0.1], gz, v_wheel, cmd, tau=1e9)  # + tilt bias
    assert abs(r[0] - rx) < 2e-3 and abs(r[1] - ry) < 2e-3, r
    k = np.searchsorted(T, 11.9)
    assert abs(v[k, 0] - v_true[k, 0]) < 0.05, (v[k], v_true[k])  # IMU sees the slip wheels miss
    print("selftest ok: lever arm", np.round(r, 4), "vx at 11.9 s", round(v[k, 0], 3))


def main():
    if "--selftest" in sys.argv:
        return selftest()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--urdf", help="URDF file (default: xacro of the installed robochief_description)")
    ap.add_argument("--tau", type=float, default=1.0, help="IMU->wheel blend time constant, s (default 1.0)")
    ap.add_argument("--arrow-scale", type=float, default=0.05, help="m of arrow per m/s or rad/s (default 0.05)")
    ap.add_argument("--save", help="write an .rrd file instead of spawning the viewer")
    args = ap.parse_args()

    ticks, cmds = read_bag(args.bag)
    T = np.array([t for t, _ in ticks])
    D = ticks[0][1]
    # The imu/* interfaces exist whenever use_crazyflie_imu was set, even with the
    # Crazyflie unplugged (all zeros); only an advancing stamp means real samples.
    stamps = np.array([d.get("imu/stamp", 0.0) for _, d in ticks])
    have_imu = "imu/angular_velocity.z" in D and np.ptp(stamps) > 0
    W = np.array([[d.get(f"wheel_{i}_joint/velocity", 0.0) for i in (1, 2, 3)] for _, d in ticks])
    P = np.array([[d.get(f"wheel_{i}_joint/position", 0.0) for i in (1, 2, 3)] for _, d in ticks])
    v_wheel = wheel_fk(W)

    idx = np.searchsorted(cmds[:, 0], T) - 1 if len(cmds) else np.full(len(T), -1)
    live = (idx >= 0) & (T - cmds[np.clip(idx, 0, None), 0] <= CMD_VEL_TIMEOUT) if len(cmds) else idx >= 0
    cmd = np.where(live[:, None], cmds[np.clip(idx, 0, None), 1:] if len(cmds) else 0.0, 0.0)

    if have_imu:
        gz = np.array([d["imu/angular_velocity.z"] for _, d in ticks])
        acc = np.array([[d["imu/linear_acceleration.x"], d["imu/linear_acceleration.y"]] for _, d in ticks])
        v_imu, bias, r, n_rest, n_spin = imu_velocity(T, acc, gz, v_wheel, cmd, args.tau)
        print(f"accel at-rest bias ({n_rest} samples): x {bias[0]:+.3f}  y {bias[1]:+.3f} m/s^2")
        print(f"IMU lever arm from base_link ({n_spin} spin samples): x {r[0]:+.3f}  y {r[1]:+.3f} m")
    else:
        print("no live IMU samples in this bag (Crazyflie absent or unplugged): command vs wheels only")

    urdf = args.urdf
    if not urdf:
        urdf = "/tmp/robochief_rerun.urdf"
        pkg = subprocess.run(["ros2", "pkg", "prefix", "robochief_description"], capture_output=True, text=True, check=True).stdout.strip()
        with open(urdf, "w") as f:
            subprocess.run(["xacro", f"{pkg}/share/robochief_description/urdf/robochief.xacro"], stdout=f, check=True)

    plots = [rrb.TimeSeriesView(origin=f"/plots/{a}", name=n) for a, n in
             [("vx", "vx  [m/s]"), ("vy", "vy  [m/s]"), ("wz", "wz  [rad/s]"), ("deviation", "IMU - command (deviation)")]]
    blueprint = rrb.Blueprint(rrb.Horizontal(rrb.Spatial3DView(origin="/", name="robot (body frame)",
                                                               contents=["+ /**", "- /plots/**", "- /robochief/collision_geometries/**"]),
                                             rrb.Vertical(*plots), column_shares=[1, 1]), collapse_panels=True)
    rr.init("robochief_replay", spawn=not args.save)
    if args.save:
        rr.save(args.save, default_blueprint=blueprint)
    else:
        rr.send_blueprint(blueprint)

    tree = rru.UrdfTree.from_file_path(urdf)
    tree.log_urdf_to_recording()
    time = rr.TimeColumn("time", timestamp=T)
    joints = [tree.get_joint_by_name(j) for j in URDF_WHEELS]
    for k, j in enumerate(joints):
        if j is None:
            continue
        for t, p in zip(T[::4], P[::4, k]):  # 50 Hz is plenty for a spinning wheel
            rr.set_time("time", timestamp=t)
            rr.log(f"/joints/{j.name}", j.compute_transform(float(p), clamp=False))

    # Arrows on base_link: linear velocity in the xy plane above the body, yaw rate vertical.
    s, z = args.arrow_scale, 0.12
    series = [("command", cmd[:, 0], cmd[:, 1], cmd[:, 2], CMD, -0.03), ("wheels", *v_wheel.T, WHEELS, 0.0)]
    if have_imu:
        series.append(("IMU", v_imu[:, 0], v_imu[:, 1], gz, IMU, 0.03))
    for name, vx, vy, wz, color, off in series:
        n = len(T)
        rr.send_columns(f"/arrows/{name}/v", indexes=[time], columns=rr.Arrows3D.columns(
            origins=np.tile([0.0, 0.0, z], (n, 1)), vectors=np.c_[vx * s, vy * s, np.zeros(n)]))
        rr.send_columns(f"/arrows/{name}/wz", indexes=[time], columns=rr.Arrows3D.columns(
            origins=np.tile([off, 0.0, z], (n, 1)), vectors=np.c_[np.zeros(n), np.zeros(n), wz * s]))
        rr.log(f"/arrows/{name}/v", rr.CoordinateFrame("base_link"), rr.Arrows3D.from_fields(colors=[color], radii=0.006), static=True)
        rr.log(f"/arrows/{name}/wz", rr.CoordinateFrame("base_link"), rr.Arrows3D.from_fields(colors=[color], radii=0.006), static=True)
        for axis, val in (("vx", vx), ("vy", vy), ("wz", wz)):
            rr.log(f"/plots/{axis}/{name}", rr.SeriesLines(colors=[color], names=[name], widths=[1.5]), static=True)
            rr.send_columns(f"/plots/{axis}/{name}", indexes=[time], columns=rr.Scalars.columns(scalars=val))

    if have_imu:
        for axis, dev in (("vx", v_imu[:, 0] - cmd[:, 0]), ("vy", v_imu[:, 1] - cmd[:, 1]), ("wz", gz - cmd[:, 2])):
            rr.log(f"/plots/deviation/{axis}", rr.SeriesLines(colors=[DEV[axis]], names=[f"{axis} IMU - cmd"], widths=[1.5]), static=True)
            rr.send_columns(f"/plots/deviation/{axis}", indexes=[time], columns=rr.Scalars.columns(scalars=dev))
    print(f"logged {len(T)} ticks ({T[-1] - T[0]:.1f} s)" + (f" -> {args.save}" if args.save else ""))


if __name__ == "__main__":
    main()
