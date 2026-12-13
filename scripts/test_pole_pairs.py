#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Resolve pole_pairs / gear_ratio by comparing commanded, ERPM-derived and
physically measured wheel RPM.

    scripts/test_pole_pairs.py [--wheel 1] [--rpm 60,120,240] [--csv out.csv]

*** LIFT THE ROBOT SO THE WHEELS ARE OFF THE GROUND BEFORE RUNNING THIS. ***
It spins one wheel at a time; on the ground the robot will drive away.

WHY A PHYSICAL TACHOMETER IS REQUIRED
-------------------------------------
VescSystemHardware converts both directions with the SAME factor:

    erpm_sent = rad_s * pole_pairs * gear_ratio * 60 / 2pi
    rad_s     = erpm  * 2pi / (pole_pairs * gear_ratio * 60)

so a wrong pole_pairs cancels out: /joint_states will agree with whatever was
commanded even when the motor is physically turning at a different speed. The
ROS side cannot detect this error by construction -- only an external
measurement can. That is the whole point of this test.

WHAT THE NUMBERS MEAN
---------------------
With P,G the configured values and P',G' the true ones:

    erpm_sent      = rpm_cmd * P * G          (rpm_cmd = rad_s * 60/2pi)
    true wheel rpm = erpm_sent / (P' * G')
    => P' * G'     = P * G * rpm_cmd / rpm_tacho

So the tacho reading divided into the command gives the correction factor
directly. rpm_tacho == rpm_cmd means the configured values are right.

SETUP
-----
Run bringup, then spawn the per-wheel controller (it is deliberately not
started automatically) and stop the omni mixer so the two do not both claim
the wheel command interfaces:

    ros2 control set_controller_state omni_drive_controller inactive
    ros2 run controller_manager spawner wheel_velocity_controller
"""
import argparse
import csv
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

RPM_TO_RADS = 2.0 * math.pi / 60.0
RADS_TO_RPM = 60.0 / (2.0 * math.pi)


class WheelProbe(Node):
    def __init__(self, n_wheels, topic):
        super().__init__('test_pole_pairs')
        self.pub = self.create_publisher(Float64MultiArray, topic, 10)
        self.sub = self.create_subscription(JointState, '/joint_states',
                                            self._on_js, 50)
        self.n_wheels = n_wheels
        self.latest = {}

    def _on_js(self, msg):
        for name, vel in zip(msg.name, msg.velocity):
            self.latest[name] = vel

    def command(self, wheel_idx, rad_s):
        msg = Float64MultiArray()
        msg.data = [0.0] * self.n_wheels
        msg.data[wheel_idx] = rad_s
        self.pub.publish(msg)

    def stop(self):
        msg = Float64MultiArray()
        msg.data = [0.0] * self.n_wheels
        for _ in range(5):
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)

    def measure(self, joint_name, settle_s, sample_s):
        """Spin the wheel up, then average the reported velocity."""
        end = self.get_clock().now().nanoseconds * 1e-9 + settle_s
        while self.get_clock().now().nanoseconds * 1e-9 < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        vals = []
        end = self.get_clock().now().nanoseconds * 1e-9 + sample_s
        while self.get_clock().now().nanoseconds * 1e-9 < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if joint_name in self.latest:
                vals.append(self.latest[joint_name])
        return (sum(vals) / len(vals)) if vals else float('nan')


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--wheel', type=int, default=1, choices=(1, 2, 3))
    ap.add_argument('--rpm', default='60,120,240',
                    help='comma-separated commanded wheel RPMs')
    ap.add_argument('--topic', default='/wheel_velocity_controller/commands')
    # These MUST match what the running hardware is configured with, because
    # the implied factor is computed relative to them. They are not read from
    # the hardware component -- ros2_control hardware params are not exposed
    # as node parameters -- so they are duplicated here and must be kept in
    # step with description/robochief.ros2_control.xacro.
    ap.add_argument('--pole-pairs', type=float, default=2.0,
                    help='pole_pairs the hardware is configured with '
                         '(must match the xacro, else the verdict is garbage)')
    ap.add_argument('--gear-ratio', type=float, default=4.3)
    ap.add_argument('--settle', type=float, default=3.0)
    ap.add_argument('--sample', type=float, default=2.0)
    ap.add_argument('--csv', default=None)
    args = ap.parse_args()

    rpms = [float(x) for x in args.rpm.split(',') if x.strip()]
    joint = f'wheel_{args.wheel}_joint'
    pg_cfg = args.pole_pairs * args.gear_ratio

    print(__doc__.split('WHY A PHYSICAL')[0])
    print(f"wheel {args.wheel} ({joint}), commanded RPMs: {rpms}")
    print(f"ASSUMING the hardware runs pole_pairs x gear_ratio = {pg_cfg:g} "
          f"({args.pole_pairs:g} x {args.gear_ratio:g})")
    print("  ^ if that does not match description/robochief.ros2_control.xacro,")
    print("    pass --pole-pairs/--gear-ratio: every verdict below is relative to it.")
    if input("\nAre the wheels OFF THE GROUND and clear? [yes/N] ").strip().lower() \
            not in ('yes', 'y'):
        print("aborted")
        return

    rclpy.init()
    node = WheelProbe(3, args.topic)
    rows = []
    try:
        for rpm_cmd in rpms:
            print(f"\n--- commanding {rpm_cmd:g} RPM "
                  f"({rpm_cmd*RPM_TO_RADS:.2f} rad/s) ---")
            node.command(args.wheel - 1, rpm_cmd * RPM_TO_RADS)
            rpm_ros = node.measure(joint, args.settle, args.sample) * RADS_TO_RPM
            print(f"  /joint_states reports: {rpm_ros:8.1f} RPM  "
                  f"(from ERPM, uses the configured pole_pairs)")
            raw = input("  handheld tachometer reading [RPM, blank to skip]: ").strip()
            node.command(args.wheel - 1, 0.0)
            if not raw:
                continue
            try:
                rpm_tacho = float(raw)
            except ValueError:
                print("  not a number, skipping")
                continue
            if rpm_tacho <= 0:
                print("  need a positive reading, skipping")
                continue
            implied = pg_cfg * rpm_cmd / rpm_tacho
            rows.append((rpm_cmd, rpm_ros, rpm_tacho, rpm_tacho / rpm_cmd, implied))
            print(f"  tacho/commanded = {rpm_tacho/rpm_cmd:.3f}   "
                  f"implied pole_pairs x gear_ratio = {implied:.2f}")
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

    if not rows:
        print("\nno tachometer readings collected")
        return

    print(f"\n{'cmd RPM':>9} {'ROS RPM':>9} {'tacho RPM':>10} "
          f"{'tacho/cmd':>10} {'implied PxG':>12}")
    for r in rows:
        print(f"{r[0]:9.1f} {r[1]:9.1f} {r[2]:10.1f} {r[3]:10.3f} {r[4]:12.2f}")

    implied = sorted(r[4] for r in rows)
    med = implied[len(implied) // 2]
    ratios = [r[3] for r in rows]
    spread = max(ratios) - min(ratios)
    print(f"\nmedian implied pole_pairs x gear_ratio = {med:.2f} "
          f"(configured {pg_cfg:g})")
    print(f"tacho/cmd spread across speeds: {spread:.3f}", end='  ')
    print("(consistent -> a pure scale error)" if spread < 0.1
          else "(varies with speed -> not a simple scale error; check for "
               "slip, current limiting or a speed cap)")
    if abs(med - pg_cfg) / pg_cfg < 0.05:
        print(f"=> configuration looks CORRECT.")
    else:
        print(f"=> configuration is off by {pg_cfg/med:.2f}x. If gear_ratio is "
              f"truly 1.0, pole_pairs should be about {med:.1f}.")
    print("\nNote: ROS RPM tracking the command regardless is expected -- the "
          "ERPM feedback\nuses the same factor as the command, so it cannot "
          "reveal this error.")

    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['rpm_cmd', 'rpm_ros', 'rpm_tacho', 'tacho_over_cmd',
                        'implied_pole_pairs_x_gear_ratio'])
            w.writerows(rows)
        print(f"\nwrote {args.csv}")


if __name__ == '__main__':
    main()
