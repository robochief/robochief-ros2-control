#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Live Rerun plots of the running robot, for tuning: command vs response per axis.

    source /opt/ros/humble/setup.bash
    python3 scripts/rerun_live.py            # from the laptop, robot stack running

Plots (body frame):
  vx, vy   command vs wheel forward kinematics vs EKF (/odometry/filtered, wheels + IMU)
  wz       command, gyro (raw and the 3 Hz filtered value the PID sees), PID output, wheel FK
  wz error command - filtered gyro: what the integral accumulates
Every parameter change on omni_drive_controller (`ros2 param set ...`) is logged as a
text event on the same timeline, so a step in the plots lines up with the gain that caused it.

Timestamps are the laptop's receive time (one clock for all topics; robot
header stamps would need clock sync. Wi-Fi adds a few ms of jitter, fine for eyeballing).
"""
import time

import numpy as np
import rclpy
import rerun as rr
import rerun.blueprint as rrb
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterEvent
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data

from rerun_replay import CMD, IMU, WHEELS, wheel_fk

PID, RAW, EKF = [0x8E, 0x44, 0xAD], [0xB0, 0xB0, 0xB0], [0xFF, 0xFF, 0xFF]
SERIES = {  # path -> (name, color)
    "vx/command": ("command", CMD), "vx/wheels": ("wheels", WHEELS),
    "vy/command": ("command", CMD), "vy/wheels": ("wheels", WHEELS),
    "wz/command": ("command", CMD), "wz/gyro_raw": ("gyro raw", RAW),
    "wz/gyro": ("gyro filtered", IMU), "wz/pid_out": ("PID output", PID),
    "wz/wheels": ("wheels", WHEELS),
    "vx/ekf": ("EKF", EKF), "vy/ekf": ("EKF", EKF), "wz/ekf": ("EKF", EKF), "error/wz": ("cmd - gyro", IMU),
}


class Live(Node):
    def __init__(self):
        super().__init__("rerun_live")
        self.cmd = (0.0, 0.0, 0.0)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(TwistStamped, "/omni_drive_controller/controlled_cmd", self.on_ctl, qos_profile_sensor_data)
        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_ekf, 10)
        self.create_subscription(ParameterEvent, "/parameter_events", self.on_params, 10)

    @staticmethod
    def now():
        rr.set_time("time", timestamp=time.time())

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)

    def on_ctl(self, m):
        # Repurposed fields, see omni_drive_controller.cpp "Debug publish".
        self.now()
        for axis, v in zip(("vx", "vy", "wz"), self.cmd):
            rr.log(f"/plots/{axis}/command", rr.Scalars(v))
        rr.log("/plots/wz/gyro_raw", rr.Scalars(m.twist.linear.x))
        rr.log("/plots/wz/gyro", rr.Scalars(m.twist.linear.y))
        rr.log("/plots/wz/pid_out", rr.Scalars(m.twist.angular.z))
        rr.log("/plots/error/wz", rr.Scalars(self.cmd[2] - m.twist.linear.y))

    def on_joints(self, m):
        w = {n: dict(zip(iv.interface_names, iv.values)) for n, iv in zip(m.joint_names, m.interface_values)}
        try:
            v = wheel_fk(np.array([w[f"wheel_{i}_joint"]["velocity"] for i in (1, 2, 3)]))
        except KeyError:
            return
        self.now()
        for axis, val in zip(("vx", "vy", "wz"), v):
            rr.log(f"/plots/{axis}/wheels", rr.Scalars(val))

    def on_ekf(self, m):
        self.now()
        t = m.twist.twist
        for axis, val in (("vx", t.linear.x), ("vy", t.linear.y), ("wz", t.angular.z)):
            rr.log(f"/plots/{axis}/ekf", rr.Scalars(val))

    def on_params(self, m):
        if not m.node.endswith("omni_drive_controller"):
            return
        self.now()
        for p in m.changed_parameters:
            val = parameter_value_to_python(p.value)
            rr.log("/params", rr.TextLog(f"{p.name} = {val}"))
            self.get_logger().info(f"{p.name} = {val}")


def main():
    WINDOW = rrb.VisibleTimeRange("time", start=rrb.TimeRangeBoundary.cursor_relative(seconds=-10.0),
                                  end=rrb.TimeRangeBoundary.cursor_relative())  # scrolling 10 s
    rr.init("robochief_live", spawn=True)
    rr.send_blueprint(rrb.Blueprint(rrb.Horizontal(
        rrb.Vertical(*[rrb.TimeSeriesView(origin=f"/plots/{a}", name=n, time_ranges=WINDOW) for a, n in
                       [("wz", "wz  [rad/s]"), ("error", "wz error  [rad/s]"), ("vx", "vx  [m/s]"), ("vy", "vy  [m/s]")]],
                     row_shares=[3, 1, 2, 2]),
        rrb.TextLogView(origin="/params", name="parameter changes"), column_shares=[4, 1]),
        rrb.TimePanel(state="collapsed")))
    for path, (name, color) in SERIES.items():
        rr.log(f"/plots/{path}", rr.SeriesLines(colors=[color], names=[name], widths=[1.5]), static=True)
    rclpy.init()
    try:
        rclpy.spin(Live())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
