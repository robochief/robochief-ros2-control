#!/usr/bin/env python3
"""
wp_follower.py — Multi-waypoint follower with Qt5 panel.

Two input modes:
  • Accumulate — click waypoints one-by-one with the RViz 2D Goal Pose tool
  • YAML       — load a list of poses from a file

A trajectory preview (orange) updates in RViz as waypoints are added.
Execution begins only when START is pressed.

Loop (checkbox under the list): the waypoints are repeated loop_laps times in one
plan, so the robot drives through the first waypoint each lap without stopping; when
that batch ends (at rest on the last waypoint) it replans from there and continues
until the box is unticked (finishes the current batch), STOP or the deadman.
ponytail: one brief stop every loop_laps laps; seamless would need plans that start
moving, which the planner does not do.

Operator takeover: pressing a joystick deadman (buttons 6 or 7, interchangeable)
aborts a running trajectory, so the pad is the emergency stop. Releasing it does
not -- teleop sends one zero twist and goes silent, which the follower would
override.

Headless (-p headless:=true): no panel. Every RViz 2D Goal Pose is planned from
the current pose and driven immediately; goals arriving mid-run are ignored.

Planning: path_trajectory.plan() turns the waypoints into a timed (x, y, yaw)
trajectory that drives through intermediate waypoints and arrives at the goal with
vx, vy and wz all zero, within the velocity/acceleration/wheel-speed limits below.
Execution: feedforward of the planned velocity (x vel_ff_scale) and acceleration
(x accel_ff_tau) plus P feedback on the pose error (all world frame, rotated into
the body frame with the measured yaw). /wp_follower/tracking_error carries the
along/cross/heading error every tick. The
reference is a function of time, so if the robot falls more than
max_tracking_error behind (stuck, wheels slipping) it stops instead of chasing.

Controlled stop (tracking abort, STOP button): instead of a zero twist, which
stops the wheels while the body keeps sliding (straight runs 2026-11-13: wheels
~0 with the body at 4-6 m/s, 0.3-0.4 m sideways drift, 2.7-3.8 m overshoot),
the follower commands the robot's own velocity -- from the pose history, not the
wheels -- ramped down at abort_decel along its direction of travel, holding the
heading at abort. The wheels stay near rolling, so they brake at peak grip
and the yaw loop keeps authority. abort_decel 0 = the old zero twist. The
deadman cancels it (operator takeover).

Dispatch (fleet planner, e.g. robochief-dispatcher): a MultiDOFJointTrajectory on
trajectory_topic is a plan timed elsewhere -- SIPP reserved space-time along it --
so it is tracked exactly as given (path_trajectory.from_samples, no re-timing).
header.stamp is the absolute start time (chrony-synced clocks); points carry
time_from_start, transforms[0] (x, y, yaw), optionally velocities[0] /
accelerations[0]. On receipt it is checked -- frame, start not passed and not
more than dispatch_max_lead ahead (clock sanity), within the limits below,
starting within dispatch_start_tol of where the robot will be at that time --
and answered on status_topic (std_msgs/String, JSON keyed by t_start_ns):
  traj_ack / traj_nack   accepted (will start at t_start) / rejected, with reason
                         (every event also carries the robot's pose [x, y, yaw])
  exec_begin             switched to it; late_ms = how far past t_start that tick was
  done / aborted         goal reached / stopped (tracking error, deadman, STOP)
robot_bridge --in-process skips the topic: it calls submit() with the decoded
samples and gets the same status through status_hook (no ROS message hop).
Until t_start the robot keeps driving its current plan, so a replan takes over
seamlessly; a later plan replaces a pending one. The reference is evaluated at
the true time since t_start, so the up-to-one-tick switch delay costs no accuracy.

YAML format:
    waypoints:
      - {x: 1.0, y: 0.0, yaw: 0.0}   # yaw in radians; field is optional
      - {x: 2.0, y: 1.5}              # yaw inferred from chord direction
"""

import json
import math
import os
import signal
import sys
import threading
from collections import deque
import yaml

import numpy as np

from PyQt5.QtCore import Qt, pyqtSignal, QObject          # noqa: F401
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QRadioButton, QGroupBox,
    QTableWidget, QTableWidgetItem, QFileDialog,
    QHeaderView, QAbstractItemView, QCheckBox,
)

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Joy, PointCloud2
from std_msgs.msg import ColorRGBA, String
from trajectory_msgs.msg import MultiDOFJointTrajectory
from visualization_msgs.msg import Marker, MarkerArray
import grid_planner
import path_trajectory
import vfh_avoid


# ─────────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────────

def _yaw(q) -> float:
    """Yaw of a geometry_msgs Quaternion. Not tf_transformations: on rc99 a user-site
    NumPy 2 breaks Ubuntu's transforms3d, which it imports."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# ─────────────────────────────────────────────────────────────────────────────
# ROS2 Node
# ─────────────────────────────────────────────────────────────────────────────

class WaypointFollowerNode(Node):
    """Runs in a background thread.  Exposes plan(), start(), stop()."""

    def __init__(self, on_goal_cb, on_done_cb) -> None:
        super().__init__('wp_follower')
        self._on_goal_cb = on_goal_cb
        self._on_done_cb = on_done_cb

        # ── Parameters ──────────────────────────────────────────────────
        self.declare_parameter('control_rate',          50.0)
        self.declare_parameter('headless',             False)
        self.declare_parameter('nav2',                 False)   # serve Nav2 compute_path_to_pose / follow_path (nav2_shim.py)
        self.declare_parameter('joy_topic',          '/joy')
        self.declare_parameter('abort_buttons',       [6, 7])
        self.declare_parameter('loop_laps',             20)
        self.declare_parameter('kp_pos',                 1.5)
        self.declare_parameter('kp_heading',             2.0)
        # Feedforward. The body velocity lags the command by ~120-200 ms and the
        # open-loop translation reaches ~97.4% of the commanded speed (stadium
        # 14:59, 2026-10-23): with P only, that leaves ~a*tau/kp wide in the
        # turns and dv/kp behind. accel_ff_tau [s] adds tau*a_ref, vel_ff_scale
        # scales v_ref. Tuned 2026-11-13 (ellipse, 6 m/s): tau 0.25, scale 1.0
        # (1.026 ran ~6 cm ahead once tau was on).
        self.declare_parameter('accel_ff_tau',           0.25)
        self.declare_parameter('vel_ff_scale',           1.0)
        # Planner limits. a is the total horizontal acceleration (tangential +
        # centripetal). 10 m/s^2 is above the measured grip circle (~4-5 m/s^2
        # on rc99), deliberately: slip is to be mitigated separately (2026-10-20).
        # wheel_max keeps headroom under the ~176 rad/s motor saturation for
        # the yaw loop and the feedback terms.
        self.declare_parameter('max_linear_vel',         8.0)
        self.declare_parameter('max_linear_acc',        10.0)
        # Braking limit for the planner, 0 = max_linear_acc. rc99 brakes harder
        # than it accelerates (~4 vs ~3.3 m/s^2 on the 2026-11-13 straights).
        self.declare_parameter('max_linear_decel',       0.0)
        self.declare_parameter('max_angular_vel',        3.0)
        self.declare_parameter('max_angular_acc',        6.0)
        self.declare_parameter('max_wheel_speed',      150.0)
        self.declare_parameter('max_tracking_error',     0.5)
        # Pose jump guard (while driving a plan): a pose further than
        # pose_jump_dist + (|v_cmd| + 1 m/s)*dt or pose_jump_yaw + w_max*dt from the last
        # accepted one is ignored; pose_jump_abort of them in a row stop the
        # robot. 2026-12-03: Vicon fitted rc00's object onto rc08's markers --
        # yaw 86 -> 7 deg, then a 2.6 m position jump -- and the follower,
        # trusting it, turned rc00 by ~60 deg at speed.
        self.declare_parameter('pose_jump_dist',         0.3)
        self.declare_parameter('pose_jump_yaw',          0.5)
        self.declare_parameter('pose_jump_abort',         10)
        # Controlled-stop deceleration [m/s^2] (0 = zero twist, the old stop).
        # Straight runs braked at ~4 m/s^2 without sliding at a_max 3.5; 5.5 slid.
        # Try 3.5; the default moves there after a validating bag.
        self.declare_parameter('abort_decel',            0.0)
        self.declare_parameter('settle_timeout',         2.0)
        self.declare_parameter('goal_tolerance_pos',    0.05)
        self.declare_parameter('goal_tolerance_heading', 0.1)
        self.declare_parameter('use_vicon',            False)
        self.declare_parameter('plan_frame',          'odom')
        self.declare_parameter('odom_topic',          '/odom')
        self.declare_parameter('vicon_pose_topic', '/rc99/vicon_pose')
        self.declare_parameter('imu_topic', '/imu_broadcaster/imu')
        self.declare_parameter('cmd_vel_topic',    '/cmd_vel')
        self.declare_parameter('goal_pose_topic', '/goal_pose')
        self.declare_parameter('trajectory_topic', '/wp_follower/trajectory')
        self.declare_parameter('status_topic',     '/wp_follower/status')
        # A dispatched plan starting further ahead than this means the clocks
        # disagree, not a planner that thinks that far ahead.
        self.declare_parameter('dispatch_max_lead',      5.0)
        # Its first point vs where the robot will be at t_start (the current
        # plan's reference then, or the pose when idle).
        self.declare_parameter('dispatch_start_tol',     0.2)
        # Slack on the limit check: finite-difference peaks of sampled plans
        # run a few % over the analytic ones.
        self.declare_parameter('dispatch_limit_tol',     1.05)
        self.declare_parameter('arena_x_min', -10.0)
        self.declare_parameter('arena_x_max',  10.0)
        self.declare_parameter('arena_y_min',  -5.0)
        self.declare_parameter('arena_y_max',   5.0)
        # VFH obstacle avoidance on top of the plan (vfh_avoid.Avoider), obstacles from
        # vicon_obstacles.py. No replanning: the follower slows/deflects around them,
        # holds its reference clock back meanwhile (so the tracking abort does not fire),
        # and stops with 'blocked' after avoid_block_timeout. Needs use_vicon (plan_frame
        # = the obstacles' frame). Dispatched (fleet) plans are timed against each other
        # and stay untouched unless avoid_dispatched.
        self.declare_parameter('avoid',                False)
        self.declare_parameter('avoid_dispatched',     False)
        self.declare_parameter('avoid_topic',          '/vicon_obstacles')
        self.declare_parameter('avoid_stale',           0.5)    # no obstacle message for this long -> stop
        self.declare_parameter('avoid_max_error',       2.0)    # corridor around the reference while avoiding
        self.declare_parameter('avoid_block_timeout',  10.0)
        self.declare_parameter('avoid_robot_radius',    0.25)
        self.declare_parameter('avoid_margin',          0.12)
        self.declare_parameter('avoid_a_brake',         3.0)    # below the ~4 m/s^2 the robot really brakes at
        self.declare_parameter('avoid_latency',         0.2)
        # Obstacle-aware routing in plan(): A* on a route_cell lattice between consecutive
        # waypoints (they stay mandatory), then the spline, checked against the same
        # obstacles (grid_planner.py). route_inflate must exceed the avoider's
        # robot_radius + margin (0.37) so a planned path does not make it flinch.
        # Refuses to plan (no guess) without a fresh obstacle feed or a route.
        self.declare_parameter('route',                False)
        self.declare_parameter('route_cell',            1.0)
        self.declare_parameter('route_inflate',         0.42)
        self.declare_parameter('route_wall',            0.3)    # centres stay this far inside the arena

        p = self.get_parameter
        self._dt      = 1.0 / p('control_rate').value
        self._kp_pos  = p('kp_pos').value
        self._kp_hdg  = p('kp_heading').value
        self._ff_tau  = p('accel_ff_tau').value
        self._ff_v    = p('vel_ff_scale').value
        self._limits  = dict(v_max=p('max_linear_vel').value, a_max=p('max_linear_acc').value,
                             w_max=p('max_angular_vel').value, alpha_max=p('max_angular_acc').value,
                             wheel_max=p('max_wheel_speed').value, a_dec=p('max_linear_decel').value)
        self._max_err = p('max_tracking_error').value
        self._jump_dist = p('pose_jump_dist').value
        self._jump_yaw = p('pose_jump_yaw').value
        self._jump_abort = p('pose_jump_abort').value
        self._jumps = 0
        self._abort_dec = p('abort_decel').value
        self._settle  = p('settle_timeout').value
        self._tol_pos = p('goal_tolerance_pos').value
        self._tol_hdg = p('goal_tolerance_heading').value
        self._plan_frame = p('plan_frame').value
        self._max_lead = p('dispatch_max_lead').value
        self._start_tol = p('dispatch_start_tol').value
        self._limit_tol = p('dispatch_limit_tol').value
        self._arena = (
            p('arena_x_min').value, p('arena_x_max').value,
            p('arena_y_min').value, p('arena_y_max').value,
        )
        self._avoid = p('avoid').value
        self._avoid_dispatched = p('avoid_dispatched').value
        self._route = p('route').value
        self._route_kw = dict(cell=p('route_cell').value, inflate=p('route_inflate').value,
                              wall=p('route_wall').value)
        self._avoid_stale = p('avoid_stale').value
        self._avoid_max_err = p('avoid_max_error').value
        self._av = vfh_avoid.Avoider(
            robot_radius=p('avoid_robot_radius').value, margin=p('avoid_margin').value,
            a_brake=p('avoid_a_brake').value, latency=p('avoid_latency').value,
            block_timeout=p('avoid_block_timeout').value)
        self._obs = None     # latest obstacles: (outline (N, 2) in plan_frame, receive time s, outline + fill (N, 3))

        # ── Shared pose state (written by ROS thread) ────────────────────
        self._pose_lock = threading.Lock()
        self._x = self._y = self._yaw = 0.0
        self._pose_ready = False
        self._pose_stamp = None
        self._gyro = deque(maxlen=400)   # (stamp s, wz): 2 s at 200 Hz
        self._hist = deque(maxlen=100)   # (stamp s, x, y): 0.5 s of Vicon, for the abort velocity
        self._last_vw = (0.0, 0.0)       # last commanded world velocity (fallback)
        self._brake = None               # controlled stop: (t0 s, vx_w, vy_w, yaw_hold)

        # ── Trajectory state (written by Qt thread via plan()) ───────────
        self._path_lock = threading.Lock()
        self._traj: path_trajectory.Trajectory | None = None
        self._path_x: np.ndarray | None = None
        self._path_v: np.ndarray | None = None
        self._path_y: np.ndarray | None = None
        self._t0 = None

        self._running = False  # GIL-safe bool flag
        # Dispatch: (t_start Time, Trajectory) waiting for its start, and the
        # t_start of the dispatched plan being driven (None = a panel/RViz plan).
        self._pending = None
        self._dispatched = None
        # In-process intake (submit) and status out (status_hook(json str)),
        # for robot_bridge --in-process; the topics work either way.
        self._inbox = deque()
        self.status_hook = None

        # ── ROS interfaces ───────────────────────────────────────────────
        if p('use_vicon').value:
            pose_topic = p('vicon_pose_topic').value
            self._sub_pose = self.create_subscription(
                PoseWithCovarianceStamped, pose_topic, self._pose_cb, 10)
            # Vicon reaches rc99 in bursts up to ~0.4 s late; the gyro brings
            # its yaw up to now for the world->body rotation (_yaw_now).
            self._sub_imu = self.create_subscription(Imu, p('imu_topic').value, self._imu_cb, 50)
        else:
            pose_topic = p('odom_topic').value
            self._sub_pose = self.create_subscription(
                Odometry, pose_topic, self._pose_cb, 10)
        if not p('nav2').value:     # with nav2 the BT navigator owns /goal_pose
            self._sub_goal = self.create_subscription(
                PoseStamped, p('goal_pose_topic').value, self._goal_cb, 10)
        self._abort_buttons = list(p('abort_buttons').value)
        self._sub_joy = self.create_subscription(Joy, p('joy_topic').value, self._joy_cb, 10)
        self._pub_cmd = self.create_publisher(Twist, p('cmd_vel_topic').value, 10)
        self._pub_err = self.create_publisher(Vector3Stamped, '/wp_follower/tracking_error', 10)
        self._sub_traj = self.create_subscription(
            MultiDOFJointTrajectory, p('trajectory_topic').value, self._traj_cb, 10)
        self._pub_status = self.create_publisher(String, p('status_topic').value, 10)
        if self._avoid or self._route:
            self.create_subscription(PointCloud2, p('avoid_topic').value, self._obs_cb, 1)
        self._inbox_gc = self.create_guard_condition(self._drain_inbox)
        # Latched: a late RViz or plan_laser.py still gets the current plan.
        self._pub_viz = self.create_publisher(
            MarkerArray, '/plan', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.create_timer(self._dt, self._control_loop)
        self.get_logger().info(f'wp_follower started. Pose source: {pose_topic}')

    # ── Properties ──────────────────────────────────────────────────────

    @property
    def pose(self) -> tuple[float, float, float] | None:
        with self._pose_lock:
            if not self._pose_ready:
                return None
            return (self._x, self._y, self._yaw)

    @property
    def is_running(self) -> bool:
        # Braking counts: a plan starts from rest, so goals wait for the stop.
        return self._running or self._brake is not None

    # ── ROS callbacks ───────────────────────────────────────────────────

    def _pose_cb(self, msg) -> None:
        """Odometry or PoseWithCovarianceStamped: both carry .pose.pose."""
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        yaw = _yaw(msg.pose.pose.orientation)
        stamp = Time.from_msg(msg.header.stamp)
        if self._running and self._pose_ready and self._jump_guard(x, y, yaw, stamp):
            return
        with self._pose_lock:
            self._x, self._y, self._yaw = x, y, yaw
            self._pose_stamp = stamp
            self._pose_ready = True
            self._hist.append((self._pose_stamp.nanoseconds * 1e-9, self._x, self._y))

    def _obs_cb(self, msg) -> None:
        """vicon_obstacles.py: outline points (x, y, z float32) in the plan frame."""
        if msg.header.frame_id != self._plan_frame:
            self.get_logger().warn(f'obstacles in "{msg.header.frame_id}", plans are in '
                                   f'"{self._plan_frame}": ignored (avoidance will stop the robot)',
                                   throttle_duration_sec=5.0)
            return
        a = np.frombuffer(msg.data, np.float32).reshape(-1, msg.point_step // 4).astype(float)
        # z = 0: outline (VFH), z = 1: interior fill (only the route planner needs it)
        self._obs = (a[a[:, 2] < 0.5, :2], self.get_clock().now().nanoseconds * 1e-9, a)

    def _avoiding_on(self) -> bool:
        return self._avoid and (self._dispatched is None or self._avoid_dispatched)

    def _jump_guard(self, x, y, yaw, stamp) -> bool:
        """True = drop this pose: it is further from the last accepted one than
        the robot can move in the time between them (a mis-fit or swapped
        Vicon object). pose_jump_abort in a row stop the plan."""
        dt = max((stamp - self._pose_stamp).nanoseconds * 1e-9, 0.0)
        jump = math.hypot(x - self._x, y - self._y)
        turn = abs(_wrap_angle(yaw - self._yaw))
        # Allowance from what the robot is doing (its commanded speed + 1 m/s),
        # not v_max: at v_max (8 m/s) a 1 m offset that stays became plausible
        # after ~90 ms, before pose_jump_abort samples had gone by. A real
        # dropout of 0.3 s at 3 m/s (0.9 m) still fits: 0.3 + 4 * 0.3 = 1.5 m.
        speed = math.hypot(*self._last_vw) + 1.0
        if (jump <= self._jump_dist + speed * dt
                and turn <= self._jump_yaw + self._limits['w_max'] * dt):
            self._jumps = 0
            return False
        self._jumps += 1
        if self._jumps == 1:
            self.get_logger().warn(f'pose jump ignored: {jump:.2f} m / {math.degrees(turn):.0f} deg in {dt * 1e3:.0f} ms')
        if self._jumps >= self._jump_abort:
            self._jumps = 0
            self._finish(False, f'pose source jumping ({self._jump_abort} samples in a row, last {jump:.2f} m / '
                                f'{math.degrees(turn):.0f} deg): stopped', brake=True)
        return True

    def _imu_cb(self, msg: Imu) -> None:
        self._gyro.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, msg.angular_velocity.z))

    def _yaw_now(self, yaw: float, stamp: Time) -> float:
        """Pose yaw at `stamp` advanced to now by the gyro samples since then.

        Stadium bag rosbag2_2026_10_23-14_59_47, lap 18: Vicon arrived 300-400 ms
        late, the rotation used a yaw ~15 deg behind mid-turn and sent the robot
        sideways at up to 1.45 m/s, which tripped the tracking abort. With the
        gyro-advanced yaw the replay error was 0.38 m/s, the same as a true yaw.
        No samples (odom pose source or no IMU) -> yaw unchanged."""
        t_prev = stamp.nanoseconds * 1e-9
        for t, wz in list(self._gyro):
            if t > t_prev:
                yaw += wz * (t - t_prev)
                t_prev = t
        return yaw

    def _joy_cb(self, msg: Joy) -> None:
        if not any(b < len(msg.buttons) and msg.buttons[b] for b in self._abort_buttons):
            return
        if self._running:
            self._finish(False, 'aborted: joystick deadman pressed (operator takeover)')
        elif self._brake is not None:
            self._brake = None
            self._pub_cmd.publish(Twist())
            self.get_logger().warn('controlled stop cancelled: deadman pressed (operator takeover)')

    def in_bounds(self, x: float, y: float) -> bool:
        x_min, x_max, y_min, y_max = self._arena
        return x_min <= x <= x_max and y_min <= y <= y_max

    @property
    def arena(self) -> tuple[float, float, float, float]:
        return self._arena

    def _goal_cb(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        yaw = _yaw(q)
        x, y = msg.pose.position.x, msg.pose.position.y
        if msg.header.frame_id and msg.header.frame_id.lstrip('/') != self._plan_frame:
            # Coordinates in another frame would be driven to as if they were
            # plan_frame ones (RViz fixed frame odom vs Vicon map: metres off).
            self.get_logger().warn(
                f'goal in frame "{msg.header.frame_id}" rejected: plans are in '
                f'"{self._plan_frame}" -- set the RViz fixed frame to it')
            return
        if not self.in_bounds(x, y):
            x_min, x_max, y_min, y_max = self._arena
            self.get_logger().warn(
                f'Waypoint ({x:.2f}, {y:.2f}) outside arena '
                f'x=[{x_min}, {x_max}] y=[{y_min}, {y_max}] — rejected.')
            return
        self._on_goal_cb(x, y, yaw)

    # ── Path planning ────────────────────────────────────────────────────

    def plan(self, waypoints: list[tuple[float, float, float]], show_len: float | None = None) -> bool:
        """Plan the timed trajectory (first waypoint = current pose). Thread-safe write.
        show_len: draw only the first show_len metres of the path in /plan."""
        try:
            if self._route:
                obs = self._obs
                if obs is None or self.get_clock().now().nanoseconds * 1e-9 - obs[1] > self._avoid_stale:
                    raise ValueError('no fresh obstacle feed, not planning blind')
                traj = grid_planner.plan_through(waypoints, obs[2], self._arena, self._limits, **self._route_kw)
                self._av.set_known(obs[0])      # what this plan routes around: the avoider's business is the rest
            else:
                traj = path_trajectory.plan(waypoints, **self._limits)
                self._av.set_known(None)
        except (ValueError, np.linalg.LinAlgError) as exc:     # grid_planner.NoPath is a ValueError
            self.get_logger().warn(f'planning failed: {exc}')
            return False
        _, P, V, _ = traj.grid(0.02)
        if show_len is not None:
            arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P[:, :2], axis=0).T))]
            P, V = P[arc <= show_len], V[arc <= show_len]
        p = traj.peaks()
        self.get_logger().info(
            f'trajectory: {len(waypoints)} points, {traj.duration:.2f} s, peak v {p["v"]:.2f} m/s, '
            f'a {p["a"]:.2f} m/s^2, wz {p["w"]:.2f} rad/s, wheel {p["wheel"]:.0f} rad/s')
        with self._path_lock:
            self._traj = traj
            self._path_x, self._path_y = P[:, 0], P[:, 1]
            self._path_v = np.hypot(V[:, 0], V[:, 1])
        return True

    # ── Execution control ────────────────────────────────────────────────

    def start(self) -> None:
        self._brake = None
        self._av.reset()
        self._t0 = self.get_clock().now()
        self._running = True

    def stop(self) -> None:
        self._running = False
        self._end_dispatch(False, 'stopped')
        self._begin_brake()

    def _finish(self, ok: bool, why: str, brake: bool = False) -> None:
        self._running = False
        self._end_dispatch(ok, why)
        if brake:
            self._begin_brake()
        else:
            self._brake = None
            self._pub_cmd.publish(Twist())
        # Separate call sites: rclpy refuses one line logging at two severities.
        if ok:
            self.get_logger().info(why)
            self.clear_markers()
        else:
            self.get_logger().warn(why)
        self._on_done_cb(ok, why)

    # ── Dispatch (plans timed by the fleet planner) ──────────────────────

    def _status(self, event: str, t_start: Time, **kw) -> None:
        # pose: where the robot is (plan_frame), so after an abort the planner
        # knows where it stopped and can reserve that spot instead of its plan.
        pose = self.pose
        msg = String()
        msg.data = json.dumps({'event': event, 't_start_ns': t_start.nanoseconds,
                               'now_ns': self.get_clock().now().nanoseconds,
                               'pose': None if pose is None else [round(v, 4) for v in pose], **kw})
        self._pub_status.publish(msg)
        if self.status_hook is not None:
            self.status_hook(msg.data)

    def _end_dispatch(self, ok: bool, why: str) -> None:
        # Reaching the goal keeps a plan already sent for afterwards; an abort
        # drops it -- the robot has left its schedule, the planner must replan.
        if not ok:
            self._pending = None
        if self._dispatched is not None:
            self._status('done' if ok else 'aborted', self._dispatched, reason=why)
            self._dispatched = None

    def submit(self, frame: str, t_start_ns: int, ts, P, V=None, A=None) -> None:
        """In-process intake, callable from any thread (robot_bridge --in-process).

        Same checks and answers as trajectory_topic, without the ROS message: on a
        Jetson, building, serialising and unpacking a 500-point
        MultiDOFJointTrajectory in Python cost ~90 ms of a 10 s plan's ~150 ms
        round trip (rc00, 2026-12-03). The plan is handed to the executor thread
        through a guard condition, so it is checked where the control loop runs."""
        t_start = Time(nanoseconds=int(t_start_ns), clock_type=self.get_clock().clock_type)
        self._inbox.append((frame, t_start, ts, P, V, A))
        self._inbox_gc.trigger()

    def _drain_inbox(self) -> None:
        while self._inbox:
            self._accept(*self._inbox.popleft())

    def _traj_cb(self, msg: MultiDOFJointTrajectory) -> None:
        t_start = Time.from_msg(msg.header.stamp)
        pts = msg.points
        if any(not pt.transforms for pt in pts):
            self._refuse(t_start, 'a point without transforms[0]')
            return
        ts = [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in pts]
        P = [(pt.transforms[0].translation.x, pt.transforms[0].translation.y,
              _yaw(pt.transforms[0].rotation)) for pt in pts]
        V = A = None
        if all(pt.velocities for pt in pts):
            V = [(pt.velocities[0].linear.x, pt.velocities[0].linear.y, pt.velocities[0].angular.z) for pt in pts]
        if all(pt.accelerations for pt in pts):
            A = [(pt.accelerations[0].linear.x, pt.accelerations[0].linear.y,
                  pt.accelerations[0].angular.z) for pt in pts]
        self._accept(msg.header.frame_id, t_start, ts, P, V, A)

    def _refuse(self, t_start: Time, why: str) -> None:
        self.get_logger().warn(f'dispatched trajectory rejected: {why}')
        self._status('traj_nack', t_start, reason=why)

    def _accept(self, frame, t_start, ts, P, V, A) -> None:
        try:
            traj = self._check_dispatch(frame, t_start, ts, P, V, A)
        except ValueError as exc:
            self._refuse(t_start, str(exc))
            return
        self._pending = (t_start, traj)
        self._status('traj_ack', t_start, duration=traj.duration)

    def _check_dispatch(self, frame, t_start: Time, ts, P, V, A) -> path_trajectory.Trajectory:
        """The dispatched plan as a Trajectory, or ValueError(why it is refused)."""
        if frame.lstrip('/') != self._plan_frame:
            raise ValueError(f'frame "{frame}", plans are in "{self._plan_frame}"')
        if self._brake is not None:
            raise ValueError('braking (controlled stop in progress)')
        if self._running and self._dispatched is None:
            raise ValueError('busy driving a panel/RViz plan')
        lead = (t_start - self.get_clock().now()).nanoseconds * 1e-9
        if lead < 0.0:
            raise ValueError(f'start already passed by {-lead * 1e3:.0f} ms')
        if lead > self._max_lead:
            raise ValueError(f'start {lead:.1f} s ahead > {self._max_lead} s: clocks out of sync?')
        traj = path_trajectory.from_samples(ts, P, V, A)   # ValueError on bad samples

        lim, k, pk = self._limits, self._limit_tol, traj.peaks()
        for name, peak, cap in (('v', pk['v'], lim['v_max']), ('wheel', pk['wheel'], lim['wheel_max']),
                                ('a', pk['a'], max(lim['a_max'], lim['a_dec'])), ('wz', pk['w'], lim['w_max'])):
            if peak > cap * k:
                raise ValueError(f'peak {name} {peak:.2f} over the limit {cap:.2f}')

        # Where the robot will be at t_start: on the plan active then (a pending
        # one that starts earlier, else the current one), or parked.
        base = self._pending if self._pending and self._pending[0] <= t_start else (
            (self._t0, self._traj) if self._running else None)
        if base is not None:
            expect = base[1].sample((t_start - base[0]).nanoseconds * 1e-9)[0][:2]
        else:
            pose = self.pose
            if pose is None:
                raise ValueError('no pose yet')
            expect = pose[:2]
        gap = math.hypot(traj.P[0, 0] - expect[0], traj.P[0, 1] - expect[1])
        if gap > self._start_tol:
            raise ValueError(f'starts {gap:.2f} m from where the robot will be (> {self._start_tol} m)')
        return traj

    def _begin_dispatched(self, t_start: Time, traj: path_trajectory.Trajectory) -> None:
        P, V = traj.P, traj.V
        with self._path_lock:
            self._traj = traj
            self._path_x, self._path_y = P[:, 0], P[:, 1]
            self._path_v = np.hypot(V[:, 0], V[:, 1])
        self._brake = None
        self._av.reset()
        self._t0 = t_start
        self._dispatched = t_start
        self._running = True
        late = (self.get_clock().now() - t_start).nanoseconds * 1e-6
        self._status('exec_begin', t_start, late_ms=round(late, 1))
        self.publish_markers([])

    # ── Control loop (ROS timer) ─────────────────────────────────────────

    def _world_velocity(self, now: float) -> tuple[float, float, float]:
        """(vx, vy, t): body velocity in the world frame from the last ~0.1 s of
        poses (the wheels may be spinning or locked) and the time it refers to;
        the last command at `now` if there is no usable history."""
        h = list(self._hist)
        if len(h) >= 2:
            t1, x1, y1 = h[-1]
            t0, x0, y0 = next((s for s in reversed(h) if t1 - s[0] >= 0.1), h[0])
            if t1 - t0 > 0.02 and now - t1 < 0.5:
                return (x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0), 0.5 * (t0 + t1)
        return (*self._last_vw, now)

    def _begin_brake(self) -> None:
        if self._abort_dec <= 0.0 or not self._pose_ready:
            self._brake = None
            self._pub_cmd.publish(Twist())
            return
        # The ramp starts when the velocity was measured (~0.13 s ago with Vicon),
        # so a robot already sliding under braking is not first pushed forward.
        now = self.get_clock().now().nanoseconds * 1e-9
        vx, vy, t_v = self._world_velocity(now)
        with self._pose_lock:
            yaw, stamp = self._yaw, self._pose_stamp
        self._brake = (t_v, vx, vy, self._yaw_now(yaw, stamp))
        self.get_logger().warn(f'controlled stop from {math.hypot(vx, vy):.2f} m/s at {self._abort_dec} m/s^2')
        self._brake_tick()

    def _brake_tick(self) -> None:
        """Ramp the abort velocity to zero along its direction, holding the heading."""
        b = self._brake
        if b is None:
            return
        t0, vx, vy, yaw_hold = b
        v0 = math.hypot(vx, vy)
        dt = self.get_clock().now().nanoseconds * 1e-9 - t0
        k = max(v0 - self._abort_dec * dt, 0.0) / v0 if v0 > 1e-3 else 0.0
        if k == 0.0:
            self._brake = None
            self._pub_cmd.publish(Twist())
            self.get_logger().info(f'controlled stop done after {dt:.2f} s')
            return
        with self._pose_lock:
            yaw, stamp = self._yaw, self._pose_stamp
        yaw_now = self._yaw_now(yaw, stamp)
        ct, st = math.cos(yaw_now), math.sin(yaw_now)
        twist = Twist()
        twist.linear.x  =  k * (ct * vx + st * vy)
        twist.linear.y  =  k * (-st * vx + ct * vy)
        twist.angular.z = self._kp_hdg * _wrap_angle(yaw_hold - yaw_now)
        self._pub_cmd.publish(twist)

    def _control_loop(self) -> None:
        if self._brake is not None:
            self._brake_tick()
            return
        pend = self._pending
        if pend is not None and self.get_clock().now() >= pend[0]:
            self._pending = None
            self._begin_dispatched(*pend)
        if not self._running:
            return
        with self._path_lock:
            traj = self._traj
        if traj is None:
            return
        with self._pose_lock:
            x, y, yaw, stamp = self._x, self._y, self._yaw, self._pose_stamp

        # The reference clock runs behind the wall clock by the time avoidance held it (0 normally).
        t = (self.get_clock().now() - self._t0).nanoseconds * 1e-9 - self._av.lag
        _, vel, acc = traj.sample(t)
        if t >= traj.duration:
            # Past the end the reference is at rest: no feedforward. sample()
            # clips to the last sample, and a plan whose last sample still has
            # braking in it (dispatched catmull_rom plans: ~0.9 m/s^2) would
            # otherwise push back with accel_ff_tau * a against the P term and
            # park the robot tau*a/kp short: 13-14 cm on rc00/rc08, 2026-12-03.
            vel, acc = np.zeros(3), np.zeros(3)
        # Vicon arrives ~80 ms late (p95 ~400 ms): compare the pose with where the
        # plan was at the pose's stamp, not now, or the delay reads as v*delay of
        # tracking error. rc99's clock is chrony-synced to Vicon.
        t_pose = min((stamp - self._t0).nanoseconds * 1e-9 - self._av.lag, t)
        ref, vel_pose, _ = traj.sample(t_pose)
        ex, ey = ref[0] - x, ref[1] - y
        eyaw = _wrap_angle(ref[2] - yaw)
        err = math.hypot(ex, ey)
        self._publish_error(stamp, ex, ey, eyaw, vel_pose, ref[2])

        max_err = self._avoid_max_err if self._av.avoiding else self._max_err
        if err > max_err:
            self._finish(False, f'tracking error {err:.2f} m > {max_err} m at '
                                f't={t:.2f} s (pose age {(t - t_pose) * 1e3:.0f} ms): stopped', brake=True)
            return
        if t >= traj.duration:
            if err < self._tol_pos and abs(eyaw) < self._tol_hdg:
                self._finish(True, f'goal reached: {err * 1e3:.0f} mm, '
                                   f'{math.degrees(eyaw):.1f} deg, {t:.2f} s')
                return
            if t >= traj.duration + self._settle:
                self._finish(False, f'goal not settled after {self._settle} s: '
                                    f'{err * 1e3:.0f} mm, {math.degrees(eyaw):.1f} deg')
                return

        # World-frame feedforward + feedback, then into the body frame.
        vx_w = self._ff_v * vel[0] + self._ff_tau * acc[0] + self._kp_pos * ex
        vy_w = self._ff_v * vel[1] + self._ff_tau * acc[1] + self._kp_pos * ey
        yaw_now = self._yaw_now(yaw, stamp)
        ct, st = math.cos(yaw_now), math.sin(yaw_now)
        twist = Twist()
        twist.linear.x  =  ct * vx_w + st * vy_w
        twist.linear.y  = -st * vx_w + ct * vy_w
        twist.angular.z = vel[2] + self._kp_hdg * eyaw
        if self._avoiding_on():
            obs = self._obs
            fresh = obs is not None and self.get_clock().now().nanoseconds * 1e-9 - obs[1] < self._avoid_stale
            twist.linear.x, twist.linear.y = self._av.step(
                obs[0] if fresh else None, (x, y, yaw_now), (twist.linear.x, twist.linear.y), self._dt)
            if not fresh:
                self.get_logger().warn('no obstacle feed: translation stopped', throttle_duration_sec=2.0)
            elif self._av.avoiding:
                self.get_logger().info(f'avoiding: reference held back {self._av.lag:.1f} s, '
                                       f'{err:.2f} m off it', throttle_duration_sec=1.0)
            if self._av.stuck:
                self._finish(False, f'blocked for {self._av.block_timeout} s (obstacle in the way, or no obstacle feed): stopped',
                             brake=True)
                return
            vx_w = ct * twist.linear.x - st * twist.linear.y
            vy_w = st * twist.linear.x + ct * twist.linear.y
        self._last_vw = (vx_w, vy_w)
        self._pub_cmd.publish(twist)

    def _publish_error(self, stamp, ex, ey, eyaw, vel, ref_yaw) -> None:
        """x = along the plan direction (+ = robot behind), y = cross (+ = robot
        right of the plan), z = heading error. Direction from the planned velocity,
        or the planned yaw when (nearly) at rest."""
        sp = math.hypot(vel[0], vel[1])
        c, s = (vel[0] / sp, vel[1] / sp) if sp > 0.05 else (math.cos(ref_yaw), math.sin(ref_yaw))
        m = Vector3Stamped()
        m.header.stamp = stamp.to_msg()
        m.header.frame_id = self._plan_frame
        m.vector.x = ex * c + ey * s
        m.vector.y = -ex * s + ey * c
        m.vector.z = eyaw
        self._pub_err.publish(m)

    # ── Visualisation ────────────────────────────────────────────────────

    def publish_markers(
        self,
        user_waypoints: list[tuple[float, float, float]],
    ) -> None:
        """Publish path line strip (green -> yellow -> red with speed up to
        max_linear_vel; plan_laser.py projects these colours) + waypoint spheres (red)."""
        now = self.get_clock().now().to_msg()
        ma = MarkerArray()

        with self._path_lock:
            px, py, pv = self._path_x, self._path_y, self._path_v

        if px is not None:
            m = Marker()
            m.header.frame_id = self._plan_frame
            m.header.stamp = now
            m.ns, m.id = 'wp_follower', 0
            m.type   = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.02
            m.color.a = 0.9
            for vx, vy, sp in zip(px, py, pv / self._limits['v_max']):
                pt = Point()
                pt.x, pt.y, pt.z = float(vx), float(vy), 0.01
                m.points.append(pt)
                m.colors.append(ColorRGBA(r=min(1.0, 2.0 * sp), g=min(1.0, 2.0 - 2.0 * sp), b=0.0, a=0.9))
            ma.markers.append(m)

        if user_waypoints:
            sm = Marker()
            sm.header.frame_id = self._plan_frame
            sm.header.stamp = now
            sm.ns, sm.id = 'wp_follower', 1
            sm.type   = Marker.SPHERE_LIST
            sm.action = Marker.ADD
            sm.pose.orientation.w = 1.0
            sm.scale.x = sm.scale.y = sm.scale.z = 0.12
            sm.color.r, sm.color.g, sm.color.b, sm.color.a = 0.9, 0.1, 0.1, 1.0
            for wx, wy, _ in user_waypoints:
                pt = Point()
                pt.x, pt.y, pt.z = wx, wy, 0.05
                sm.points.append(pt)
            ma.markers.append(sm)

        if ma.markers:
            self._pub_viz.publish(ma)

    def clear_markers(self) -> None:
        now = self.get_clock().now().to_msg()
        ma = MarkerArray()
        for mid in (0, 1):
            m = Marker()
            m.header.frame_id = self._plan_frame
            m.header.stamp = now
            m.ns, m.id, m.action = 'wp_follower', mid, Marker.DELETE
            ma.markers.append(m)
        self._pub_viz.publish(ma)


# ─────────────────────────────────────────────────────────────────────────────
# Qt Panel
# ─────────────────────────────────────────────────────────────────────────────

class WaypointPanel(QWidget):
    """Qt5 GUI panel — runs in the main thread."""

    _sig_goal = pyqtSignal(float, float, float)
    _sig_done = pyqtSignal(bool, str)

    def __init__(self, node: WaypointFollowerNode) -> None:
        super().__init__()
        self._node = node
        self._waypoints: list[tuple[float, float, float]] = []

        self._sig_goal.connect(self._on_goal_received)
        self._sig_done.connect(self._on_done)

        self._build_ui()
        self.setWindowTitle('Waypoint Follower — Robochief')
        self.setMinimumWidth(460)

    def emit_goal(self, x: float, y: float, yaw: float) -> None:
        self._sig_goal.emit(x, y, yaw)

    def emit_done(self, ok: bool, why: str) -> None:
        self._sig_done.emit(ok, why)

    # ── UI construction ──────────────────────────────────────────────────

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setSpacing(8)
        root.setContentsMargins(10, 10, 10, 10)

        # ── Mode ──
        mode_box = QGroupBox('Input Mode')
        ml = QVBoxLayout(mode_box)

        rb_row = QHBoxLayout()
        self._rb_accum = QRadioButton('Accumulate from RViz  (/goal_pose)')
        self._rb_yaml  = QRadioButton('Load from YAML file')
        self._rb_accum.setChecked(True)
        rb_row.addWidget(self._rb_accum)
        rb_row.addWidget(self._rb_yaml)
        ml.addLayout(rb_row)

        yaml_row = QHBoxLayout()
        self._lbl_yaml = QLabel('No file loaded.')
        self._lbl_yaml.setStyleSheet('color: gray; font-style: italic;')
        self._btn_browse = QPushButton('Browse…')
        self._btn_browse.setEnabled(False)
        self._btn_browse.clicked.connect(self._browse_yaml)
        yaml_row.addWidget(self._lbl_yaml, 1)
        yaml_row.addWidget(self._btn_browse)
        ml.addLayout(yaml_row)

        self._rb_accum.toggled.connect(self._on_mode_changed)
        root.addWidget(mode_box)

        # ── Waypoint table ──
        self._table = QTableWidget(0, 4)
        self._table.setHorizontalHeaderLabels(['#', 'X (m)', 'Y (m)', 'Yaw (°)'])
        hh = self._table.horizontalHeader()
        hh.setSectionResizeMode(QHeaderView.Stretch)
        hh.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self._table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self._table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self._table.setMinimumHeight(200)
        root.addWidget(self._table)

        self._chk_loop = QCheckBox('Loop through the waypoints continuously')
        self._chk_loop.setToolTip(
            'Repeats the list without stopping at the first waypoint. Untick to stop '
            'after the current batch of laps; STOP or the joystick deadman stop at once.')
        root.addWidget(self._chk_loop)

        tbl_row = QHBoxLayout()
        self._btn_clear  = QPushButton('Clear All')
        self._btn_remove = QPushButton('Remove Selected')
        self._btn_clear.clicked.connect(self._clear_waypoints)
        self._btn_remove.clicked.connect(self._remove_selected)
        tbl_row.addWidget(self._btn_clear)
        tbl_row.addWidget(self._btn_remove)
        root.addLayout(tbl_row)

        # ── Status ──
        self._lbl_status = QLabel('No waypoints.')
        self._lbl_status.setAlignment(Qt.AlignCenter)
        self._lbl_status.setStyleSheet(
            'color: #555; font-style: italic; padding: 4px;')
        root.addWidget(self._lbl_status)

        # ── Start / Stop ──
        exec_row = QHBoxLayout()
        self._btn_start = QPushButton('▶  START')
        self._btn_stop  = QPushButton('■  STOP')
        for btn, col in [(self._btn_start, '#27ae60'),
                         (self._btn_stop,  '#c0392b')]:
            btn.setMinimumHeight(46)
            btn.setStyleSheet(
                f'QPushButton {{'
                f'  background: {col}; color: white;'
                f'  font-weight: bold; font-size: 14px; border-radius: 4px;'
                f'}}'
                f'QPushButton:disabled {{'
                f'  background: #bdc3c7; color: #7f8c8d;'
                f'}}')
        self._btn_stop.setEnabled(False)
        self._btn_start.clicked.connect(self._on_start)
        self._btn_stop.clicked.connect(self._on_stop)
        exec_row.addWidget(self._btn_start)
        exec_row.addWidget(self._btn_stop)
        root.addLayout(exec_row)

    # ── Mode ────────────────────────────────────────────────────────────

    def _on_mode_changed(self) -> None:
        yaml_mode = self._rb_yaml.isChecked()
        self._btn_browse.setEnabled(yaml_mode)
        self._lbl_yaml.setEnabled(yaml_mode)

    # ── YAML loading ─────────────────────────────────────────────────────

    def _browse_yaml(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, 'Open Waypoints YAML', '', 'YAML Files (*.yaml *.yml)')
        if path:
            self._load_yaml(path)

    def _load_yaml(self, path: str) -> None:
        try:
            with open(path) as f:
                data = yaml.safe_load(f)
            raw = data.get('waypoints', [])
            wps: list[tuple[float, float, float]] = []
            skipped = 0
            for wp in raw:
                x   = float(wp['x'])
                y   = float(wp['y'])
                yaw = float(wp['yaw']) if 'yaw' in wp else math.nan
                if self._node.in_bounds(x, y):
                    wps.append((x, y, yaw))
                else:
                    skipped += 1
            self._waypoints = wps
            self._lbl_yaml.setText(os.path.basename(path))
            self._lbl_yaml.setStyleSheet('color: #27ae60; font-style: normal;')
            self._refresh_table()
            self._replan_preview()
            msg = f'{len(wps)} waypoint(s) loaded — press START.'
            if skipped:
                msg += f'  ({skipped} outside arena, skipped)'
                self._update_status(msg, '#e67e22')
            else:
                self._update_status(msg)
        except Exception as exc:
            self._update_status(f'YAML error: {exc}', '#c0392b')

    # ── Waypoint management ──────────────────────────────────────────────

    def _on_goal_received(self, x: float, y: float, yaw: float) -> None:
        if self._rb_yaml.isChecked() or self._node.is_running:
            return
        # Bounds check is already enforced in the ROS _goal_cb, but the signal
        # is emitted before that check so we guard here too.
        if not self._node.in_bounds(x, y):
            x_min, x_max, y_min, y_max = self._node.arena
            self._update_status(
                f'({x:.2f}, {y:.2f}) is outside arena — rejected.', '#c0392b')
            return
        self._waypoints.append((x, y, yaw))
        self._refresh_table()
        self._replan_preview()
        n = len(self._waypoints)
        self._update_status(f'{n} waypoint(s) — press START to execute.')

    def _refresh_table(self) -> None:
        self._table.setRowCount(len(self._waypoints))
        for r, (x, y, yaw) in enumerate(self._waypoints):
            yaw_str = (f'{math.degrees(yaw):.1f}°'
                       if not math.isnan(yaw) else 'auto')
            for c, text in enumerate([str(r + 1),
                                       f'{x:.3f}',
                                       f'{y:.3f}',
                                       yaw_str]):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                self._table.setItem(r, c, item)

    def _clear_waypoints(self) -> None:
        self._waypoints.clear()
        self._refresh_table()
        self._node.clear_markers()
        self._update_status('No waypoints.')

    def _remove_selected(self) -> None:
        rows = sorted(
            {i.row() for i in self._table.selectedItems()}, reverse=True)
        for r in rows:
            del self._waypoints[r]
        self._refresh_table()
        self._replan_preview()
        n = len(self._waypoints)
        self._update_status(
            f'{n} waypoint(s).' if n else 'No waypoints.')

    def _replan_preview(self) -> None:
        if not self._waypoints:
            self._node.clear_markers()
            return
        pose = self._node.pose
        wps = ([pose] + list(self._waypoints)
               if pose is not None else list(self._waypoints))
        if len(wps) >= 2:
            self._node.plan(wps)
            self._node.publish_markers(self._waypoints)

    # ── Execution ────────────────────────────────────────────────────────

    def _on_start(self) -> None:
        if not self._waypoints:
            self._update_status('No waypoints to follow.', '#c0392b')
            return
        pose = self._node.pose
        if pose is None:
            self._update_status(
                'No pose estimate — is odometry running?', '#c0392b')
            return
        looping = self._chk_loop.isChecked()
        laps = int(self._node.get_parameter('loop_laps').value) if looping else 1
        loop = list(self._waypoints)
        show = None
        if looping:
            i = path_trajectory.loop_entry(pose, loop)
            loop = loop[i:] + loop[:i]
            # Draw one lap: a 20-lap marker is ~300 KB latched over Wi-Fi, and its
            # send held cmd_vel back ~0.2 s at START (rosbag2_2026_10_23-14_44_40).
            show = math.hypot(loop[0][0] - pose[0], loop[0][1] - pose[1]) + sum(
                math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(loop, loop[1:] + loop[:1])) * 1.05
        wps = [pose] + loop * laps
        if not self._node.plan(wps, show_len=show):
            self._update_status('Path planning failed.', '#c0392b')
            return
        self._node.publish_markers(self._waypoints)
        self._node.start()
        self._set_executing(True)
        self._update_status(f'Looping ({laps} laps per plan)…' if looping else 'Executing…', '#2980b9')

    def _on_stop(self) -> None:
        self._node.stop()
        self._set_executing(False)
        self._update_status('Stopped.')

    def _on_done(self, ok: bool, why: str) -> None:
        self._set_executing(False)
        if ok and self._chk_loop.isChecked():
            self._on_start()                 # next batch of laps from where it stopped
            return
        if ok:
            self._update_status(f'All waypoints reached. ✓  ({why})', '#27ae60')
        else:
            self._update_status(why, '#c0392b')

    def _set_executing(self, active: bool) -> None:
        self._btn_start.setEnabled(not active)
        self._btn_stop.setEnabled(active)
        self._btn_clear.setEnabled(not active)
        self._btn_remove.setEnabled(not active)
        self._rb_accum.setEnabled(not active)
        self._rb_yaml.setEnabled(not active)
        self._btn_browse.setEnabled(
            not active and self._rb_yaml.isChecked())

    def _update_status(self, text: str, color: str = '#555') -> None:
        self._lbl_status.setText(text)
        self._lbl_status.setStyleSheet(
            f'color: {color}; font-style: italic; padding: 4px;')


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def main() -> None:
    rclpy.init()
    cb = {'goal': lambda x, y, yaw: None, 'done': lambda ok, why: None}
    node = WaypointFollowerNode(lambda *a: cb['goal'](*a), lambda *a: cb['done'](*a))
    if node.get_parameter('nav2').value:
        import nav2_shim
        node._nav2 = nav2_shim.Nav2Shim(node)
    ex = MultiThreadedExecutor(num_threads=4)       # the nav2 execute callbacks block
    ex.add_node(node)

    if node.get_parameter('headless').value:
        # Every RViz goal: plan from the current pose and drive it now.
        def on_goal(x: float, y: float, yaw: float) -> None:
            if node.is_running:
                node.get_logger().warn('goal ignored: still driving the previous one')
                return
            pose = node.pose
            if pose is None:
                node.get_logger().warn('goal ignored: no pose yet (is Vicon / odom publishing?)')
                return
            if node.plan([pose, (x, y, yaw)]):
                node.publish_markers([(x, y, yaw)])
                node.start()
        cb['goal'] = on_goal
        node.get_logger().info('headless: send a 2D Goal Pose in RViz to drive there')
        try:
            ex.spin()
        except KeyboardInterrupt:
            pass
        except Exception:
            if rclpy.ok():   # anything but Ctrl-C having shut the context down
                raise
    else:
        # Ctrl-C kills the process outright. rclpy's handler would only shut the
        # ROS thread down, and Qt's event loop never lets Python see the signal,
        # so the panel survived every Ctrl-C. The controller's cmd_vel timeout
        # stops the wheels 0.5 s later.
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        app = QApplication(sys.argv)
        panel = WaypointPanel(node)
        cb['goal'], cb['done'] = panel.emit_goal, panel.emit_done
        threading.Thread(target=ex.spin, daemon=True).start()
        panel.show()
        app.exec()

    if rclpy.ok():   # Ctrl-C has already shut the context down
        node.stop()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
