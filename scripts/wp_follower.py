#!/usr/bin/env python3
"""
wp_follower.py — Multi-waypoint follower with Qt5 panel.

Two input modes:
  • Accumulate — click waypoints one-by-one with the RViz 2D Goal Pose tool
  • YAML       — load a list of poses from a file

A spline preview (orange) updates in RViz as waypoints are added.
Execution begins only when START is pressed.

YAML format:
    waypoints:
      - {x: 1.0, y: 0.0, yaw: 0.0}   # yaw in radians; field is optional
      - {x: 2.0, y: 1.5}              # yaw inferred from chord direction
"""

import math
import os
import sys
import threading
import yaml

import numpy as np
from scipy.interpolate import CubicSpline

from PyQt5.QtCore import Qt, pyqtSignal, QObject          # noqa: F401
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QRadioButton, QGroupBox,
    QTableWidget, QTableWidgetItem, QFileDialog,
    QHeaderView, QAbstractItemView,
)

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import (
    SetParametersResult, ParameterDescriptor, FloatingPointRange, IntegerRange)
from geometry_msgs.msg import Point, Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker, MarkerArray
import tf_transformations


# ─────────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────────

def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _frange(lo: float, hi: float) -> ParameterDescriptor:
    """Float param with a bounded slider for rqt_reconfigure. step=0 keeps it
    continuous, so any value in [lo, hi] is still accepted (incl. from the CLI);
    a non-zero step would reject off-grid values."""
    return ParameterDescriptor(floating_point_range=[
        FloatingPointRange(from_value=float(lo), to_value=float(hi), step=0.0)])


def _irange(lo: int, hi: int) -> ParameterDescriptor:
    return ParameterDescriptor(integer_range=[
        IntegerRange(from_value=int(lo), to_value=int(hi), step=1)])


class VelocitySmoother:
    """Jerk-limited C2-continuous velocity smoother (see planner_controller.py)."""

    _HORIZON = 0.3  # s — lookahead window for desired acceleration

    def __init__(self, v_max: float, a_max: float, j_max: float) -> None:
        self._v_max = v_max
        self._a_max = a_max
        self._j_max = j_max
        self._v = 0.0
        self._a = 0.0

    def reset(self) -> None:
        self._v = 0.0
        self._a = 0.0

    def update_limits(self, v_max: float = None, a_max: float = None,
                      j_max: float = None) -> None:
        if v_max is not None: self._v_max = v_max
        if a_max is not None: self._a_max = a_max
        if j_max is not None: self._j_max = j_max

    def step(self, target_v: float, dt: float) -> float:
        target_v = max(-self._v_max, min(self._v_max, target_v))
        des_a = max(-self._a_max, min(self._a_max,
                    (target_v - self._v) / self._HORIZON))
        j = max(-self._j_max, min(self._j_max,
                (des_a - self._a) / dt))
        self._a = max(-self._a_max, min(self._a_max, self._a + j * dt))
        self._v = max(-self._v_max, min(self._v_max, self._v + self._a * dt))
        return self._v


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
        self.declare_parameter('control_rate',     50.0, _frange(10.0, 200.0))
        self.declare_parameter('lookahead_dist',    0.4, _frange(0.1, 3.0))   # virtual-target lead
        self.declare_parameter('kp_pos',            3.5, _frange(0.0, 10.0))  # position-feedback gain
        self.declare_parameter('kd_pos',            1.0, _frange(0.0, 5.0))   # velocity-error damping
        self.declare_parameter('kp_heading',        2.0, _frange(0.0, 10.0))
        self.declare_parameter('kd_heading',        0.0, _frange(0.0, 5.0))   # yaw-rate damping
        self.declare_parameter('max_linear_vel',    9.0, _frange(0.0, 12.0))
        self.declare_parameter('max_angular_vel',   4.5, _frange(0.0, 10.0))
        self.declare_parameter('max_lat_acc',       3.0, _frange(0.5, 15.0))  # cornering -> curve speed
        self.declare_parameter('max_linear_acc',    5.0, _frange(0.5, 15.0))  # longitudinal speed ramp
        self.declare_parameter('max_accel',         9.0, _frange(0.5, 20.0))  # traction envelope (smoother)
        self.declare_parameter('max_angular_acc',   3.0, _frange(0.5, 20.0))
        self.declare_parameter('max_linear_jerk',  25.0, _frange(1.0, 50.0))
        self.declare_parameter('max_angular_jerk', 15.0, _frange(1.0, 50.0))
        self.declare_parameter('goal_tolerance_pos',     0.05, _frange(0.01, 1.0))
        self.declare_parameter('goal_tolerance_heading', 0.10, _frange(0.01, 1.0))
        self.declare_parameter('spline_tension',    0.4, _frange(0.1, 1.0))
        self.declare_parameter('pts_per_segment',   100, _irange(20, 500))
        self.declare_parameter('use_vicon',            False)
        self.declare_parameter('plan_frame',           'odom')
        self.declare_parameter('odom_topic',          '/odom')
        self.declare_parameter('vicon_topic',    '/odom_vicon')
        self.declare_parameter('cmd_vel_topic',    '/cmd_vel')
        self.declare_parameter('goal_pose_topic', '/goal_pose')
        self.declare_parameter('arena_x_min', -10.0)
        self.declare_parameter('arena_x_max',  10.0)
        self.declare_parameter('arena_y_min',  -5.0)
        self.declare_parameter('arena_y_max',   5.0)

        p = self.get_parameter
        self._dt      = 1.0 / p('control_rate').value
        self._lhd     = p('lookahead_dist').value
        self._kp_pos  = p('kp_pos').value
        self._kd_pos  = p('kd_pos').value
        self._kp_hdg  = p('kp_heading').value
        self._kd_hdg  = p('kd_heading').value
        self._v_max   = p('max_linear_vel').value
        self._w_max   = p('max_angular_vel').value
        self._a_lat   = p('max_lat_acc').value
        self._a_lon   = p('max_linear_acc').value
        self._a_env   = p('max_accel').value
        self._tol_pos = p('goal_tolerance_pos').value
        self._tol_hdg = p('goal_tolerance_heading').value
        self._tension = p('spline_tension').value
        self._n_seg   = int(p('pts_per_segment').value)
        self._arena = (
            p('arena_x_min').value, p('arena_x_max').value,
            p('arena_y_min').value, p('arena_y_max').value,
        )

        # ── Shared pose state (written by ROS thread) ────────────────────
        self._pose_lock = threading.Lock()
        self._x = self._y = self._yaw = 0.0
        self._odom_vx = self._odom_vy = self._odom_wz = 0.0
        self._pose_ready = False

        # ── Path state (written by Qt thread via plan()) ─────────────────
        self._path_lock = threading.Lock()
        self._path_x:   np.ndarray | None = None
        self._path_y:   np.ndarray | None = None
        self._path_yaw: np.ndarray | None = None
        self._arc:      np.ndarray | None = None
        self._vprof:    np.ndarray | None = None   # curvature-limited speed profile
        self._arc_total   = 0.0
        self._arc_idx     = 0          # robot projection (monotone)
        self._s_ref       = 0.0        # virtual-target arc position (monotone)
        self._final_yaw   = 0.0
        self._closed      = False                  # path forms a closed loop

        self._running = False  # GIL-safe bool flag

        # ── Velocity smoothers ───────────────────────────────────────────
        # The linear smoothers limit the WORLD-frame velocity vector. Their
        # accel cap is the traction envelope (max_accel), NOT the longitudinal
        # ramp — the vector must be free to rotate at v²/R around curves, which
        # the speed profile already keeps within budget.
        la = p('max_accel').value
        lj = p('max_linear_jerk').value
        aa = p('max_angular_acc').value
        aj = p('max_angular_jerk').value
        self._sx = VelocitySmoother(self._v_max, la, lj)
        self._sy = VelocitySmoother(self._v_max, la, lj)
        self._sr = VelocitySmoother(self._w_max, aa, aj)

        self._plan_frame = p('plan_frame').value

        # ── ROS interfaces ───────────────────────────────────────────────
        pose_topic = (p('vicon_topic').value if p('use_vicon').value
                      else p('odom_topic').value)
        self._sub_pose = self.create_subscription(
            Odometry, pose_topic, self._odom_cb, 10)
        self._sub_goal = self.create_subscription(
            PoseStamped, p('goal_pose_topic').value, self._goal_cb, 10)
        self._pub_cmd = self.create_publisher(Twist, p('cmd_vel_topic').value, 10)
        self._pub_viz = self.create_publisher(MarkerArray, '/plan', 10)

        self.create_timer(self._dt, self._control_loop)

        _diag_signals = [
            'pos_error', 'heading_error',
            'cross_track_error', 'along_track_error',
            'v_target',
            'cmd_vx', 'cmd_vy', 'cmd_wz',
            'odom_vx', 'odom_vy',
        ]
        self._diag = {
            s: self.create_publisher(Float64, f'control_diagnostics/{s}', 10)
            for s in _diag_signals
        }

        self.add_on_set_parameters_callback(self._on_params_changed)
        self.get_logger().info(f'wp_follower started. Pose source: {pose_topic}')

    # ── Parameter callback ───────────────────────────────────────────────

    def _on_params_changed(self, params) -> SetParametersResult:
        for p in params:
            n, v = p.name, p.value
            if   n == 'lookahead_dist':        self._lhd     = v
            elif n == 'kp_pos':                self._kp_pos  = v
            elif n == 'kd_pos':                self._kd_pos  = v
            elif n == 'kp_heading':            self._kp_hdg  = v
            elif n == 'kd_heading':            self._kd_hdg  = v
            elif n == 'max_lat_acc':           self._a_lat   = v
            elif n == 'goal_tolerance_pos':    self._tol_pos = v
            elif n == 'goal_tolerance_heading':self._tol_hdg = v
            elif n == 'spline_tension':        self._tension = v
            elif n == 'pts_per_segment':       self._n_seg   = int(v)
            elif n == 'max_linear_vel':
                self._v_max = v
                self._sx.update_limits(v_max=v)
                self._sy.update_limits(v_max=v)
            elif n == 'max_angular_vel':
                self._w_max = v
                self._sr.update_limits(v_max=v)
            elif n == 'max_linear_acc':        self._a_lon = v
            elif n == 'max_accel':
                self._a_env = v
                self._sx.update_limits(a_max=v)
                self._sy.update_limits(a_max=v)
            elif n == 'max_angular_acc':
                self._sr.update_limits(a_max=v)
            elif n == 'max_linear_jerk':
                self._sx.update_limits(j_max=v)
                self._sy.update_limits(j_max=v)
            elif n == 'max_angular_jerk':
                self._sr.update_limits(j_max=v)
        return SetParametersResult(successful=True)

    # ── Properties ──────────────────────────────────────────────────────

    @property
    def pose(self) -> tuple[float, float, float] | None:
        with self._pose_lock:
            if not self._pose_ready:
                return None
            return (self._x, self._y, self._yaw)

    @property
    def is_running(self) -> bool:
        return self._running

    # ── ROS callbacks ───────────────────────────────────────────────────

    def _odom_cb(self, msg: Odometry) -> None:
        with self._pose_lock:
            self._x = msg.pose.pose.position.x
            self._y = msg.pose.pose.position.y
            q = msg.pose.pose.orientation
            _, _, self._yaw = tf_transformations.euler_from_quaternion(
                [q.x, q.y, q.z, q.w])
            self._odom_vx = msg.twist.twist.linear.x
            self._odom_vy = msg.twist.twist.linear.y
            self._odom_wz = msg.twist.twist.angular.z
            self._pose_ready = True

    def in_bounds(self, x: float, y: float) -> bool:
        x_min, x_max, y_min, y_max = self._arena
        return x_min <= x <= x_max and y_min <= y <= y_max

    @property
    def arena(self) -> tuple[float, float, float, float]:
        return self._arena

    def _goal_cb(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        _, _, yaw = tf_transformations.euler_from_quaternion(
            [q.x, q.y, q.z, q.w])
        x, y = msg.pose.position.x, msg.pose.position.y
        if not self.in_bounds(x, y):
            x_min, x_max, y_min, y_max = self._arena
            self.get_logger().warn(
                f'Waypoint ({x:.2f}, {y:.2f}) outside arena '
                f'x=[{x_min}, {x_max}] y=[{y_min}, {y_max}] — rejected.')
            return
        self._on_goal_cb(x, y, yaw)

    # ── Path planning ────────────────────────────────────────────────────

    # Two waypoints whose ends are closer than this are treated as a closed
    # loop, so the path is built with a curvature-continuous periodic spline.
    _CLOSED_TOL = 0.30

    def plan(self, waypoints: list[tuple[float, float, float]]) -> bool:
        """Build a C2 (curvature-continuous) spline path and its traction-aware
        speed profile.  Thread-safe write.

        The previous per-segment cubic-Hermite build was only C1 at the
        waypoints; its curvature jumped at every join and the path turned far
        sharper than the underlying curve, which forced large slow-downs at
        high speed.  A single C2 spline removes those artefacts.
        """
        if len(waypoints) < 2:
            return False
        result = self._build_path([(x, y) for x, y, _ in waypoints])
        if result is None:
            return False
        px, py, pyaw, arc, closed = result
        vprof = self._speed_profile(px, py, pyaw, arc, v_start=self._speed())
        # Final heading: requested yaw of the last waypoint if given, else the
        # path tangent there.
        final_yaw = waypoints[-1][2]
        if final_yaw is None or math.isnan(final_yaw):
            final_yaw = float(pyaw[-1])
        with self._path_lock:
            self._path_x   = px
            self._path_y   = py
            self._path_yaw = pyaw
            self._arc      = arc
            self._vprof    = vprof
            self._arc_total  = float(arc[-1])
            self._arc_idx    = 0
            self._s_ref      = 0.0
            self._final_yaw  = final_yaw
            self._closed     = closed
        return True

    def _speed(self) -> float:
        """Current body-frame speed magnitude from odometry."""
        with self._pose_lock:
            return math.hypot(self._odom_vx, self._odom_vy)

    def _build_path(
        self, xy: list[tuple[float, float]],
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, bool] | None:
        """Fit a single C2 cubic spline through the waypoints.

        Uses a periodic spline when the first and last points coincide (a
        closed loop, e.g. a figure-8), otherwise a natural spline.  Returns
        densely-sampled (x, y, yaw, arc-length) plus a closed-loop flag.
        """
        # Drop consecutive near-duplicate points (e.g. the robot pose prepended
        # on top of a coincident first waypoint) — the parameterisation needs
        # strictly increasing chord length.
        pts: list[tuple[float, float]] = []
        for x, y in xy:
            if not pts or math.hypot(x - pts[-1][0], y - pts[-1][1]) > 1e-3:
                pts.append((x, y))
        if len(pts) < 2:
            return None

        P = np.array(pts, dtype=float)
        closed = (len(P) >= 4 and
                  math.hypot(P[0, 0] - P[-1, 0], P[0, 1] - P[-1, 1])
                  < self._CLOSED_TOL)
        if closed:
            P[-1] = P[0]            # snap exactly closed for the periodic BC
            bc = 'periodic'
        else:
            bc = 'natural'

        u = np.zeros(len(P))
        u[1:] = np.cumsum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))
        if u[-1] < 1e-6:
            return None
        cs_x = CubicSpline(u, P[:, 0], bc_type=bc)
        cs_y = CubicSpline(u, P[:, 1], bc_type=bc)

        n = max(self._n_seg * (len(P) - 1), 200)
        uf = np.linspace(0.0, u[-1], n)
        px, py = cs_x(uf), cs_y(uf)
        pyaw = np.arctan2(cs_y(uf, 1), cs_x(uf, 1))
        arc = np.zeros(n)
        arc[1:] = np.cumsum(np.hypot(np.diff(px), np.diff(py)))
        return px, py, pyaw, arc, closed

    def _speed_profile(
        self,
        px: np.ndarray, py: np.ndarray, pyaw: np.ndarray, arc: np.ndarray,
        v_start: float = 0.0,
    ) -> np.ndarray:
        """Traction-aware speed profile along the path.

        1. Curvature limit:  v <= sqrt(a_lat / |kappa|)  — the centripetal cap.
        2. Forward pass:     respect longitudinal accel from v_start.
        3. Backward pass:    respect longitudinal decel, ending at v=0 so the
           robot stops on the final waypoint.

        Curvature is the turning rate dψ/ds (continuous across the spline),
        lightly smoothed to reject numerical noise.
        """
        n = len(arc)
        psi = np.unwrap(pyaw)
        kappa = np.gradient(psi, arc)
        ds_med = max(float(np.median(np.diff(arc))), 1e-6)
        win = max(3, int(round(0.20 / ds_med)) | 1)      # ~0.2 m, odd length
        kappa = np.convolve(kappa, np.ones(win) / win, mode='same')

        v_curve = np.minimum(self._v_max,
                             np.sqrt(self._a_lat / np.maximum(np.abs(kappa), 1e-4)))
        v = v_curve.copy()

        # Forward pass — accel limit from the current speed.
        v[0] = min(v[0], v_start) if v_start > 1e-3 else v[0]
        for i in range(1, n):
            ds = arc[i] - arc[i - 1]
            v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2.0 * self._a_lon * ds))

        # Backward pass — decel limit, stop at the end.
        v[-1] = 0.0
        for i in range(n - 2, -1, -1):
            ds = arc[i + 1] - arc[i]
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2.0 * self._a_lon * ds))
        return v

    # ── Execution control ────────────────────────────────────────────────

    def start(self) -> None:
        with self._path_lock:
            self._arc_idx = 0
            self._s_ref   = 0.0
        self._sx.reset()
        self._sy.reset()
        self._sr.reset()
        self._running = True

    def stop(self) -> None:
        self._running = False
        self._sx.reset()
        self._sy.reset()
        self._sr.reset()
        self._pub_cmd.publish(Twist())

    # ── Control loop (50 Hz ROS timer) ──────────────────────────────────

    def _control_loop(self) -> None:
        if not self._running:
            return

        with self._path_lock:
            if self._path_x is None or self._vprof is None:
                return
            px, py, pyaw = self._path_x, self._path_y, self._path_yaw
            arc, arc_total = self._arc, self._arc_total
            vprof = self._vprof
            arc_idx = self._arc_idx
            s_ref = self._s_ref
            final_yaw = self._final_yaw

        with self._pose_lock:
            x, y, yaw = self._x, self._y, self._yaw
            ovx, ovy, owz = self._odom_vx, self._odom_vy, self._odom_wz

        # ── Robot projection onto the path (monotone, windowed) ───────────
        # Search only a short window ahead so the projection can never jump to a
        # later loop that revisits the same region (e.g. the origin of a fig-8).
        search_arc_limit = arc[arc_idx] + self._lhd * 3.0 + 1.0
        search_end = int(np.searchsorted(arc, search_arc_limit))
        search_end = min(max(search_end, arc_idx + 10), len(px))
        dists = np.hypot(px[arc_idx:search_end] - x,
                         py[arc_idx:search_end] - y)
        nearest = arc_idx + int(np.argmin(dists))
        s_proj = float(arc[nearest])

        # ── Goal check — only near the END of the path, so the mid-path ───
        # origin crossing of a figure-8 does not end the run early.
        fx, fy = float(px[-1]), float(py[-1])
        near_end = (arc_total - s_proj) < max(self._lhd, self._tol_pos)
        if (near_end
                and math.hypot(fx - x, fy - y) < self._tol_pos
                and abs(_wrap_angle(final_yaw - yaw)) < self._tol_hdg):
            self._running = False
            self._sx.reset(); self._sy.reset(); self._sr.reset()
            self._pub_cmd.publish(Twist())
            self.clear_markers()
            self._on_done_cb()
            return

        # ── Advance the virtual target along the path at the profile speed ─
        # The target carries the reference pose + feedforward velocity. It is
        # governed so it can never run more than `lookahead_dist` ahead of the
        # robot's own projection — that bound keeps the position error (and so
        # the feedback command) bounded even if the robot briefly falls behind.
        v_at_ref = self._interp(s_ref, arc, vprof)
        s_ref = min(s_ref + v_at_ref * self._dt, s_proj + self._lhd)
        s_ref = min(max(s_ref, s_proj), arc_total)
        with self._path_lock:
            self._arc_idx = nearest
            self._s_ref   = s_ref

        rx = self._interp(s_ref, arc, px)
        ry = self._interp(s_ref, arc, py)
        ref_tan = math.atan2(self._interp(s_ref, arc, np.sin(pyaw)),
                             self._interp(s_ref, arc, np.cos(pyaw)))
        v_ref = self._interp(s_ref, arc, vprof)

        # ── Feedforward + position feedback (+ velocity damping), world frame
        # Speed comes from the profile feedforward (no standing lag); the P term
        # corrects along- and cross-track error toward the moving target; the D
        # term damps velocity ERROR. The damping is ~0 while cruising (measured
        # ≈ feedforward, so peak speed is untouched) and becomes pure braking at
        # the goal where the feedforward decays to zero — killing end-of-path
        # overshoot/ringing. Odom twist is body-frame, so rotate it to world.
        ct, st = math.cos(yaw), math.sin(yaw)
        vmx = ct * ovx - st * ovy
        vmy = st * ovx + ct * ovy
        ffx = v_ref * math.cos(ref_tan)
        ffy = v_ref * math.sin(ref_tan)
        ex, ey = rx - x, ry - y
        vwx = ffx + self._kp_pos * ex + self._kd_pos * (ffx - vmx)
        vwy = ffy + self._kp_pos * ey + self._kd_pos * (ffy - vmy)
        mag = math.hypot(vwx, vwy)
        if mag > self._v_max:
            vwx *= self._v_max / mag
            vwy *= self._v_max / mag

        # Jerk-limit the world-frame vector (lets it rotate around curves up to
        # the traction envelope), then rotate into the body frame for cmd_vel.
        vwx = self._sx.step(vwx, self._dt)
        vwy = self._sy.step(vwy, self._dt)
        cmd_vx =  ct * vwx + st * vwy
        cmd_vy = -st * vwx + ct * vwy

        ref_yaw = final_yaw if near_end else ref_tan
        raw_wz = self._kp_hdg * _wrap_angle(ref_yaw - yaw) - self._kd_hdg * owz
        raw_wz = max(-self._w_max, min(self._w_max, raw_wz))
        cmd_wz = self._sr.step(raw_wz, self._dt)

        twist = Twist()
        twist.linear.x  = cmd_vx
        twist.linear.y  = cmd_vy
        twist.angular.z = cmd_wz
        self._pub_cmd.publish(twist)

        # Signed cross-track error at the foot point, for diagnostics.
        ph = float(pyaw[nearest])
        e_ct = (x - float(px[nearest])) * (-math.sin(ph)) \
             + (y - float(py[nearest])) * math.cos(ph)
        self._publish_diagnostics(
            px, py, pyaw, nearest,
            rx, ry, ref_tan, x, y, yaw,
            v_ref, e_ct, cmd_vx, cmd_vy, cmd_wz)

    @staticmethod
    def _interp(s: float, arc: np.ndarray, values: np.ndarray) -> float:
        """Linear-interpolate `values` at arc-length `s`."""
        i = int(np.searchsorted(arc, s))
        i = min(max(i, 1), len(arc) - 1)
        ds = arc[i] - arc[i - 1]
        f = 0.0 if ds < 1e-9 else (s - arc[i - 1]) / ds
        return float(values[i - 1] + f * (values[i] - values[i - 1]))

    # ── Diagnostics ──────────────────────────────────────────────────────

    def _publish_diagnostics(
        self,
        px: np.ndarray, py: np.ndarray, pyaw: np.ndarray, nearest: int,
        cx: float, cy: float, cyaw: float,
        x: float, y: float, yaw: float,
        v_target: float, e_ct: float,
        cmd_vx: float, cmd_vy: float, cmd_wz: float,
    ) -> None:
        def _pub(name: str, val: float) -> None:
            msg = Float64()
            msg.data = float(val)
            self._diag[name].publish(msg)

        _pub('pos_error',    math.hypot(cx - x, cy - y))
        _pub('heading_error', _wrap_angle(cyaw - yaw))
        _pub('cross_track_error', e_ct)

        if nearest < len(px):
            ph = float(pyaw[nearest])
            ex = x - float(px[nearest])
            ey = y - float(py[nearest])
            _pub('along_track_error', math.cos(ph) * ex + math.sin(ph) * ey)
        else:
            _pub('along_track_error', 0.0)

        with self._pose_lock:
            ovx, ovy = self._odom_vx, self._odom_vy

        _pub('v_target', v_target)
        _pub('cmd_vx',  cmd_vx)
        _pub('cmd_vy',  cmd_vy)
        _pub('cmd_wz',  cmd_wz)
        _pub('odom_vx', ovx)
        _pub('odom_vy', ovy)

    # ── Visualisation ────────────────────────────────────────────────────

    def publish_markers(
        self,
        user_waypoints: list[tuple[float, float, float]],
    ) -> None:
        """Publish path line strip (orange) + waypoint spheres (red)."""
        now = self.get_clock().now().to_msg()
        ma = MarkerArray()

        with self._path_lock:
            px, py = self._path_x, self._path_y

        if px is not None:
            m = Marker()
            m.header.frame_id = self._plan_frame
            m.header.stamp = now
            m.ns, m.id = 'wp_follower', 0
            m.type   = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.02
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 0.9
            for vx, vy in zip(px, py):
                pt = Point()
                pt.x, pt.y, pt.z = float(vx), float(vy), 0.01
                m.points.append(pt)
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
    _sig_done = pyqtSignal()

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

    def emit_done(self) -> None:
        self._sig_done.emit()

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
        wps = [pose] + list(self._waypoints)
        if not self._node.plan(wps):
            self._update_status('Path planning failed.', '#c0392b')
            return
        self._node.publish_markers(self._waypoints)
        self._node.start()
        self._set_executing(True)
        self._update_status('Executing…', '#2980b9')

    def _on_stop(self) -> None:
        self._node.stop()
        self._set_executing(False)
        self._update_status('Stopped.')

    def _on_done(self) -> None:
        self._set_executing(False)
        self._update_status('All waypoints reached. ✓', '#27ae60')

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
    app = QApplication(sys.argv)

    panel_ref: list[WaypointPanel | None] = [None]

    def on_goal(x: float, y: float, yaw: float) -> None:
        if panel_ref[0] is not None:
            panel_ref[0].emit_goal(x, y, yaw)

    def on_done() -> None:
        if panel_ref[0] is not None:
            panel_ref[0].emit_done()

    node  = WaypointFollowerNode(on_goal, on_done)
    panel = WaypointPanel(node)
    panel_ref[0] = panel

    ros_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    panel.show()
    app.exec()

    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
