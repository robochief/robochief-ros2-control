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
from rcl_interfaces.msg import SetParametersResult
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
        self.declare_parameter('control_rate',          50.0)
        self.declare_parameter('lookahead_dist',         0.5)
        self.declare_parameter('kp_pos',                 1.5)
        self.declare_parameter('kp_heading',             2.0)
        self.declare_parameter('max_linear_vel',         9.0)
        self.declare_parameter('max_angular_vel',        4.5)
        self.declare_parameter('max_linear_acc',         5.0)
        self.declare_parameter('max_angular_acc',        3.0)
        self.declare_parameter('max_linear_jerk',        5.0)
        self.declare_parameter('max_angular_jerk',      15.0)
        self.declare_parameter('goal_tolerance_pos',    0.05)
        self.declare_parameter('goal_tolerance_heading', 0.1)
        self.declare_parameter('spline_tension',         0.4)
        self.declare_parameter('pts_per_segment',        100)
        self.declare_parameter('use_vicon',            False)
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
        self._kp_hdg  = p('kp_heading').value
        self._v_max   = p('max_linear_vel').value
        self._w_max   = p('max_angular_vel').value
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
        self._odom_vx = self._odom_vy = 0.0
        self._pose_ready = False

        # ── Path state (written by Qt thread via plan()) ─────────────────
        self._path_lock = threading.Lock()
        self._path_x:   np.ndarray | None = None
        self._path_y:   np.ndarray | None = None
        self._path_yaw: np.ndarray | None = None
        self._arc:      np.ndarray | None = None
        self._arc_total   = 0.0
        self._arc_idx     = 0
        self._final_yaw   = 0.0

        self._running = False  # GIL-safe bool flag

        # ── Velocity smoothers ───────────────────────────────────────────
        la = p('max_linear_acc').value
        lj = p('max_linear_jerk').value
        aa = p('max_angular_acc').value
        aj = p('max_angular_jerk').value
        self._sx = VelocitySmoother(self._v_max, la, lj)
        self._sy = VelocitySmoother(self._v_max, la, lj)
        self._sr = VelocitySmoother(self._w_max, aa, aj)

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
            'raw_vx', 'raw_vy',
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
            elif n == 'kp_heading':            self._kp_hdg  = v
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
            elif n == 'max_linear_acc':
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

    def plan(self, waypoints: list[tuple[float, float, float]]) -> bool:
        """Build multi-segment cubic Hermite spline.  Thread-safe write."""
        if len(waypoints) < 2:
            return False
        pts = self._resolve_headings(list(waypoints))
        result = self._build_segments(pts)
        if result is None:
            return False
        px, py, pyaw, arc = result
        with self._path_lock:
            self._path_x   = px
            self._path_y   = py
            self._path_yaw = pyaw
            self._arc      = arc
            self._arc_total  = float(arc[-1])
            self._arc_idx    = 0
            self._final_yaw  = pts[-1][2]
        return True

    @staticmethod
    def _resolve_headings(
        pts: list[tuple[float, float, float]],
    ) -> list[tuple[float, float, float]]:
        for i, (x, y, yaw) in enumerate(pts):
            if math.isnan(yaw):
                if i == 0:
                    dx = pts[1][0] - x
                    dy = pts[1][1] - y
                elif i == len(pts) - 1:
                    dx = x - pts[i - 1][0]
                    dy = y - pts[i - 1][1]
                else:
                    dx = pts[i + 1][0] - pts[i - 1][0]
                    dy = pts[i + 1][1] - pts[i - 1][1]
                pts[i] = (x, y, math.atan2(dy, dx))
        return pts

    def _build_segments(
        self,
        pts: list[tuple[float, float, float]],
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray] | None:
        all_x: list[float] = []
        all_y: list[float] = []
        all_yaw: list[float] = []
        all_arc: list[float] = []
        arc_off = 0.0

        for i in range(len(pts) - 1):
            x0, y0, t0 = pts[i]
            x1, y1, t1 = pts[i + 1]
            dist = math.hypot(x1 - x0, y1 - y0)
            if dist < 1e-6:
                continue
            s = self._tension * dist
            t_fine = np.linspace(0.0, 1.0, self._n_seg)
            cs_x = CubicSpline([0, 1], [x0, x1],
                               bc_type=((1, s * math.cos(t0)),
                                        (1, s * math.cos(t1))))
            cs_y = CubicSpline([0, 1], [y0, y1],
                               bc_type=((1, s * math.sin(t0)),
                                        (1, s * math.sin(t1))))
            px   = cs_x(t_fine)
            py   = cs_y(t_fine)
            pyaw = np.arctan2(cs_y(t_fine, 1), cs_x(t_fine, 1))
            pyaw[0]  = t0
            pyaw[-1] = t1

            seg_arc = np.zeros(self._n_seg)
            seg_arc[1:] = np.cumsum(np.hypot(np.diff(px), np.diff(py)))

            skip = 0 if i == 0 else 1
            all_x.extend(px[skip:])
            all_y.extend(py[skip:])
            all_yaw.extend(pyaw[skip:])
            all_arc.extend((seg_arc[skip:] + arc_off).tolist())
            arc_off = all_arc[-1]

        if not all_x:
            return None
        return (np.array(all_x), np.array(all_y),
                np.array(all_yaw), np.array(all_arc))

    # ── Execution control ────────────────────────────────────────────────

    def start(self) -> None:
        with self._path_lock:
            self._arc_idx = 0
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
            if self._path_x is None:
                return
            px, py, pyaw = self._path_x, self._path_y, self._path_yaw
            arc, arc_total = self._arc, self._arc_total
            arc_idx = self._arc_idx
            final_yaw = self._final_yaw

        with self._pose_lock:
            x, y, yaw = self._x, self._y, self._yaw

        # Goal check
        fx, fy = float(px[-1]), float(py[-1])
        if (math.hypot(fx - x, fy - y) < self._tol_pos
                and abs(_wrap_angle(final_yaw - yaw)) < self._tol_hdg):
            self._running = False
            self._sx.reset(); self._sy.reset(); self._sr.reset()
            self._pub_cmd.publish(Twist())
            self.clear_markers()
            self._on_done_cb()
            return

        # Nearest-point search — windowed to avoid skipping at path crossings.
        # Only search within 3× lookahead distance ahead of current progress so
        # the search can never reach a future loop that passes through the same
        # geometric region (e.g. the origin in a figure-8).
        search_arc_limit = arc[arc_idx] + self._lhd * 3.0
        search_end = int(np.searchsorted(arc, search_arc_limit))
        search_end = min(max(search_end, arc_idx + 10), len(px))
        dists = np.hypot(px[arc_idx:search_end] - x,
                         py[arc_idx:search_end] - y)
        nearest = arc_idx + int(np.argmin(dists))
        with self._path_lock:
            self._arc_idx = nearest

        target_s = arc[nearest] + self._lhd
        cx, cy, cyaw = fx, fy, final_yaw
        at_end = True
        if target_s < arc_total:
            for i in range(nearest, len(arc)):
                if arc[i] >= target_s:
                    cx, cy, cyaw = float(px[i]), float(py[i]), float(pyaw[i])
                    at_end = False
                    break

        # Body-frame error → P control
        ex, ey = cx - x, cy - y
        ct, st = math.cos(yaw), math.sin(yaw)
        bx =  ct * ex + st * ey
        by = -st * ex + ct * ey
        raw_vx = self._kp_pos * bx
        raw_vy = self._kp_pos * by
        mag = math.hypot(raw_vx, raw_vy)
        if mag > self._v_max:
            raw_vx *= self._v_max / mag
            raw_vy *= self._v_max / mag

        ref_yaw = final_yaw if at_end else cyaw
        raw_wz = max(-self._w_max, min(self._w_max,
                     self._kp_hdg * _wrap_angle(ref_yaw - yaw)))

        cmd_vx = self._sx.step(raw_vx, self._dt)
        cmd_vy = self._sy.step(raw_vy, self._dt)
        cmd_wz = self._sr.step(raw_wz, self._dt)

        twist = Twist()
        twist.linear.x  = cmd_vx
        twist.linear.y  = cmd_vy
        twist.angular.z = cmd_wz
        self._pub_cmd.publish(twist)
        self._publish_diagnostics(
            px, py, pyaw, arc_idx,
            cx, cy, cyaw, x, y, yaw,
            raw_vx, raw_vy, cmd_vx, cmd_vy, cmd_wz)

    # ── Diagnostics ──────────────────────────────────────────────────────

    def _publish_diagnostics(
        self,
        px: np.ndarray, py: np.ndarray, pyaw: np.ndarray, arc_idx: int,
        cx: float, cy: float, cyaw: float,
        x: float, y: float, yaw: float,
        raw_vx: float, raw_vy: float,
        cmd_vx: float, cmd_vy: float, cmd_wz: float,
    ) -> None:
        def _pub(name: str, val: float) -> None:
            msg = Float64()
            msg.data = float(val)
            self._diag[name].publish(msg)

        _pub('pos_error',    math.hypot(cx - x, cy - y))
        _pub('heading_error', _wrap_angle(cyaw - yaw))

        if arc_idx < len(px):
            ph = float(pyaw[arc_idx])
            ex = x - float(px[arc_idx])
            ey = y - float(py[arc_idx])
            _pub('cross_track_error', -math.sin(ph) * ex + math.cos(ph) * ey)
            _pub('along_track_error',  math.cos(ph) * ex + math.sin(ph) * ey)
        else:
            _pub('cross_track_error', 0.0)
            _pub('along_track_error', 0.0)

        with self._pose_lock:
            ovx, ovy = self._odom_vx, self._odom_vy

        _pub('raw_vx',  raw_vx)
        _pub('raw_vy',  raw_vy)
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
            m.header.frame_id = 'odom'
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
            sm.header.frame_id = 'odom'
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
            m.header.frame_id = 'odom'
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
