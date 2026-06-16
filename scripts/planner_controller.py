#!/usr/bin/env python3
"""Kiwi-drive spline path planner and controller node."""

import math

import numpy as np
from scipy.interpolate import CubicSpline

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import (
    SetParametersResult, ParameterDescriptor, FloatingPointRange, IntegerRange)
from geometry_msgs.msg import Point, Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker, MarkerArray
import tf_transformations


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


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
    """
    Jerk-limited velocity smoother that produces C2-continuous output.

    Maintains velocity (v) and acceleration (a) state.  Each call to step()
    drives v toward target_v while respecting a_max and j_max, so the output
    velocity, its first derivative (acceleration), and its second derivative
    (jerk) are all continuous.
    """

    _ACCEL_HORIZON = 0.3  # seconds — planning window for desired acceleration

    def __init__(self, v_max: float, a_max: float, j_max: float) -> None:
        self._v_max = v_max
        self._a_max = a_max
        self._j_max = j_max
        self._v = 0.0
        self._a = 0.0

    def reset(self, v: float = 0.0, a: float = 0.0) -> None:
        self._v = v
        self._a = a

    def update_limits(self, v_max: float = None, a_max: float = None,
                      j_max: float = None) -> None:
        if v_max is not None: self._v_max = v_max
        if a_max is not None: self._a_max = a_max
        if j_max is not None: self._j_max = j_max

    def step(self, target_v: float, dt: float) -> float:
        target_v = max(-self._v_max, min(self._v_max, target_v))

        desired_a = (target_v - self._v) / self._ACCEL_HORIZON
        desired_a = max(-self._a_max, min(self._a_max, desired_a))

        j = (desired_a - self._a) / dt
        j = max(-self._j_max, min(self._j_max, j))

        a_new = max(-self._a_max, min(self._a_max, self._a + j * dt))
        v_new = max(-self._v_max, min(self._v_max, self._v + a_new * dt))

        self._v = v_new
        self._a = a_new
        return v_new

    @property
    def velocity(self) -> float:
        return self._v


class PlannerController(Node):
    """
    Subscribes to /goal_pose, plans a cubic Hermite spline from the current
    odometry pose, and drives the robot to the goal via /cmd_vel at a fixed
    rate.  Velocity commands pass through per-channel jerk-limited smoothers
    so the output is C2 continuous.

    Publishes /plan (MarkerArray) with a LINE_STRIP of the planned path.
    The marker is deleted when the goal is reached.
    """

    _MARKER_PATH = 0

    def __init__(self) -> None:
        super().__init__('planner_controller')

        # --- Parameters ---
        self.declare_parameter('control_rate', 50.0, _frange(10.0, 200.0))
        self.declare_parameter('lookahead_dist', 0.4, _frange(0.1, 3.0))    # virtual-target lead
        self.declare_parameter('kp_pos', 3.5, _frange(0.0, 10.0))           # position-feedback gain
        self.declare_parameter('kd_pos', 1.0, _frange(0.0, 5.0))            # velocity-error damping
        self.declare_parameter('kp_heading', 2.0, _frange(0.0, 10.0))
        self.declare_parameter('kd_heading', 0.0, _frange(0.0, 5.0))        # yaw-rate damping
        self.declare_parameter('max_linear_vel', 0.4, _frange(0.0, 12.0))
        self.declare_parameter('max_angular_vel', 1.5, _frange(0.0, 10.0))
        self.declare_parameter('max_lat_acc', 3.0, _frange(0.5, 15.0))      # cornering -> curve speed
        self.declare_parameter('max_linear_acc', 1.0, _frange(0.5, 15.0))   # longitudinal speed ramp
        self.declare_parameter('max_accel', 3.0, _frange(0.5, 20.0))        # traction envelope (smoother)
        self.declare_parameter('max_angular_acc', 3.0, _frange(0.5, 20.0))
        self.declare_parameter('max_linear_jerk', 3.0, _frange(1.0, 50.0))
        self.declare_parameter('max_angular_jerk', 5.0, _frange(1.0, 50.0))
        self.declare_parameter('goal_tolerance_pos', 0.03, _frange(0.01, 1.0))
        self.declare_parameter('goal_tolerance_heading', 0.05, _frange(0.01, 1.0))
        self.declare_parameter('spline_tension', 0.5, _frange(0.1, 1.0))
        self.declare_parameter('num_path_points', 300, _irange(50, 1000))
        self.declare_parameter('use_vicon', False)
        self.declare_parameter('plan_frame', 'odom')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('vicon_topic', '/odom_vicon')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('goal_pose_topic', '/goal_pose')
        self.declare_parameter('arena_x_min', -10.0)
        self.declare_parameter('arena_x_max',  10.0)
        self.declare_parameter('arena_y_min',  -5.0)
        self.declare_parameter('arena_y_max',   5.0)

        p = self.get_parameter
        self._rate = p('control_rate').value
        self._lookahead = p('lookahead_dist').value
        self._kp_pos = p('kp_pos').value
        self._kd_pos = p('kd_pos').value
        self._kp_heading = p('kp_heading').value
        self._kd_heading = p('kd_heading').value
        self._max_lin_vel = p('max_linear_vel').value
        self._max_ang_vel = p('max_angular_vel').value
        self._a_lat = p('max_lat_acc').value
        self._a_lon = p('max_linear_acc').value
        self._a_env = p('max_accel').value
        self._tol_pos = p('goal_tolerance_pos').value
        self._tol_hdg = p('goal_tolerance_heading').value
        self._tension = p('spline_tension').value
        self._n_pts = p('num_path_points').value
        self._arena = (
            p('arena_x_min').value, p('arena_x_max').value,
            p('arena_y_min').value, p('arena_y_max').value,
        )

        # --- Odometry state ---
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._odom_vx = 0.0
        self._odom_vy = 0.0
        self._odom_wz = 0.0
        self._odom_ready = False

        # --- Path state ---
        self._path_x: np.ndarray | None = None
        self._path_y: np.ndarray | None = None
        self._path_yaw: np.ndarray | None = None
        self._arc: np.ndarray | None = None   # cumulative arc-length at each sample
        self._vprof: np.ndarray | None = None  # traction-aware speed profile
        self._arc_total = 0.0
        self._arc_idx = 0                      # robot projection (monotone)
        self._s_ref = 0.0                      # virtual-target arc position (monotone)
        self._goal_x = 0.0
        self._goal_y = 0.0
        self._goal_yaw = 0.0
        self._goal_active = False

        # --- Velocity smoothers ---
        # The linear smoothers shape the WORLD-frame velocity vector; their
        # accel cap is the traction envelope (max_accel), NOT the longitudinal
        # ramp, so the vector is free to rotate at v²/R around curves (which the
        # speed profile already keeps within budget).
        self._smoother_vx = VelocitySmoother(
            p('max_linear_vel').value,
            p('max_accel').value,
            p('max_linear_jerk').value,
        )
        self._smoother_vy = VelocitySmoother(
            p('max_linear_vel').value,
            p('max_accel').value,
            p('max_linear_jerk').value,
        )
        self._smoother_wz = VelocitySmoother(
            p('max_angular_vel').value,
            p('max_angular_acc').value,
            p('max_angular_jerk').value,
        )

        self._plan_frame = p('plan_frame').value

        # --- ROS interfaces ---
        if p('use_vicon').value:
            pose_topic = p('vicon_topic').value
            self.get_logger().info(f'Pose source: Vicon ({pose_topic})')
        else:
            pose_topic = p('odom_topic').value
            self.get_logger().info(f'Pose source: wheel odometry ({pose_topic})')
        self._sub_pose = self.create_subscription(
            Odometry, pose_topic, self._odom_cb, 10)
        self._sub_goal = self.create_subscription(
            PoseStamped, p('goal_pose_topic').value, self._goal_cb, 10)
        self._pub_cmd = self.create_publisher(Twist, p('cmd_vel_topic').value, 10)
        self._pub_viz = self.create_publisher(MarkerArray, '/plan', 10)

        self._dt = 1.0 / self._rate
        self._timer = self.create_timer(self._dt, self._control_loop)
        self._log_tick = 0

        # Diagnostics — one Float64 topic per signal, relative so they
        # respect the node namespace. Subscribe in PlotJuggler for PID analysis.
        _diag_signals = [
            'pos_error',        # distance robot → carrot
            'heading_error',    # yaw error (rad)
            'cross_track_error',# lateral deviation from path (m)
            'along_track_error',# longitudinal deviation from path (m)
            'v_target',         # feedforward target speed from the profile
            'cmd_vx',           # smoother output (sent to /cmd_vel)
            'cmd_vy',
            'cmd_wz',
            'odom_vx',          # actual body-frame velocity from odometry
            'odom_vy',
        ]
        self._diag = {
            s: self.create_publisher(Float64, f'control_diagnostics/{s}', 10)
            for s in _diag_signals
        }

        self.add_on_set_parameters_callback(self._on_params_changed)
        self.get_logger().info('PlannerController started.')

    # ------------------------------------------------------------------
    # Parameter callback
    # ------------------------------------------------------------------

    def _on_params_changed(self, params) -> SetParametersResult:
        for p in params:
            n, v = p.name, p.value
            if   n == 'lookahead_dist':        self._lookahead   = v
            elif n == 'kp_pos':                self._kp_pos      = v
            elif n == 'kd_pos':                self._kd_pos      = v
            elif n == 'kp_heading':            self._kp_heading  = v
            elif n == 'kd_heading':            self._kd_heading  = v
            elif n == 'max_lat_acc':           self._a_lat       = v
            elif n == 'goal_tolerance_pos':    self._tol_pos     = v
            elif n == 'goal_tolerance_heading':self._tol_hdg     = v
            elif n == 'spline_tension':        self._tension     = v
            elif n == 'num_path_points':       self._n_pts       = int(v)
            elif n == 'max_linear_vel':
                self._max_lin_vel = v
                self._smoother_vx.update_limits(v_max=v)
                self._smoother_vy.update_limits(v_max=v)
            elif n == 'max_angular_vel':
                self._max_ang_vel = v
                self._smoother_wz.update_limits(v_max=v)
            elif n == 'max_linear_acc':        self._a_lon = v
            elif n == 'max_accel':
                self._a_env = v
                self._smoother_vx.update_limits(a_max=v)
                self._smoother_vy.update_limits(a_max=v)
            elif n == 'max_angular_acc':
                self._smoother_wz.update_limits(a_max=v)
            elif n == 'max_linear_jerk':
                self._smoother_vx.update_limits(j_max=v)
                self._smoother_vy.update_limits(j_max=v)
            elif n == 'max_angular_jerk':
                self._smoother_wz.update_limits(j_max=v)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _odom_cb(self, msg: Odometry) -> None:
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, yaw = tf_transformations.euler_from_quaternion(
            [q.x, q.y, q.z, q.w])
        self._yaw = yaw
        self._odom_vx = msg.twist.twist.linear.x
        self._odom_vy = msg.twist.twist.linear.y
        self._odom_wz = msg.twist.twist.angular.z
        self._odom_ready = True

    def _goal_cb(self, msg: PoseStamped) -> None:
        if not self._odom_ready:
            self.get_logger().warn('Goal received but no odometry yet — ignoring.')
            return

        q = msg.pose.orientation
        _, _, goal_yaw = tf_transformations.euler_from_quaternion(
            [q.x, q.y, q.z, q.w])
        gx = msg.pose.position.x
        gy = msg.pose.position.y

        x_min, x_max, y_min, y_max = self._arena
        if not (x_min <= gx <= x_max and y_min <= gy <= y_max):
            self.get_logger().warn(
                f'Goal ({gx:.2f}, {gy:.2f}) is outside arena bounds '
                f'x=[{x_min}, {x_max}] y=[{y_min}, {y_max}] — rejected.')
            return

        self.get_logger().info(
            f'New goal: ({gx:.2f}, {gy:.2f}, '
            f'yaw={math.degrees(goal_yaw):.1f}°)')

        self._plan_path(self._x, self._y, self._yaw, gx, gy, goal_yaw)
        self._smoother_vx.reset()
        self._smoother_vy.reset()
        self._smoother_wz.reset()
        self._arc_idx = 0
        self._goal_active = True

    # ------------------------------------------------------------------
    # Path planning
    # ------------------------------------------------------------------

    def _plan_path(
        self,
        sx: float, sy: float, syaw: float,
        gx: float, gy: float, gyaw: float,
    ) -> None:
        dist = math.hypot(gx - sx, gy - sy)
        if dist < self._tol_pos:
            self.get_logger().info('Goal is within tolerance — no path needed.')
            self._goal_active = False
            return

        self._goal_x = gx
        self._goal_y = gy
        self._goal_yaw = gyaw

        # Cubic Hermite spline: tangent magnitude = tension * chord length
        scale = self._tension * dist
        t_pts = np.array([0.0, 1.0])
        x_pts = np.array([sx, gx])
        y_pts = np.array([sy, gy])

        cs_x = CubicSpline(
            t_pts, x_pts,
            bc_type=((1, scale * math.cos(syaw)),
                     (1, scale * math.cos(gyaw))))
        cs_y = CubicSpline(
            t_pts, y_pts,
            bc_type=((1, scale * math.sin(syaw)),
                     (1, scale * math.sin(gyaw))))

        t_fine = np.linspace(0.0, 1.0, self._n_pts)
        px = cs_x(t_fine)
        py = cs_y(t_fine)

        # Arc-length parameterisation
        arc = np.zeros(self._n_pts)
        arc[1:] = np.cumsum(np.hypot(np.diff(px), np.diff(py)))
        self._arc_total = float(arc[-1])

        # Path headings from spline tangent
        dx_dt = cs_x(t_fine, 1)
        dy_dt = cs_y(t_fine, 1)
        path_yaw = np.arctan2(dy_dt, dx_dt)
        # Clamp any near-zero tangent at the endpoints to the requested heading
        path_yaw[0] = syaw
        path_yaw[-1] = gyaw

        self._path_x = px
        self._path_y = py
        self._path_yaw = path_yaw
        self._arc = arc
        self._vprof = self._speed_profile(path_yaw, arc, v_start=self._speed())
        self._s_ref = 0.0

        self.get_logger().info(
            f'Path planned: length={self._arc_total:.2f} m, '
            f'({sx:.2f},{sy:.2f}) → ({gx:.2f},{gy:.2f})')

        self._publish_path_marker()

    def _speed(self) -> float:
        """Current body-frame speed magnitude from odometry."""
        return math.hypot(self._odom_vx, self._odom_vy)

    def _speed_profile(
        self, path_yaw: np.ndarray, arc: np.ndarray, v_start: float = 0.0,
    ) -> np.ndarray:
        """Traction-aware speed profile along the path.

        1. Curvature limit:  v <= sqrt(max_lat_acc / |kappa|)  (centripetal cap)
        2. Forward pass:     longitudinal accel from the current speed.
        3. Backward pass:    longitudinal decel, ending at v=0 at the goal.

        Curvature is the turning rate dψ/ds (smooth for a single cubic),
        lightly smoothed to reject numerical noise.
        """
        n = len(arc)
        kappa = np.gradient(np.unwrap(path_yaw), arc)
        ds_med = max(float(np.median(np.diff(arc))), 1e-6)
        win = max(3, int(round(0.20 / ds_med)) | 1)
        kappa = np.convolve(kappa, np.ones(win) / win, mode='same')

        v = np.minimum(self._max_lin_vel,
                       np.sqrt(self._a_lat / np.maximum(np.abs(kappa), 1e-4)))
        v[0] = min(v[0], v_start) if v_start > 1e-3 else v[0]
        for i in range(1, n):
            v[i] = min(v[i], math.sqrt(v[i - 1] ** 2
                                       + 2.0 * self._a_lon * (arc[i] - arc[i - 1])))
        v[-1] = 0.0
        for i in range(n - 2, -1, -1):
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2
                                       + 2.0 * self._a_lon * (arc[i + 1] - arc[i])))
        return v

    @staticmethod
    def _interp(s: float, arc: np.ndarray, values: np.ndarray) -> float:
        """Linear-interpolate `values` at arc-length `s`."""
        i = int(np.searchsorted(arc, s))
        i = min(max(i, 1), len(arc) - 1)
        ds = arc[i] - arc[i - 1]
        f = 0.0 if ds < 1e-9 else (s - arc[i - 1]) / ds
        return float(values[i - 1] + f * (values[i] - values[i - 1]))

    # ------------------------------------------------------------------
    # Carrot / lookahead
    # ------------------------------------------------------------------

    def _project(self) -> int:
        """Robot projection onto the path — monotone, windowed ahead so it
        cannot jump to a later part of an S-shaped path."""
        ai = self._arc_idx
        limit = self._arc[ai] + self._lookahead * 3.0 + 1.0
        end = int(np.searchsorted(self._arc, limit))
        end = min(max(end, ai + 10), len(self._path_x))
        dists = np.hypot(self._path_x[ai:end] - self._x,
                         self._path_y[ai:end] - self._y)
        nearest = ai + int(np.argmin(dists))
        self._arc_idx = nearest
        return nearest

    # ------------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------------

    def _control_loop(self) -> None:
        self._log_tick += 1

        if not self._goal_active or not self._odom_ready or self._vprof is None:
            return

        dist_to_goal = math.hypot(self._goal_x - self._x,
                                   self._goal_y - self._y)
        yaw_err = _wrap_angle(self._goal_yaw - self._yaw)

        if dist_to_goal < self._tol_pos and abs(yaw_err) < self._tol_hdg:
            self.get_logger().info(
                f'Goal reached! dist={dist_to_goal:.3f} m, '
                f'yaw_err={math.degrees(yaw_err):.1f}°')
            self._goal_active = False
            self._publish_zero()
            self._clear_path_marker()
            return

        nearest = self._project()
        s_proj = float(self._arc[nearest])

        # Advance the virtual target at the profile speed, governed so it never
        # runs more than `lookahead_dist` ahead of the robot's own projection —
        # that bound keeps the position error (and command) bounded.
        v_at_ref = self._interp(self._s_ref, self._arc, self._vprof)
        s_ref = min(self._s_ref + v_at_ref * self._dt, s_proj + self._lookahead)
        self._s_ref = min(max(s_ref, s_proj), self._arc_total)

        rx = self._interp(self._s_ref, self._arc, self._path_x)
        ry = self._interp(self._s_ref, self._arc, self._path_y)
        ref_tan = math.atan2(
            self._interp(self._s_ref, self._arc, np.sin(self._path_yaw)),
            self._interp(self._s_ref, self._arc, np.cos(self._path_yaw)))
        v_ref = self._interp(self._s_ref, self._arc, self._vprof)
        at_end = (self._arc_total - s_proj) < self._lookahead

        # Feedforward + position feedback (+ velocity damping), world frame.
        # The D term damps velocity ERROR: ~0 while cruising (so peak speed is
        # untouched), pure braking at the goal where the feedforward decays to
        # zero — which removes end-of-path overshoot/ringing. Odom twist is
        # body-frame, so rotate the measured velocity into the world frame.
        cos_t, sin_t = math.cos(self._yaw), math.sin(self._yaw)
        vmx = cos_t * self._odom_vx - sin_t * self._odom_vy
        vmy = sin_t * self._odom_vx + cos_t * self._odom_vy
        ffx = v_ref * math.cos(ref_tan)
        ffy = v_ref * math.sin(ref_tan)
        ex, ey = rx - self._x, ry - self._y
        vwx = ffx + self._kp_pos * ex + self._kd_pos * (ffx - vmx)
        vwy = ffy + self._kp_pos * ey + self._kd_pos * (ffy - vmy)
        mag = math.hypot(vwx, vwy)
        if mag > self._max_lin_vel:
            vwx *= self._max_lin_vel / mag
            vwy *= self._max_lin_vel / mag

        # Jerk-limit the world vector (free to rotate around curves up to the
        # traction envelope), then rotate into the body frame for cmd_vel.
        vwx = self._smoother_vx.step(vwx, self._dt)
        vwy = self._smoother_vy.step(vwy, self._dt)
        cmd_vx =  cos_t * vwx + sin_t * vwy
        cmd_vy = -sin_t * vwx + cos_t * vwy

        target_yaw = self._goal_yaw if at_end else ref_tan
        raw_wz = self._kp_heading * _wrap_angle(target_yaw - self._yaw) \
            - self._kd_heading * self._odom_wz
        raw_wz = max(-self._max_ang_vel, min(self._max_ang_vel, raw_wz))
        cmd_wz = self._smoother_wz.step(raw_wz, self._dt)

        twist = Twist()
        twist.linear.x = cmd_vx
        twist.linear.y = cmd_vy
        twist.angular.z = cmd_wz
        self._pub_cmd.publish(twist)
        self._publish_diagnostics(rx, ry, ref_tan, nearest, v_ref,
                                  cmd_vx, cmd_vy, cmd_wz)

        if self._log_tick % int(self._rate) == 0:
            self.get_logger().info(
                f'dist={dist_to_goal:.2f} m  v_ref={v_ref:.2f}  '
                f'vx={cmd_vx:.2f}  vy={cmd_vy:.2f}  wz={cmd_wz:.2f}')

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _publish_diagnostics(
        self,
        cx: float, cy: float, cyaw: float, nearest: int,
        v_target: float,
        cmd_vx: float, cmd_vy: float, cmd_wz: float,
    ) -> None:
        def _pub(name: str, val: float) -> None:
            msg = Float64()
            msg.data = float(val)
            self._diag[name].publish(msg)

        _pub('pos_error',  math.hypot(cx - self._x, cy - self._y))
        _pub('heading_error', _wrap_angle(cyaw - self._yaw))

        # Cross-track and along-track errors at nearest path point.
        if self._path_x is not None and nearest < len(self._path_x):
            nx = float(self._path_x[nearest])
            ny = float(self._path_y[nearest])
            ph = float(self._path_yaw[nearest])
            ex = self._x - nx
            ey = self._y - ny
            _pub('cross_track_error', -math.sin(ph) * ex + math.cos(ph) * ey)
            _pub('along_track_error',  math.cos(ph) * ex + math.sin(ph) * ey)
        else:
            _pub('cross_track_error', 0.0)
            _pub('along_track_error', 0.0)

        _pub('v_target', v_target)
        _pub('cmd_vx',  cmd_vx)
        _pub('cmd_vy',  cmd_vy)
        _pub('cmd_wz',  cmd_wz)
        _pub('odom_vx', self._odom_vx)
        _pub('odom_vy', self._odom_vy)

    def _publish_zero(self) -> None:
        self._smoother_vx.reset()
        self._smoother_vy.reset()
        self._smoother_wz.reset()
        self._pub_cmd.publish(Twist())

    # ------------------------------------------------------------------
    # Visualisation
    # ------------------------------------------------------------------

    def _publish_path_marker(self) -> None:
        if self._path_x is None:
            return

        marker = Marker()
        marker.header.frame_id = self._plan_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'planner'
        marker.id = self._MARKER_PATH
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.01   # line width
        marker.color.r = 0.2
        marker.color.g = 1.0
        marker.color.b = 0.3
        marker.color.a = 0.8

        for px, py in zip(self._path_x, self._path_y):
            pt = Point()
            pt.x = float(px)
            pt.y = float(py)
            pt.z = 0.01
            marker.points.append(pt)

        ma = MarkerArray()
        ma.markers.append(marker)
        self._pub_viz.publish(ma)

    def _clear_path_marker(self) -> None:
        marker = Marker()
        marker.header.frame_id = self._plan_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'planner'
        marker.id = self._MARKER_PATH
        marker.action = Marker.DELETE

        ma = MarkerArray()
        ma.markers.append(marker)
        self._pub_viz.publish(ma)


def main() -> None:
    rclpy.init()
    node = PlannerController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
