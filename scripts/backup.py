#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Depth-aware reverse ("backup") behavior, hard-limited to 0.5 m/s.

    ros2 topic pub --once /backup/goal std_msgs/Float32 "{data: 0.8}"    # reverse 0.8 m
    ros2 topic pub --once /backup/goal std_msgs/Float32 "{data: 0.0}"    # cancel

Drives straight back along the heading it had at the start (omni: lateral drift and
yaw are corrected from /odom), slows so it can always stop `stop_gap` (0.5 m) short of whatever
the rear RealSense sees in the robot's swept corridor (depth_guard.Guard), and stops
when it reaches the distance, is blocked, loses depth/odom, or the joystick deadman
is pressed. Fail closed: no fresh depth, or a view with too few usable returns, means
it does not move. Status (JSON) on /backup/status: started | done | blocked | aborted | refused.
Also serves Nav2's `backup` action (nav2_msgs/BackUp: target.x metres, speed capped at 0.5),
so a Nav2 behavior tree's <BackUp/> node drives it; "done" succeeds, anything else aborts.

Do not run it while another node is driving the robot (both publish cmd_vel).
"""
import json
import math
import os
import time

for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')      # numpy BLAS threads would spin the N100's cores and starve the control stack

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, Joy
from std_msgs.msg import Float32, String
from builtin_interfaces.msg import Duration
from nav2_msgs.action import BackUp

from depth_guard import Guard

V_CAP = 0.5      # m/s, not a parameter


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def speed_limit(free, gap, a_brake, latency):
    """Largest v with  free >= gap + v*latency + v^2/(2*a_brake)  (0 if none)."""
    room = free - gap
    return 0.0 if room <= 0 else a_brake * (-latency + math.sqrt(latency ** 2 + 2 * room / a_brake))


class Reverse:
    """Pure control law (no ROS): call step() at the control rate, get a base-frame (vx, vy, wz) or None when finished."""

    def __init__(self, dist, pose0, max_speed=V_CAP, accel=1.0, a_brake=1.0, latency=0.25, gap=0.50,
                 kx=2.0, kyaw=2.0, blocked_s=1.0):
        self.dist, self.p0 = dist, pose0
        self.vmax = min(max_speed, V_CAP)
        self.accel, self.a_brake, self.latency, self.gap = accel, a_brake, latency, gap
        self.kx, self.kyaw, self.blocked_s = kx, kyaw, blocked_s
        self.v, self.t_blocked, self.s = 0.0, 0.0, 0.0

    def step(self, pose, free, dt):
        x0, y0, yaw0 = self.p0
        x, y, yaw = pose
        dx, dy = -math.cos(yaw0), -math.sin(yaw0)                    # reverse direction (world)
        self.s = (x - x0) * dx + (y - y0) * dy                       # progress
        e = -(x - x0) * dy + (y - y0) * dx                           # cross-track
        left = self.dist - self.s
        if left <= 0.02:
            return 'done', None
        v_go = min(self.vmax, math.sqrt(2 * self.a_brake * left))    # arrive slowly
        v_ok = speed_limit(free, self.gap, self.a_brake, self.latency)
        if v_ok < 0.03:
            self.t_blocked += dt
            self.v = 0.0
            return ('blocked' if self.t_blocked >= self.blocked_s else None), (0.0, 0.0, 0.0)
        self.t_blocked = 0.0
        self.v = min(self.v + self.accel * dt, v_go, v_ok)           # ramp up, drop at once
        wx, wy = self.v * dx - self.kx * e * (-dy), self.v * dy - self.kx * e * dx
        c, s = math.cos(yaw), math.sin(yaw)
        return None, (c * wx + s * wy, -s * wx + c * wy, -self.kyaw * _wrap(yaw - yaw0))


class BackupNode(Node):
    def __init__(self):
        super().__init__('backup')
        P = {'cmd_vel_topic': '/cmd_vel', 'odom_topic': '/odom', 'goal_topic': '/backup/goal',
             'status_topic': '/backup/status', 'joy_topic': '/joy',
             'depth_topic': '/camera/camera/depth/image_rect_raw',
             'info_topic': '/camera/camera/depth/camera_info',
             'max_speed': V_CAP, 'accel': 1.0, 'a_brake': 1.0, 'latency': 0.25, 'stop_gap': 0.50,
             'max_dist': 3.0, 'depth_stale': 0.4, 'odom_stale': 0.3, 'floor_z': -0.10,
             'robot_radius': 0.25, 'margin': 0.08, 'min_range': 0.45, 'min_valid': 0.15, 'band': [0.30, 0.80],
             'abort_buttons': [6, 7],
             'cam_xyz': [-0.15, 0.0, 0.07], 'cam_rpy': [0.0, math.pi, 0.0]}
        for k, v in P.items():
            self.declare_parameter(k, v)
        p = lambda k: self.get_parameter(k).value                      # noqa: E731
        self.p = {k: p(k) for k in P}
        self.guard = Guard(floor_z=p('floor_z'), min_range=p('min_range'), min_valid=p('min_valid'),
                           half_w=p('robot_radius') + p('margin'), rear=p('robot_radius'), band=tuple(p('band')),
                           cam_xyz=tuple(p('cam_xyz')), cam_rpy=tuple(p('cam_rpy')))
        self.K, self.pose, self.t_pose, self.run, self.t_last, self.last_event = None, None, 0.0, None, None, None
        self.pub = self.create_publisher(Twist, p('cmd_vel_topic'), 10)
        self.pub_st = self.create_publisher(String, p('status_topic'), 10)
        self.create_subscription(Float32, p('goal_topic'), self.on_goal, 1)
        self.create_subscription(Odometry, p('odom_topic'), self.on_odom, 20)
        self.create_subscription(CameraInfo, p('info_topic'), lambda m: setattr(self, 'K', np.array(m.k).reshape(3, 3)), 1)
        self.create_subscription(Image, p('depth_topic'), self.on_depth, 2)
        self.create_subscription(Joy, p('joy_topic'), self.on_joy, 10)
        self.create_timer(0.02, self.tick)
        ActionServer(self, BackUp, 'backup', self.exec_backup, callback_group=ReentrantCallbackGroup(),
                     goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.get_logger().info(f'backup ready: max {min(p("max_speed"), V_CAP)} m/s, blind zone behind the rear edge ~{self.guard.blind:.2f} m')

    # -- inputs -------------------------------------------------------------
    def now(self):
        return time.monotonic()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.t_pose = self.now()

    def on_depth(self, m):
        if self.K is None or self.pose is None or m.encoding not in ('16UC1', 'mono16'):
            return
        if not self.run and self.now() - (self.guard.t_frame or 0.0) < 0.2:
            return                      # idle: 5 Hz is enough to keep the view check fresh (depth_stale 0.4 s)
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width) * 1e-3     # D455 depth unit: mm
        self.guard.update(d, self.K, self.now(), self.pose)

    def on_joy(self, m):
        if self.run and any(b < len(m.buttons) and m.buttons[b] for b in self.p['abort_buttons']):
            self.finish('aborted', 'joystick deadman pressed')

    def on_goal(self, m):
        if m.data <= 0.0:
            if self.run:
                self.finish('aborted', 'cancelled')
        else:
            self.begin(m.data)

    def begin(self, dist, speed=0.0):
        """Start reversing `dist` m. Returns None, or the reason it refused."""
        why = ('already reversing' if self.run else
               'no fresh odom' if self.pose is None or self.now() - self.t_pose > self.p['odom_stale'] else
               self.why_blind() if not self.fresh() or not self.guard.view_ok else None)
        if why:
            self.last_event = 'refused'
            self.status('refused', reason=why)
            return why
        d = min(dist, self.p['max_dist'])
        self.run = Reverse(d, self.pose, min(speed or self.p['max_speed'], self.p['max_speed']), self.p['accel'],
                           self.p['a_brake'], self.p['latency'], self.p['stop_gap'])
        self.t_last = self.now()
        self.status('started', requested=round(d, 2), v_max=self.run.vmax, free=self.free())
        return None

    def exec_backup(self, gh):
        """Nav2 BackUp action: blocks until the reverse ends."""
        r, res, t0 = gh.request, BackUp.Result(), self.now()
        allow = r.time_allowance.sec + r.time_allowance.nanosec * 1e-9
        if self.begin(math.hypot(r.target.x, r.target.y), r.speed):
            gh.abort()
            return res
        fb = BackUp.Feedback()
        while self.run:
            if gh.is_cancel_requested:
                self.finish('aborted', 'cancelled')
                gh.canceled()
                return res
            if allow and self.now() - t0 > allow:
                self.finish('aborted', 'time allowance exceeded')
            run = self.run
            if run:
                fb.distance_traveled = float(max(run.s, 0.0))
                gh.publish_feedback(fb)
            time.sleep(0.05)
        e = self.now() - t0
        res.total_elapsed_time = Duration(sec=int(e), nanosec=int((e % 1) * 1e9))
        (gh.succeed if self.last_event == 'done' else gh.abort)()
        return res

    # -- helpers ------------------------------------------------------------
    def fresh(self):
        return self.guard.t_frame is not None and self.now() - self.guard.t_frame <= self.p['depth_stale']

    def why_blind(self):
        if not self.fresh():
            return 'no fresh depth'
        g = self.guard
        if g.near > 0.3:
            return (f'something is closer than {self.p["min_range"]} m to the camera ({100 * g.near:.0f}% of the image; '
                    'a wall right behind the robot?)')
        return (f'camera view obstructed: {100 * g.coverage:.0f}% of pixels have a usable return '
                f'({100 * g.near:.0f}% are closer than the {self.p["min_range"]} m min range)')

    def free(self):
        f = self.guard.free(self.pose)
        return None if math.isinf(f) else round(f, 2)

    def status(self, event, **kw):
        self.last_event = event
        self.pub_st.publish(String(data=json.dumps({'event': event, **kw})))
        self.get_logger().info(f'{event} {kw}')

    def finish(self, event, reason=''):
        s = round(self.run.s, 3) if self.run else None
        self.run = None
        self.pub.publish(Twist())
        self.status(event, reason=reason, traveled=s)

    # -- 50 Hz ----------------------------------------------------------------
    def tick(self):
        if not self.run:
            return
        t = self.now()
        dt, self.t_last = t - self.t_last, t
        if t - self.t_pose > self.p['odom_stale']:
            return self.finish('aborted', 'odom lost')
        if not self.fresh():
            return self.finish('aborted', 'depth lost')
        if not self.guard.view_ok:
            if self.guard.near > 0.3:          # the view filled up with something inside the min range: it is close behind us
                return self.finish('blocked', 'something inside the camera min range behind the robot')
            return self.finish('aborted', self.why_blind())
        ev, cmd = self.run.step(self.pose, self.guard.free(self.pose), dt)
        if ev:
            return self.finish(ev, 'distance reached' if ev == 'done' else f'obstacle {self.free()} m behind the rear edge')
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = cmd
        self.pub.publish(tw)


def main():
    rclpy.init()
    n = BackupNode()
    ex = MultiThreadedExecutor(num_threads=3)       # the BackUp execute callback blocks
    ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            n.pub.publish(Twist())
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
