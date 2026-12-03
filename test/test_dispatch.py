#!/usr/bin/env python3
"""End-to-end check of wp_follower's dispatch mode, no robot needed.

Runs WaypointFollowerNode in-process against an ideal robot (integrates cmd_vel,
publishes odom) and sends it MultiDOFJointTrajectory plans: every rejection
reason nacks, a valid plan is acked, starts on time and is tracked, and a plan
sent ahead for after it survives the first one finishing.

    source /opt/ros/humble/setup.bash
    ROS_DOMAIN_ID=77 python3 test/test_dispatch.py
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Transform, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import wp_follower  # noqa: E402


class IdealRobot(Node):
    """Body-frame cmd_vel -> pose, integrated at 100 Hz, published as odom."""

    def __init__(self):
        super().__init__('ideal_robot')
        self.x = self.y = self.yaw = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.t = time.monotonic()
        self.create_subscription(Twist, '/cmd_vel', self._cmd, 10)
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.create_timer(0.01, self._tick)

    def _cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)

    def _tick(self):
        # Real elapsed time, not the nominal 0.01 s: a busy executor fires late.
        now = time.monotonic()
        dt, self.t = now - self.t, now
        vx, vy, wz = self.cmd
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += dt * (c * vx - s * vy)
        self.y += dt * (s * vx + c * vy)
        self.yaw += dt * wz
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'odom'
        m.pose.pose.position.x, m.pose.pose.position.y = self.x, self.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.pub.publish(m)


def straight(x0, x1, T, t_start, frame='odom', hz=50, vel=True):
    """Min-jerk straight line x0 -> x1 along x in T s, starting at t_start (Time)."""
    msg = MultiDOFJointTrajectory()
    msg.header.stamp = t_start.to_msg()
    msg.header.frame_id = frame
    for t in np.arange(0.0, T + 1e-9, 1.0 / hz):
        s = t / T
        pt = MultiDOFJointTrajectoryPoint()
        tf = Transform()
        tf.translation.x = x0 + (x1 - x0) * (10 * s**3 - 15 * s**4 + 6 * s**5)
        tf.rotation.w = 1.0
        pt.transforms.append(tf)
        if vel:
            tw = Twist()
            tw.linear.x = (x1 - x0) * (30 * s**2 - 60 * s**3 + 30 * s**4) / T
            pt.velocities.append(tw)
        pt.time_from_start.sec, pt.time_from_start.nanosec = int(t), int(round((t % 1) * 1e9))
        msg.points.append(pt)
    return msg


def main():
    # accel_ff_tau 0: it offsets the real robot's ~0.15 s velocity lag, which the
    # ideal robot does not have (with it on, the robot runs tau*v ahead).
    rclpy.init(args=['--ros-args', '-p', 'headless:=true', '-p', 'goal_tolerance_pos:=0.03',
                     '-p', 'accel_ff_tau:=0.0'])
    robot = IdealRobot()
    fol = wp_follower.WaypointFollowerNode(lambda *a: None, lambda *a: None)
    probe = Node('probe')
    events = []
    probe.create_subscription(String, '/wp_follower/status', lambda m: events.append(json.loads(m.data)), 50)
    pub = probe.create_publisher(MultiDOFJointTrajectory, '/wp_follower/trajectory', 10)
    ex = SingleThreadedExecutor()
    for n in (robot, fol, probe):
        ex.add_node(n)

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.005)

    def now(dt=0.0):
        return Time(nanoseconds=probe.get_clock().now().nanoseconds + int(dt * 1e9))

    def send(msg):
        events.clear()
        pub.publish(msg)
        spin(0.2)
        return events[0] if events else None

    spin(0.5)   # discovery + first odom
    rejects = {   # built at send time, so their start times are fresh
        'start already passed': lambda: straight(0, 2, 3, now(-0.5)),
        'clocks out of sync': lambda: straight(0, 2, 3, now(10.0)),
        'frame "map"': lambda: straight(0, 2, 3, now(0.5), frame='map'),
        'peak v': lambda: straight(0, 30, 3, now(0.5)),
        'from where the robot will be': lambda: straight(1, 3, 3, now(0.5)),
    }
    for why, make in rejects.items():
        ev = send(make())
        assert ev and ev['event'] == 'traj_nack' and why in ev['reason'], (why, ev)
        print(f'nack ok: {ev["reason"]}')

    # Valid plan, then a second one sent during the first for after it ends.
    t1 = now(0.4)
    ev = send(straight(0, 2, 3, t1))
    assert ev and ev['event'] == 'traj_ack' and ev['t_start_ns'] == t1.nanoseconds, ev
    errs = []
    probe.create_subscription(type(wp_follower.Vector3Stamped()), '/wp_follower/tracking_error',
                              lambda m: errs.append(math.hypot(m.vector.x, m.vector.y)), 100)
    events.clear()
    spin(1.5)
    t2 = Time(nanoseconds=t1.nanoseconds + int(4.0 * 1e9))
    pub.publish(straight(2, 0, 2.5, t2, vel=False))   # velocities from finite differences
    spin(7.5)   # plan 2 ends at t1 + 6.5 s, plus settling
    log = [(e['event'], e['t_start_ns']) for e in events]
    expect = [('exec_begin', t1.nanoseconds), ('traj_ack', t2.nanoseconds), ('done', t1.nanoseconds),
              ('exec_begin', t2.nanoseconds), ('done', t2.nanoseconds)]
    assert log == expect, log
    late = [e['late_ms'] for e in events if e['event'] == 'exec_begin']
    assert max(late) < 25.0, late          # within ~one 50 Hz tick of t_start
    assert max(errs) < 0.05, max(errs)    # ideal robot: feedforward + P tracks to cm
    assert abs(robot.x) < 0.03 and abs(robot.y) < 0.03, (robot.x, robot.y)
    print(f'ack -> exec_begin (late {late} ms) -> done, chained plan kept; '
          f'max tracking error {max(errs) * 100:.1f} cm, final x {robot.x * 100:.1f} cm')
    # A plan that ends while still braking (last sample a = -1 m/s^2, as dispatched
    # catmull_rom plans do) must still settle on its goal: past the end the
    # follower drops the feedforward. With it kept, accel_ff_tau 0.25 against
    # kp 1.5 parked the robot 0.25 * 1 / 1.5 = 17 cm short (rc00/rc08, 2026-12-03).
    fol._ff_tau = 0.25
    x0 = robot.x
    msg = straight(x0, x0, 1.0, now(0.4))
    for k, pt in enumerate(msg.points):
        s_ = min(k * 0.02, 1.0)
        pt.transforms[0].translation.x = x0 + s_ - 0.5 * s_ * s_         # v = 1 - t, a = -1 to the end
        pt.velocities[0].linear.x = 1.0 - s_
    events.clear()
    pub.publish(msg)
    spin(4.5)
    ev = [e['event'] for e in events]
    assert ev == ['traj_ack', 'exec_begin', 'done'], ev
    assert abs(robot.x - (x0 + 0.5)) < 0.03, robot.x - (x0 + 0.5)
    print(f'plan ending mid-brake: settled {(robot.x - x0 - 0.5) * 100:+.1f} cm from its goal')
    # Pose jump guard: the robot's pose source reports it 1 m off (a mis-fit
    # Vicon object). One bad sample is ignored; a persistent one stops the plan.
    fol._ff_tau = 0.0
    real_publish, bad = robot.pub.publish, {'n': 0, 'stuck': False}

    def corrupted(m):
        if bad['stuck'] or bad['n'] > 0:
            m.pose.pose.position.y += 1.0
            bad['n'] -= 1
        real_publish(m)
    robot.pub.publish = corrupted
    for case in ('one bad sample', 'stuck 1 m off'):
        x0 = robot.x
        events.clear()
        pub.publish(straight(x0, x0 + 1.5, 3.0, now(0.4)))
        spin(1.4)                                          # mid-plan
        t_bad = time.monotonic()
        if case == 'one bad sample':
            bad['n'] = 1
        else:
            bad['stuck'] = True
        spin(3.5)
        ev = [(e['event'], e.get('reason', '')) for e in events]
        if case == 'one bad sample':
            assert [e for e, _ in ev] == ['traj_ack', 'exec_begin', 'done'], ev
            print(f'pose jump guard, {case}: ignored, plan done ({robot.x - x0:.2f} m driven)')
        else:
            assert ev[-1][0] == 'aborted' and 'jumping' in ev[-1][1], ev
            assert robot.cmd == (0.0, 0.0, 0.0), robot.cmd
            print(f'pose jump guard, {case}: {ev[-1][1]}; robot commanded to stop')
            bad['stuck'] = False
    robot.pub.publish = real_publish
    print('dispatch selftest ok')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
