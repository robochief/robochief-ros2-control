#!/usr/bin/env python3
"""Executed path for RViz: accumulate the robot's Vicon poses into nav_msgs/Path /executed_path.
Run on the PC (rviz_rc08.sh does), not on the robot. Points are added while the robot moves; after the
robot has been still for `idle_reset_s` the next movement starts a fresh trace, so a waypoint list
accumulates and separate goals minutes apart do not."""
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rclpy.node import Node


class Trace(Node):
    def __init__(self):
        super().__init__('trace_path')
        for k, v in {'pose_topic': f"/{os.environ.get('ROBOT', 'rc08')}/vicon_pose", 'out_topic': '/executed_path',
                     'min_step': 0.02, 'idle_reset_s': 15.0, 'max_points': 5000}.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value                         # noqa: E731
        self.step, self.idle, self.maxn = g('min_step'), g('idle_reset_s'), int(g('max_points'))
        self.path, self.last, self.t_move = Path(), None, 0.0
        self.pub = self.create_publisher(Path, g('out_topic'), 1)
        self.create_subscription(PoseWithCovarianceStamped, g('pose_topic'), self.cb, 10)
        self.create_timer(0.2, lambda: self.path.poses and self.pub.publish(self.path))

    def cb(self, m):
        p = m.pose.pose.position
        if self.last is not None and math.hypot(p.x - self.last[0], p.y - self.last[1]) < self.step:
            return
        now = time.monotonic()
        if self.last is not None and now - self.t_move > self.idle:
            self.path = Path()                                             # robot was parked: new trace
        self.last, self.t_move = (p.x, p.y), now
        self.path.header = m.header
        ps = PoseStamped(header=m.header, pose=m.pose.pose)
        self.path.poses.append(ps)
        del self.path.poses[:-self.maxn]


def main():
    rclpy.init()
    try:
        rclpy.spin(Trace())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
