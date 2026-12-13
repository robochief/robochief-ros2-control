#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Broadcast map -> odom so that map -> base_link equals the Vicon pose.

omni_drive_controller publishes odom -> base_link from the wheels; Vicon gives
map -> base_link. Their difference, map -> odom = vicon * inverse(wheel odom),
connects the two in the TF tree, so RViz (fixed frame map) draws the robot where
Vicon sees it, and 2D Goal Pose clicks are in Vicon coordinates.
Planar: yaw only, z = 0. Broadcast on every Vicon pose, stamped with its stamp.

    ros2 run robochief_ros2_control vicon_map_odom.py   # or bringup use_vicon:=true
"""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def map_to_odom(vicon, odom):
    """(x, y, yaw) of odom in map, given base in map (vicon) and base in odom (wheels)."""
    xv, yv, tv = vicon
    xo, yo, to = odom
    t = tv - to
    c, s = math.cos(t), math.sin(t)
    return xv - (c * xo - s * yo), yv - (s * xo + c * yo), t


class ViconMapOdom(Node):
    def __init__(self):
        super().__init__('vicon_map_odom')
        self.declare_parameter('vicon_pose_topic', '/robochief/vicon_pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        p = self.get_parameter
        self._map, self._odom_frame = p('map_frame').value, p('odom_frame').value
        self._odom = None
        self._tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, p('odom_topic').value, self._on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, p('vicon_pose_topic').value, self._on_vicon, 10)

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        self._odom = (m.pose.pose.position.x, m.pose.pose.position.y, _yaw(q))

    def _on_vicon(self, m):
        if self._odom is None:
            return
        x, y, t = map_to_odom((m.pose.pose.position.x, m.pose.pose.position.y, _yaw(m.pose.pose.orientation)),
                              self._odom)
        tf = TransformStamped()
        tf.header.stamp = m.header.stamp
        tf.header.frame_id, tf.child_frame_id = self._map, self._odom_frame
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(t / 2), math.cos(t / 2)
        self._tf.sendTransform(tf)


def main():
    rclpy.init()
    node = ViconMapOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    # Self-check: composing map->odom with odom->base must give the Vicon pose back.
    import sys
    if '--selftest' in sys.argv:
        for vic, odo in [((-5.66, -1.71, 1.2), (0.3, -0.2, 0.4)), ((2, 3, -3.0), (-1, 4, 2.9))]:
            x, y, t = map_to_odom(vic, odo)
            c, s = math.cos(t), math.sin(t)
            back = (x + c * odo[0] - s * odo[1], y + s * odo[0] + c * odo[1], t + odo[2])
            assert all(abs(a - b) < 1e-9 for a, b in zip(back[:2], vic[:2])), (back, vic)
            assert abs((back[2] - vic[2] + math.pi) % (2 * math.pi) - math.pi) < 1e-9
        print('selftest ok')
    else:
        main()
