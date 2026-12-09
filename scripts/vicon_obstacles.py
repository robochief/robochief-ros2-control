#!/usr/bin/env python3
"""Vicon objects -> obstacle outline points for wp_follower's VFH avoidance.

Every `/<name>/vicon_pose` (vicon_subscriber with subscribe_all: true and
mqtt_topic "Object/+/Position") is an obstacle, except this robot ($ROBOT) and
config `exclude`. Its shape is the polygon from config/obstacles.yaml, in the
object's own frame (Vicon origin = polygon origin), or a 1 m square if it has
none. The outlines are sampled every `step` m and published as one PointCloud2
(frame = map, x/y/z float32; z = 0 outline, z = 1 interior fill for the planner,
which must not route into an obstacle's middle) at `rate` Hz -- also while empty, so the follower
can tell "no obstacles" from "node dead".

    ros2 run robochief_ros2_control vicon_obstacles.py
    python3 vicon_obstacles.py --demo
"""
import fnmatch
import math
import os
import sys

import numpy as np

SQUARE = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]]   # default: 1 m side


def outline(poly, pose, step=0.05):
    """Points every <= step m along the closed polygon `poly` (object frame),
    placed at pose = (x, y, yaw) in the world frame. -> (N, 2)."""
    a = np.asarray(poly, float)
    b = np.roll(a, -1, axis=0)
    pts = []
    for p, q in zip(a, b):
        n = max(int(math.ceil(math.hypot(*(q - p)) / step)), 1)
        pts.append(p + (q - p) * (np.arange(n) / n)[:, None])
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.concatenate(pts) @ np.array([[c, s], [-s, c]]) + (x, y)


def fill(poly, pose, step=0.2):
    """Points inside the polygon on a `step` grid, placed at pose. -> (N, 2).
    Even-odd ray casting, so concave polygons work."""
    a = np.asarray(poly, float)
    b = np.roll(a, -1, axis=0)
    g = np.mgrid[a[:, 0].min():a[:, 0].max() + 1e-9:step, a[:, 1].min():a[:, 1].max() + 1e-9:step]
    p = g.reshape(2, -1).T
    inside = np.zeros(len(p), bool)
    for (x0, y0), (x1, y1) in zip(a, b):
        cross = (y0 > p[:, 1]) != (y1 > p[:, 1])
        with np.errstate(divide='ignore', invalid='ignore'):
            xi = x0 + (p[:, 1] - y0) * (x1 - x0) / (y1 - y0)
        inside ^= cross & (p[:, 0] < xi)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return p[inside] @ np.array([[c, s], [-s, c]]) + (x, y)


def _demo():
    f = fill(SQUARE, (0.0, 0.0, 0.0), 0.2)
    assert len(f) > 10 and np.abs(f).max() <= 0.5 and any(np.hypot(*q) < 0.15 for q in f), 'square fill'
    L = [[0, 0], [2, 0], [2, 1], [1, 1], [1, 2], [0, 2]]          # concave L: the notch stays empty
    assert not any(q[0] > 1.1 and q[1] > 1.1 for q in fill(L, (0.0, 0.0, 0.0), 0.1)), 'concave fill'

    o = outline(SQUARE, (2.0, 1.0, 0.0), 0.05)
    assert len(o) == 80 and abs(o[:, 0].min() - 1.5) < 1e-9 and abs(o[:, 1].max() - 1.5) < 1e-9
    r = outline(SQUARE, (0.0, 0.0, math.pi / 4), 0.05)          # rotated 45 deg: corner on +x
    assert abs(r[:, 0].max() - math.sqrt(0.5)) < 0.01
    t = outline([[0, 0], [2, 0], [0, 1]], (1.0, 1.0, math.pi / 2), 0.1)   # triangle, turned 90 deg
    assert abs(t[:, 0].min() - 0.0) < 1e-9 and abs(t[:, 1].max() - 3.0) < 1e-9
    print('ok')


def main():
    import yaml
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header

    class ViconObstacles(Node):
        def __init__(self):
            super().__init__('vicon_obstacles')
            self.declare_parameter('robot_name', os.environ.get('ROBOT', ''))
            self.declare_parameter('config', '')
            self.declare_parameter('out_topic', '/vicon_obstacles')
            self.declare_parameter('frame', 'map')
            self.declare_parameter('rate', 50.0)
            g = self.get_parameter
            self.own = g('robot_name').value
            cfg = g('config').value or self._default_config()
            with open(cfg) as f:
                c = yaml.safe_load(f) or {}
            self.step = float(c.get('step', 0.05))
            self.stale = float(c.get('stale_s', 5.0))       # no pose for this long -> dropped
            self.exclude = set(c.get('exclude') or []) | {self.own}
            self.polys = {k: v for k, v in (c.get('objects') or {}).items()}
            self.last = {}      # name -> (x, y, yaw, receive time s)
            self.subs = {}
            self.frame = g('frame').value
            self.pub = self.create_publisher(PointCloud2, g('out_topic').value, 1)
            self.create_timer(1.0, self.discover)
            self.create_timer(1.0 / g('rate').value, self.publish)
            self.get_logger().info(f'obstacles from /<name>/vicon_pose; own "{self.own}" and '
                                   f'{sorted(self.exclude - {self.own})} excluded; config {cfg}')

        @staticmethod
        def _default_config():
            try:
                from ament_index_python.packages import get_package_share_directory
                return os.path.join(get_package_share_directory('robochief_ros2_control'),
                                    'config', 'obstacles.yaml')
            except Exception:
                return os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    '..', 'config', 'obstacles.yaml')

        def poly_for(self, name):
            """Exact name first, then the first fnmatch pattern ("rc*"), else the 1 m square."""
            if name in self.polys:
                return self.polys[name]
            return next((p for k, p in self.polys.items() if fnmatch.fnmatchcase(name, k)), SQUARE)

        def discover(self):
            for topic, types in self.get_topic_names_and_types():
                if (not topic.endswith('/vicon_pose') or topic.count('/') != 2
                        or 'geometry_msgs/msg/PoseWithCovarianceStamped' not in types):
                    continue
                name = topic.split('/')[1]
                if name in self.exclude or name in self.subs:
                    continue
                self.subs[name] = self.create_subscription(
                    PoseWithCovarianceStamped, topic, lambda m, n=name: self.on_pose(n, m), 10)
                self.get_logger().info(
                    f'obstacle {name}: {"polygon" if self.poly_for(name) is not SQUARE else "1 m square"}')

        def on_pose(self, name, msg):
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            p = msg.pose.pose.position
            self.last[name] = (p.x, p.y, yaw, self.get_clock().now().nanoseconds * 1e-9)

        def publish(self):
            now = self.get_clock().now()
            t = now.nanoseconds * 1e-9
            pts, fills = [], []
            for name, (x, y, yaw, t_rx) in list(self.last.items()):
                if t - t_rx > self.stale:
                    del self.last[name]
                    self.get_logger().warn(f'{name}: no Vicon pose for {self.stale} s, dropped')
                    continue
                poly = self.poly_for(name)
                pts.append(outline(poly, (x, y, yaw), self.step))
                fills.append(fill(poly, (x, y, yaw)))
            xy = np.concatenate(pts) if pts else np.zeros((0, 2))
            fl = np.concatenate(fills) if fills else np.zeros((0, 2))
            xyz = np.vstack([np.column_stack([xy, np.zeros(len(xy))]),
                             np.column_stack([fl, np.ones(len(fl))])]).astype(np.float32)
            self.pub.publish(point_cloud2.create_cloud_xyz32(
                Header(stamp=now.to_msg(), frame_id=self.frame), xyz))

    rclpy.init()
    try:
        rclpy.spin(ViconObstacles())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    _demo() if '--demo' in sys.argv else main()
