#!/usr/bin/env python3
"""Project wp_follower's planned path onto the floor with the LARS laser.

Subscribes to /plan (wp_follower's latched MarkerArray, plan_frame = map =
Vicon) and draws the path as one polyline in the marker's per-point speed
colours (green slow -> red at max_linear_vel). Clears when the plan is
deleted. Runs where lars_py is installed (the laptop), not on rc99:

    ros2 run robochief_ros2_control plan_laser.py                  # laser
    ros2 run robochief_ros2_control plan_laser.py --sim-canvas     # Pygame preview
"""
import math
import sys

import lars_py as lars  # strips --sim-canvas from argv at import
import rclpy
from lars_py import Canvas, Polyline, Vertex
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

CELL = 0.15      # m grid for spotting repeat laps
REVISIT = 1.0    # m of path: back in an earlier cell after this = a repeat lap
SPACING = 0.20   # m between laser points along the path
JUMP = 0.5       # m: a gap this long is a blanked move, not a drawn line


def laser_points(pts):
    """[(x, y, (r, g, b))] in metres -> laser Vertex list in mm.

    Thins to SPACING and drops points over cells the path already crossed more
    than REVISIT metres earlier, so 20 laps of a loop cost the points of one;
    a gap left behind is blanked.
    """
    first, out, last, arc, prev = {}, [], None, 0.0, None
    for x, y, c in pts:
        if prev is not None:
            arc += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
        cell = (round(x / CELL), round(y / CELL))
        if arc - first.setdefault(cell, arc) > REVISIT:
            continue
        if last is not None and math.hypot(x - last[0], y - last[1]) < SPACING:
            continue
        jump = last is not None and math.hypot(x - last[0], y - last[1]) > JUMP
        # Vicon coordinates -> where the laser actually lands (lars arena correction).
        cx, cy = lars.correct(x * 1000.0, y * 1000.0)
        out.append(Vertex(cx, cy, blanked=jump, color=c))
        last = (x, y)
    return out


class PlanLaser(Node):
    def __init__(self):
        super().__init__('plan_laser')
        self.declare_parameter('broker', '192.168.2.9')
        lars.initialize(self.get_parameter('broker').value, sim_arena=(14000.0, 8000.0))
        self.create_subscription(MarkerArray, '/plan', self._on_plan,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.get_logger().info('plan_laser: waiting for /plan')

    def _on_plan(self, ma):
        for m in ma.markers:
            if m.ns != 'wp_follower' or m.id != 0:
                continue
            if m.action != Marker.ADD:
                lars.clear()
                return
            cols = m.colors or [m.color] * len(m.points)
            pts = [(p.x, p.y, (int(c.r * 255), int(c.g * 255), int(c.b * 255))) for p, c in zip(m.points, cols)]
            v = laser_points(pts)
            canvas = Canvas()
            canvas.add(Polyline(v))
            lars.draw(canvas)
            self.get_logger().info(f'plan_laser: {len(m.points)} plan points -> {len(v)} laser points')


def main():
    rclpy.init()
    node = PlanLaser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    lars.clear()
    lars.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        # Three laps of a 2 m circle: thinned to one lap of ~0.2 m points, nothing blanked.
        lap = [(math.cos(i / 100 * 2 * math.pi), math.sin(i / 100 * 2 * math.pi), (0, 255, 0)) for i in range(100)]
        v = laser_points(lap * 3)
        assert 25 <= len(v) <= 33, len(v)
        assert not any(p.blanked for p in v[1:]), 'repeat laps must not leave blanked jumps'
        # A real jump is blanked.
        v = laser_points([(0, 0, (0, 255, 0)), (0.25, 0, (0, 255, 0)), (3, 0, (0, 255, 0))])
        assert [p.blanked for p in v] == [False, False, True], v
        print('selftest ok')
    else:
        main()
