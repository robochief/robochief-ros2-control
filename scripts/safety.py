#!/usr/bin/env python3
"""Publishes the arena boundary as a static LINE_STRIP on /arena_boundary.

ponytail: display only, despite the name -- it enforces nothing. The real check is
wp_follower.in_bounds() (rejects waypoints outside arena.yaml). Marked for removal:
drop it (and its bringup/CMake entries) once nobody uses the RViz rectangle.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


_QOS_TRANSIENT = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
)


class ArenaBoundary(Node):
    def __init__(self) -> None:
        super().__init__('arena_boundary')
        self.declare_parameter('arena_x_min', -10.0)
        self.declare_parameter('arena_x_max',  10.0)
        self.declare_parameter('arena_y_min',  -5.0)
        self.declare_parameter('arena_y_max',   5.0)
        self.declare_parameter('frame_id', 'odom')

        # TRANSIENT_LOCAL: any RViz instance that subscribes — even after this
        # node started — immediately receives the cached message, so a fast
        # repeating timer is not needed and would cause bouncing if a stale
        # node instance is still running alongside a fresh one.
        self._pub = self.create_publisher(MarkerArray, '/arena_boundary', _QOS_TRANSIENT)
        # Fire once after the executor starts, then a slow 30 s keepalive.
        self._startup_timer = self.create_timer(0.1, self._first_publish)

    def _first_publish(self) -> None:
        self._startup_timer.cancel()
        self._publish()
        self.create_timer(30.0, self._publish)

    def _publish(self) -> None:
        p = self.get_parameter
        x0 = p('arena_x_min').value
        x1 = p('arena_x_max').value
        y0 = p('arena_y_min').value
        y1 = p('arena_y_max').value

        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = p('frame_id').value
        m.ns = 'arena'
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.08
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.15, 0.15, 0.9
        m.lifetime.sec = 0  # never expire

        for x, y in [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]:
            pt = Point()
            pt.x, pt.y, pt.z = float(x), float(y), 0.0
            m.points.append(pt)

        ma = MarkerArray()
        ma.markers.append(m)
        self._pub.publish(ma)
        self.get_logger().info(
            f'Arena boundary: x=[{x0}, {x1}] y=[{y0}, {y1}]',
            throttle_duration_sec=10.0)


def main() -> None:
    rclpy.init()
    node = ArenaBoundary()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
