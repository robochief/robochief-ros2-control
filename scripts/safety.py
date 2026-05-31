#!/usr/bin/env python3
"""Publishes the arena boundary as a static LINE_STRIP marker on /plan (ns: arena)."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


class ArenaBoundary(Node):
    def __init__(self) -> None:
        super().__init__('arena_boundary')
        self.declare_parameter('arena_x_min', -10.0)
        self.declare_parameter('arena_x_max',  10.0)
        self.declare_parameter('arena_y_min',  -5.0)
        self.declare_parameter('arena_y_max',   5.0)
        self.declare_parameter('frame_id', 'odom')

        self._pub = self.create_publisher(MarkerArray, '/plan', 10)
        # Publish immediately then every 2 s so RViz reconnects always receive it.
        self._publish()
        self.create_timer(2.0, self._publish)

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
        m.scale.x = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.15, 0.15, 0.9
        m.lifetime.sec = 0  # persist until replaced

        for x, y in [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]:
            pt = Point()
            pt.x, pt.y, pt.z = float(x), float(y), 0.0
            m.points.append(pt)

        ma = MarkerArray()
        ma.markers.append(m)
        self._pub.publish(ma)
        self.get_logger().info(
            f'Arena boundary: x=[{x0}, {x1}] y=[{y0}, {y1}]',
            throttle_duration_sec=30.0)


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
