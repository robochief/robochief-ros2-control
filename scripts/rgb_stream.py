#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""RGB for viewing: rotate the (upside-down mounted) D455 colour image upright, JPEG it, publish
/rgb/compressed (sensor_msgs/CompressedImage, image_transport naming: RViz Image display, topic /rgb,
transport 'compressed'). Encodes only while somebody subscribes, so it costs nothing otherwise."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


class RgbStream(Node):
    def __init__(self):
        super().__init__('rgb_stream')
        for k, v in {'in_topic': '/camera/camera/color/image_raw', 'out_topic': '/rgb/compressed',
                     'quality': 70, 'rotate_180': True}.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value                         # noqa: E731
        self.q, self.rot = int(g('quality')), bool(g('rotate_180'))
        self.pub = self.create_publisher(CompressedImage, g('out_topic'), 1)    # reliable: any subscriber can connect
        self.create_subscription(Image, g('in_topic'), self.cb, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def cb(self, m):
        if self.pub.get_subscription_count() == 0 or m.encoding not in ('rgb8', 'bgr8'):
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        if self.rot:
            a = cv2.rotate(a, cv2.ROTATE_180)
        ok, buf = cv2.imencode('.jpg', a[..., ::-1] if m.encoding == 'rgb8' else a, [cv2.IMWRITE_JPEG_QUALITY, self.q])
        if ok:
            out = CompressedImage(header=m.header, format='jpeg')
            out.data = buf.tobytes()
            self.pub.publish(out)


def main():
    rclpy.init()
    n = RgbStream()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
