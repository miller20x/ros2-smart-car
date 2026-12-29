#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from topic_demo_pkg.msg import Gps


class GpsListenerNode(Node):
    def __init__(self):
        super().__init__('gps_listener_py_node')
        self.sub = self.create_subscription(Gps, 'gps_talker', self.listener_callback, 10)

    def listener_callback(self, gps):
        distance = math.sqrt(gps.x ** 2 + gps.y ** 2)
        self.get_logger().info(f'GPS state: {gps.state}, distance: {distance:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = GpsListenerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
