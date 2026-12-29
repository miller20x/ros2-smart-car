#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from topic_demo_pkg.msg import Gps


class GpsTalkerNode(Node):
    def __init__(self):
        super().__init__('gps_talker_py_node')
        self.pub = self.create_publisher(Gps, 'gps_talker', 10)
        self.state = 'ok'
        self.x = 3.0
        self.y = 4.0
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        self.x *= 1.01
        self.y *= 1.02
        msg = Gps()
        msg.state = self.state
        msg.x = float(self.x)
        msg.y = float(self.y)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GpsTalkerNode()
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
