#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from service_demo_pkg.srv import DetectChar


class DetectServerNode(Node):
    def __init__(self):
        super().__init__('server_py_node')
        self.srv = self.create_service(DetectChar, 'detect', self.handle_req)

    def handle_req(self, req, resp):
        self.get_logger().info(f'I got request: {req.detect_flag}')
        if req.detect_flag != 0:
            resp.char_type = 'I am server, detected miller_ros_car'
        else:
            resp.char_type = 'I am server, waiting for detect'
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = DetectServerNode()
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
