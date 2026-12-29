#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from service_demo_pkg.srv import DetectChar


class DetectClientNode(Node):
    def __init__(self):
        super().__init__('client_py_node')
        self.client = self.create_client(DetectChar, 'detect')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Service 'detect' not available, waiting...")

    def send_request(self, flag: int):
        req = DetectChar.Request()
        req.detect_flag = int(flag)
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()


def main(args=None):
    rclpy.init(args=args)
    node = DetectClientNode()
    try:
        resp = node.send_request(1)
        if resp is not None:
            node.get_logger().info(f'响应结果: {resp.char_type}')
        else:
            node.get_logger().error('Service call failed')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
