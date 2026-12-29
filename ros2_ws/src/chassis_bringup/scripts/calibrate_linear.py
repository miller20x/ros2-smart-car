#!/usr/bin/env python3
# encoding: utf-8
"""Move the robot a target linear distance to calibrate odometry linear scale (ROS 2 Humble)."""

from math import copysign, pow, sqrt

from geometry_msgs.msg import Point, Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
import tf2_ros


class CalibrateLinear(Node):
    def __init__(self):
        super().__init__('calibrate_linear')

        self.rate_hz = float(self.declare_parameter('rate', 20.0).value)
        self.test_distance = float(self.declare_parameter('test_distance', 1.0).value)
        self.speed = float(self.declare_parameter('speed', 0.2).value)
        self.tolerance = float(self.declare_parameter('tolerance', 0.03).value)
        self.odom_linear_scale_correction = float(
            self.declare_parameter('odom_linear_scale_correction', 1.0).value
        )
        self.start_test = bool(self.declare_parameter('start_test', True).value)
        self.direction = int(self.declare_parameter('direction', 1).value)
        self.base_frame = str(self.declare_parameter('base_frame', 'base_footprint').value)
        self.odom_frame = str(self.declare_parameter('odom_frame', 'odom').value)

        self.add_on_set_parameters_callback(self._on_parameters_set)

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.x_start = None
        self.y_start = None
        self.timer = self.create_timer(1.0 / max(self.rate_hz, 1.0), self._control_step)
        self.get_logger().info(
            'CalibrateLinear started (use rqt_reconfigure or `ros2 param set` to control). '
            f'TF: {self.odom_frame} -> {self.base_frame}'
        )

    def _on_parameters_set(self, params):
        for param in params:
            if param.name == 'test_distance':
                self.test_distance = float(param.value)
            elif param.name == 'speed':
                self.speed = float(param.value)
            elif param.name == 'tolerance':
                self.tolerance = float(param.value)
            elif param.name == 'odom_linear_scale_correction':
                self.odom_linear_scale_correction = float(param.value)
            elif param.name == 'start_test':
                self.start_test = bool(param.value)
            elif param.name == 'direction':
                self.direction = int(param.value)
        return SetParametersResult(successful=True)

    def _get_position(self):
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=0.1),
            )
            t = tf_msg.transform.translation
            return Point(x=t.x, y=t.y, z=t.z)
        except Exception as exc:
            self.get_logger().warning(
                f'Waiting for TF {self.odom_frame} -> {self.base_frame}: {exc}',
                throttle_duration_sec=2.0,
            )
            return None

    def _control_step(self):
        pos = self._get_position()
        if pos is None:
            return

        if self.x_start is None or self.y_start is None or not self.start_test:
            self.x_start = pos.x
            self.y_start = pos.y
            self.cmd_vel_pub.publish(Twist())
            return

        distance = sqrt(pow(pos.x - self.x_start, 2) + pow(pos.y - self.y_start, 2))
        distance *= self.odom_linear_scale_correction
        error = distance - self.test_distance
        self.get_logger().info(
            f'distance={distance:.3f} m, error={error:.3f} m',
            throttle_duration_sec=0.5,
        )

        move_cmd = Twist()
        if abs(error) < self.tolerance:
            self.start_test = False
            self.set_parameters([Parameter('start_test', Parameter.Type.BOOL, False)])
            self.cmd_vel_pub.publish(Twist())
            self.get_logger().info(f'Linear calibration complete! Final distance={distance:.3f} m')
            return

        if self.direction:
            move_cmd.linear.x = copysign(self.speed, -error)
        else:
            move_cmd.linear.y = copysign(self.speed, -error)
        self.cmd_vel_pub.publish(move_cmd)

    def stop_robot(self):
        self.get_logger().info('Stopping the robot...')
        self.cmd_vel_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = CalibrateLinear()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
