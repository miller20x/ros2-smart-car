#!/usr/bin/env python3
# encoding: utf-8
"""Rotate the robot a target angle to calibrate odometry angular scale (ROS 2 Humble)."""

from math import copysign, radians

from chassis_bringup.transform_utils import normalize_angle, quat_to_angle
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
import tf2_ros


class CalibrateAngular(Node):
    def __init__(self):
        super().__init__('calibrate_angular')

        self.rate_hz = float(self.declare_parameter('rate', 20.0).value)
        self.test_angle = radians(float(self.declare_parameter('test_angle', 360.0).value))
        self.speed = float(self.declare_parameter('speed', 0.5).value)
        self.tolerance = radians(float(self.declare_parameter('tolerance', 1.5).value))
        self.odom_angular_scale_correction = float(
            self.declare_parameter('odom_angular_scale_correction', 1.0).value
        )
        self.start_test = bool(self.declare_parameter('start_test', True).value)
        self.base_frame = str(self.declare_parameter('base_frame', 'base_footprint').value)
        self.odom_frame = str(self.declare_parameter('odom_frame', 'odom').value)

        self.add_on_set_parameters_callback(self._on_parameters_set)

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.active = False
        self.reverse = 1
        self.last_angle = 0.0
        self.turn_angle = 0.0
        self.target_angle = self.test_angle

        self.timer = self.create_timer(1.0 / max(self.rate_hz, 1.0), self._control_step)
        self.get_logger().info(
            'CalibrateAngular started (use rqt_reconfigure or `ros2 param set` to control). '
            f'TF: {self.odom_frame} -> {self.base_frame}'
        )

    def _on_parameters_set(self, params):
        for param in params:
            if param.name == 'test_angle':
                self.test_angle = radians(float(param.value))
            elif param.name == 'speed':
                self.speed = float(param.value)
            elif param.name == 'tolerance':
                self.tolerance = radians(float(param.value))
            elif param.name == 'odom_angular_scale_correction':
                self.odom_angular_scale_correction = float(param.value)
            elif param.name == 'start_test':
                self.start_test = bool(param.value)
                if not self.start_test:
                    self.active = False
        return SetParametersResult(successful=True)

    def _get_odom_angle(self):
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=0.1),
            )
            return quat_to_angle(tf_msg.transform.rotation)
        except Exception as exc:
            self.get_logger().warning(
                f'Waiting for TF {self.odom_frame} -> {self.base_frame}: {exc}',
                throttle_duration_sec=2.0,
            )
            return None

    def _control_step(self):
        if not self.start_test:
            self.active = False
            self.cmd_vel_pub.publish(Twist())
            return

        current_angle = self._get_odom_angle()
        if current_angle is None:
            return

        if not self.active:
            self.active = True
            self.last_angle = current_angle
            self.turn_angle = 0.0
            self.target_angle = self.test_angle * self.reverse
            self.reverse = -self.reverse

        delta = self.odom_angular_scale_correction * normalize_angle(current_angle - self.last_angle)
        self.turn_angle += delta
        self.last_angle = current_angle

        error = self.target_angle - self.turn_angle
        self.get_logger().info(
            f'target={self.target_angle:.3f} rad, turned={self.turn_angle:.3f} rad, error={error:.3f} rad',
            throttle_duration_sec=0.5,
        )

        if abs(error) <= self.tolerance:
            self.active = False
            self.start_test = False
            self.set_parameters([Parameter('start_test', Parameter.Type.BOOL, False)])
            self.cmd_vel_pub.publish(Twist())
            self.get_logger().info(f'Angular calibration complete! Total turned={self.turn_angle:.3f} rad')
            return

        move_cmd = Twist()
        move_cmd.angular.z = copysign(self.speed, error)
        self.cmd_vel_pub.publish(move_cmd)

    def stop_robot(self):
        self.get_logger().info('Stopping the robot...')
        self.cmd_vel_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = CalibrateAngular()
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
