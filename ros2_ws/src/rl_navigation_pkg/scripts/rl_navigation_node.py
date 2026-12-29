#!/usr/bin/env python3
"""Real Robot Navigation Node using a trained TD3 model (ROS 2 Humble)."""

import math
import os

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rl_navigation_pkg.robot_env import downsample_laserscan, normalize_angle, quat_to_yaw
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
import torch
import torch.nn as nn
import torch.nn.functional as F
from visualization_msgs.msg import Marker, MarkerArray


class Actor(nn.Module):
    """Actor Network for TD3."""

    def __init__(self, state_dim, action_dim):
        super().__init__()
        self.layer_1 = nn.Linear(state_dim, 800)
        self.layer_2 = nn.Linear(800, 600)
        self.layer_3 = nn.Linear(600, action_dim)
        self.tanh = nn.Tanh()

    def forward(self, s):
        s = F.relu(self.layer_1(s))
        s = F.relu(self.layer_2(s))
        return self.tanh(self.layer_3(s))


class RLNavigationNode(Node):
    """Deep Reinforcement Learning Navigation Node for Real Robot."""

    def __init__(self):
        super().__init__('rl_navigation_node')

        self.environment_dim = int(self.declare_parameter('environment_dim', 20).value)
        self.robot_dim = 4
        self.state_dim = self.environment_dim + self.robot_dim
        self.action_dim = 2

        self.model_path = str(self.declare_parameter('model_path', './pytorch_models').value)
        self.model_name = str(self.declare_parameter('model_name', 'TD3_robot').value)

        self.goal_x = float(self.declare_parameter('goal_x', 1.0).value)
        self.goal_y = float(self.declare_parameter('goal_y', 0.0).value)
        self.goal_reached_dist = float(self.declare_parameter('goal_reached_dist', 0.3).value)
        self.collision_dist = float(self.declare_parameter('collision_dist', 0.35).value)
        self.max_linear_vel = float(self.declare_parameter('max_linear_velocity', 0.5).value)
        self.max_angular_vel = float(self.declare_parameter('max_angular_velocity', 1.0).value)
        self.control_freq = float(self.declare_parameter('control_frequency', 10.0).value)
        self.sensor_timeout = float(self.declare_parameter('sensor_timeout', 1.0).value)
        self.odom_frame = str(self.declare_parameter('odom_frame', 'odom').value)

        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.laser_data = np.ones(self.environment_dim, dtype=np.float32) * 10.0
        self.last_odom = None
        self.last_scan_time = None
        self.last_odom_time = None
        self.last_linear_vel = 0.0
        self.last_angular_vel = 0.0
        self.is_navigating = False
        self.goal_reached = False

        self.actor = Actor(self.state_dim, self.action_dim).to(self.device)
        self._load_model()

        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_marker_pub = self.create_publisher(MarkerArray, '/rl_goal_marker', 1)

        self.laser_sub = self.create_subscription(
            LaserScan, '/scan', self._laser_callback, qos_profile_sensor_data
        )
        self.odom_sub = self.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self._goal_callback, 10)

        self.start_srv = self.create_service(SetBool, '/rl_navigation/start', self._start_navigation)
        self.stop_srv = self.create_service(SetBool, '/rl_navigation/stop', self._stop_navigation)
        self.set_goal_srv = self.create_service(SetBool, '/rl_navigation/set_goal', self._set_goal_callback)

        self.control_timer = self.create_timer(1.0 / max(self.control_freq, 1.0), self._control_loop)
        self.get_logger().info(
            f'RL Navigation Node initialized (model={self.model_path}/{self.model_name}, device={self.device})'
        )

    def _load_model(self):
        model_file = os.path.join(self.model_path, f'{self.model_name}_actor.pth')
        if not os.path.exists(model_file):
            self.get_logger().warning(f'Model file not found: {model_file}')
            return
        try:
            self.actor.load_state_dict(torch.load(model_file, map_location=self.device))
            self.actor.eval()
            self.get_logger().info(f'Model loaded successfully from {model_file}')
        except Exception as exc:
            self.get_logger().error(f'Failed to load model: {exc}')

    def _laser_callback(self, msg: LaserScan):
        self.laser_data = downsample_laserscan(msg.ranges, self.environment_dim, max_range=10.0)
        self.last_scan_time = self.get_clock().now()

    def _odom_callback(self, msg: Odometry):
        self.last_odom = msg
        self.last_odom_time = self.get_clock().now()
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

    def _goal_callback(self, msg: PoseStamped):
        self.goal_x = float(msg.pose.position.x)
        self.goal_y = float(msg.pose.position.y)
        self.goal_reached = False
        self.get_logger().info(f'New RViz2 goal received: ({self.goal_x:.2f}, {self.goal_y:.2f})')
        self._publish_goal_marker()

    def _get_robot_heading(self) -> float:
        if self.last_odom is None:
            return 0.0
        q = self.last_odom.pose.pose.orientation
        return quat_to_yaw(q.w, q.x, q.y, q.z)

    def _get_state(self) -> np.ndarray:
        angle = self._get_robot_heading()
        distance = float(np.linalg.norm([self.odom_x - self.goal_x, self.odom_y - self.goal_y]))
        beta = math.atan2(self.goal_y - self.odom_y, self.goal_x - self.odom_x)
        theta = normalize_angle(beta - angle)
        robot_state = np.array(
            [distance, theta, self.last_linear_vel, self.last_angular_vel], dtype=np.float32
        )
        return np.concatenate([self.laser_data, robot_state])

    def _get_action(self, state: np.ndarray) -> np.ndarray:
        with torch.no_grad():
            state_tensor = torch.FloatTensor(state.reshape(1, -1)).to(self.device)
            return self.actor(state_tensor).cpu().numpy().flatten()

    def _stop_robot(self):
        self.is_navigating = False
        self.last_linear_vel = 0.0
        self.last_angular_vel = 0.0
        self.vel_pub.publish(Twist())

    def _publish_goal_marker(self):
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = self.odom_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.id = 0
        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.05
        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.pose.orientation.w = 1.0
        marker.pose.position.x = float(self.goal_x)
        marker.pose.position.y = float(self.goal_y)
        marker.pose.position.z = 0.0
        marker_array.markers.append(marker)
        self.goal_marker_pub.publish(marker_array)

    def _control_loop(self):
        if not self.is_navigating:
            return

        now = self.get_clock().now()
        if self.last_scan_time is None or self.last_odom_time is None:
            self.get_logger().warning('Waiting for /scan and /odom data; stopping robot for safety.')
            self._stop_robot()
            return
        scan_age = (now - self.last_scan_time).nanoseconds * 1e-9
        odom_age = (now - self.last_odom_time).nanoseconds * 1e-9
        if scan_age > self.sensor_timeout:
            self.get_logger().warning(
                f'/scan timeout ({scan_age:.2f}s > {self.sensor_timeout:.2f}s)! Stopping robot.'
            )
            self._stop_robot()
            return
        if odom_age > self.sensor_timeout:
            self.get_logger().warning(
                f'/odom timeout ({odom_age:.2f}s > {self.sensor_timeout:.2f}s)! Stopping robot.'
            )
            self._stop_robot()
            return

        if float(np.min(self.laser_data)) < self.collision_dist:
            self.get_logger().warning('Collision detected! Stopping navigation.')
            self._stop_robot()
            return

        distance = float(np.linalg.norm([self.odom_x - self.goal_x, self.odom_y - self.goal_y]))
        if distance < self.goal_reached_dist:
            self.get_logger().info('Goal reached! Stopping navigation.')
            self.goal_reached = True
            self._stop_robot()
            return

        state = self._get_state()
        action = self._get_action(state)

        linear_vel = float(np.clip((action[0] + 1.0) / 2.0, 0.0, self.max_linear_vel))
        angular_vel = float(np.clip(action[1], -self.max_angular_vel, self.max_angular_vel))

        self.last_linear_vel = linear_vel
        self.last_angular_vel = angular_vel

        vel_cmd = Twist()
        vel_cmd.linear.x = linear_vel
        vel_cmd.angular.z = angular_vel
        self.vel_pub.publish(vel_cmd)
        self._publish_goal_marker()

    def _start_navigation(self, req, resp):
        if req.data:
            self.is_navigating = True
            self.goal_reached = False
            self.get_logger().info('Navigation started')
            resp.success = True
            resp.message = 'Navigation started'
        else:
            resp.success = False
            resp.message = 'Navigation not started (request data is False)'
        return resp

    def _stop_navigation(self, req, resp):
        self._stop_robot()
        self.get_logger().info('Navigation stopped')
        resp.success = True
        resp.message = 'Navigation stopped'
        return resp

    def _set_goal_callback(self, req, resp):
        if req.data:
            self.get_logger().info(f'Active goal: ({self.goal_x:.2f}, {self.goal_y:.2f})')
            self._publish_goal_marker()
            resp.success = True
            resp.message = f'Goal confirmed: ({self.goal_x:.2f}, {self.goal_y:.2f})'
        else:
            resp.success = False
            resp.message = 'Goal not updated'
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = RLNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
