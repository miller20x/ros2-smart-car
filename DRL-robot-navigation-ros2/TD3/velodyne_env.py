import math
import random
import threading
import time

from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker, MarkerArray

GOAL_REACHED_DIST = 0.3
COLLISION_DIST = 0.35
TIME_DELTA = 0.1


def quat_to_yaw(w: float, x: float, y: float, z: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float):
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def check_pos(x: float, y: float) -> bool:
    if -3.8 > x > -6.2 and 6.2 > y > 3.8:
        return False
    if -1.3 > x > -2.7 and 4.7 > y > -0.2:
        return False
    if -0.3 > x > -4.2 and 2.7 > y > 1.3:
        return False
    if -0.8 > x > -4.2 and -2.3 > y > -4.2:
        return False
    if -1.3 > x > -3.7 and -0.8 > y > -2.7:
        return False
    if 4.2 > x > 0.8 and -1.8 > y > -3.2:
        return False
    if 4 > x > 2.5 and 0.7 > y > -3.2:
        return False
    if 6.2 > x > 3.8 and -3.3 > y > -4.2:
        return False
    if 4.2 > x > 1.3 and 3.7 > y > 1.5:
        return False
    if -3.0 > x > -7.2 and 0.5 > y > -1.5:
        return False
    if x > 4.5 or x < -4.5 or y > 4.5 or y < -4.5:
        return False
    return True


class GazeboEnv:
    """ROS 2 Humble Gazebo Classic environment for TD3 Velodyne navigation."""

    def __init__(self, launchfile: str, environment_dim: int):
        del launchfile
        self.environment_dim = environment_dim
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.goal_x = 1.0
        self.goal_y = 0.0
        self.upper = 5.0
        self.lower = -5.0

        self._lock = threading.Lock()
        self.velodyne_data = np.ones(self.environment_dim, dtype=np.float32) * 10.0
        self.last_odom = None

        self.gaps = [[-np.pi / 2 - 0.03, -np.pi / 2 + np.pi / self.environment_dim]]
        for m in range(self.environment_dim - 1):
            self.gaps.append([self.gaps[m][1], self.gaps[m][1] + np.pi / self.environment_dim])
        self.gaps[-1][-1] += 0.03

        if not rclpy.ok():
            rclpy.init()

        self.node = Node('td3_velodyne_env')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

        cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.vel_pub = self.node.create_publisher(Twist, '/p3dx/cmd_vel', cmd_qos)
        self.publisher = self.node.create_publisher(MarkerArray, '/goal_point', 3)
        self.publisher2 = self.node.create_publisher(MarkerArray, '/linear_velocity', 1)
        self.publisher3 = self.node.create_publisher(MarkerArray, '/angular_velocity', 1)

        self.set_state_cli = self.node.create_client(SetEntityState, '/set_entity_state')
        self.unpause_cli = self.node.create_client(Empty, '/unpause_physics')
        self.pause_cli = self.node.create_client(Empty, '/pause_physics')
        self.reset_cli = self.node.create_client(Empty, '/reset_world')

        self.velodyne_sub = self.node.create_subscription(
            PointCloud2, '/velodyne_points', self.velodyne_callback, qos_profile_sensor_data
        )
        self.odom_sub = self.node.create_subscription(
            Odometry, '/p3dx/odom', self.odom_callback, 10
        )

        self.node.get_logger().info('ROS 2 GazeboEnv (Velodyne) initialized!')

    def _call_service(self, client, request, timeout: float = 2.0):
        if not client.wait_for_service(timeout_sec=min(timeout, 1.0)):
            return None
        future = client.call_async(request)
        deadline = time.time() + timeout
        while not future.done() and time.time() < deadline:
            time.sleep(0.005)
        if future.done():
            return future.result()
        return None

    def _set_entity_pose(self, name: str, x: float, y: float, z: float, yaw: float):
        qx, qy, qz, qw = yaw_to_quat(yaw)
        req = SetEntityState.Request()
        req.state.name = name
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = float(z)
        req.state.pose.orientation.x = qx
        req.state.pose.orientation.y = qy
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        self._call_service(self.set_state_cli, req)

    def velodyne_callback(self, v: PointCloud2):
        bins = np.ones(self.environment_dim, dtype=np.float32) * 10.0
        for pt in pc2.read_points(v, field_names=('x', 'y', 'z'), skip_nans=True):
            px, py, pz = float(pt[0]), float(pt[1]), float(pt[2])
            if pz > -0.2:
                beta = math.atan2(py, px)
                dist = math.sqrt(px * px + py * py + pz * pz)
                for j, (low, high) in enumerate(self.gaps):
                    if low <= beta < high:
                        if dist < bins[j]:
                            bins[j] = dist
                        break
        with self._lock:
            self.velodyne_data = bins

    def odom_callback(self, od_data: Odometry):
        with self._lock:
            self.last_odom = od_data

    def step(self, action):
        target = False

        vel_cmd = Twist()
        vel_cmd.linear.x = float(action[0])
        vel_cmd.angular.z = float(action[1])
        self.vel_pub.publish(vel_cmd)
        self.publish_markers(action)

        self._call_service(self.unpause_cli, Empty.Request())
        time.sleep(TIME_DELTA)
        self._call_service(self.pause_cli, Empty.Request())

        with self._lock:
            laser_state = self.velodyne_data.copy()
            odom = self.last_odom

        done, collision, min_laser = self.observe_collision(laser_state)

        if odom is not None:
            self.odom_x = odom.pose.pose.position.x
            self.odom_y = odom.pose.pose.position.y
            q = odom.pose.pose.orientation
            angle = quat_to_yaw(q.w, q.x, q.y, q.z)
        else:
            angle = 0.0

        distance = float(np.linalg.norm([self.odom_x - self.goal_x, self.odom_y - self.goal_y]))
        beta = math.atan2(self.goal_y - self.odom_y, self.goal_x - self.odom_x)
        theta = normalize_angle(beta - angle)

        if distance < GOAL_REACHED_DIST:
            target = True
            done = True

        robot_state = np.array([distance, theta, float(action[0]), float(action[1])], dtype=np.float32)
        state = np.concatenate([laser_state, robot_state])
        reward = self.get_reward(target, collision, action, min_laser)
        return state, reward, done, target

    def reset(self):
        self._call_service(self.reset_cli, Empty.Request())

        angle = random.uniform(-np.pi, np.pi)
        x, y = 0.0, 0.0
        for _ in range(200):
            cand_x = random.uniform(-4.5, 4.5)
            cand_y = random.uniform(-4.5, 4.5)
            if check_pos(cand_x, cand_y):
                x, y = cand_x, cand_y
                break

        self._set_entity_pose('p3dx', x, y, 0.01, angle)
        self.odom_x = x
        self.odom_y = y

        self.change_goal()
        self.random_box()
        self.publish_markers([0.0, 0.0])

        self._call_service(self.unpause_cli, Empty.Request())
        time.sleep(TIME_DELTA)
        self._call_service(self.pause_cli, Empty.Request())

        with self._lock:
            laser_state = self.velodyne_data.copy()

        distance = float(np.linalg.norm([self.odom_x - self.goal_x, self.odom_y - self.goal_y]))
        beta = math.atan2(self.goal_y - self.odom_y, self.goal_x - self.odom_x)
        theta = normalize_angle(beta - angle)

        robot_state = np.array([distance, theta, 0.0, 0.0], dtype=np.float32)
        return np.concatenate([laser_state, robot_state])

    def change_goal(self):
        if self.upper < 10.0:
            self.upper += 0.004
        if self.lower > -10.0:
            self.lower -= 0.004
        for _ in range(500):
            gx = self.odom_x + random.uniform(self.lower, self.upper)
            gy = self.odom_y + random.uniform(self.lower, self.upper)
            if check_pos(gx, gy):
                self.goal_x = gx
                self.goal_y = gy
                return
        self.goal_x = 1.0
        self.goal_y = 0.0

    def random_box(self):
        for i in range(4):
            name = f'cardboard_box_{i}'
            x, y = 0.0, 0.0
            for _ in range(200):
                cx = random.uniform(-6.0, 6.0)
                cy = random.uniform(-6.0, 6.0)
                if not check_pos(cx, cy):
                    continue
                d_robot = np.linalg.norm([cx - self.odom_x, cy - self.odom_y])
                d_goal = np.linalg.norm([cx - self.goal_x, cy - self.goal_y])
                if d_robot >= 1.5 and d_goal >= 1.5:
                    x, y = cx, cy
                    break
            self._set_entity_pose(name, x, y, 0.0, 0.0)

    def publish_markers(self, action):
        stamp = self.node.get_clock().now().to_msg()

        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = stamp
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.id = 0
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.01
        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.pose.orientation.w = 1.0
        marker.pose.position.x = float(self.goal_x)
        marker.pose.position.y = float(self.goal_y)
        marker.pose.position.z = 0.0
        marker_array.markers.append(marker)
        self.publisher.publish(marker_array)

        marker_array2 = MarkerArray()
        marker2 = Marker()
        marker2.header.frame_id = 'odom'
        marker2.header.stamp = stamp
        marker2.type = Marker.CUBE
        marker2.action = Marker.ADD
        marker2.id = 0
        marker2.scale.x = max(abs(float(action[0])), 0.01)
        marker2.scale.y = 0.1
        marker2.scale.z = 0.01
        marker2.color.a = 1.0
        marker2.color.r = 1.0
        marker2.pose.orientation.w = 1.0
        marker2.pose.position.x = 5.0
        marker2.pose.position.y = 0.0
        marker2.pose.position.z = 0.0
        marker_array2.markers.append(marker2)
        self.publisher2.publish(marker_array2)

        marker_array3 = MarkerArray()
        marker3 = Marker()
        marker3.header.frame_id = 'odom'
        marker3.header.stamp = stamp
        marker3.type = Marker.CUBE
        marker3.action = Marker.ADD
        marker3.id = 0
        marker3.scale.x = max(abs(float(action[1])), 0.01)
        marker3.scale.y = 0.1
        marker3.scale.z = 0.01
        marker3.color.a = 1.0
        marker3.color.r = 1.0
        marker3.pose.orientation.w = 1.0
        marker3.pose.position.x = 5.0
        marker3.pose.position.y = 0.2
        marker3.pose.position.z = 0.0
        marker_array3.markers.append(marker3)
        self.publisher3.publish(marker_array3)

    @staticmethod
    def observe_collision(laser_data):
        min_laser = float(np.min(laser_data))
        if min_laser < COLLISION_DIST:
            return True, True, min_laser
        return False, False, min_laser

    @staticmethod
    def get_reward(target, collision, action, min_laser):
        if target:
            return 100.0
        if collision:
            return -100.0
        r3 = (1.0 - min_laser) if min_laser < 1.0 else 0.0
        return float(action[0] / 2.0 - abs(action[1]) / 2.0 - r3 / 2.0)

    def close(self):
        try:
            self.vel_pub.publish(Twist())
            self.executor.shutdown()
            self.node.destroy_node()
        except Exception:
            pass
