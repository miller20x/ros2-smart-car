# miller20x 低成本 ROS 小车 — ROS 2 Humble 工作空间

本工作空间将原 ROS 1（Noetic）`catkin_ws` 全部 **8 个功能包**与 `start_conn.py` 完整升级至 **ROS 2 Humble (Ubuntu 22.04 LTS)**。

## 包含功能包

| 功能包 | 说明 |
|---|---|
| `YDLidar-SDK` (`ydlidar_sdk`) | 内置 YDLIDAR SDK，直接随 `colcon build` 构建 |
| `ydlidar_ros_driver` | YDLIDAR X2 激光雷达 ROS 2 驱动（`rclcpp`，`config/X2.yaml`） |
| `imu_calib` | IMU 加速度计 6 面校准（`do_calib`）与校准应用（`apply_calib`） |
| `chassis_bringup` | ESP32-S3 底盘驱动（内置 POSIX `termios` 串口，无需第三方 `serial` 包；后台接收线程 + `robot_localization` EKF + 参数热更新校准脚本） |
| `robot_description` | URDF/Xacro 模型、STL 网格、RViz2 与 Gazebo Classic 仿真插件 |
| `robot_navigation` | SLAM 建图（`slam_toolbox` / `cartographer`）与 Nav2 自主导航 |
| `rl_navigation_pkg` | 基于 TD3 的强化学习避障导航（Gazebo 训练/测试 + 实车部署） |
| `topic_demo_pkg` | 话题通信示例（C++/Python + 自定义 `Gps.msg`） |
| `service_demo_pkg` | 服务通信示例（C++/Python + 自定义 `DetectChar.srv`） |

> **说明**：`../firmware/esp32_car` 中的 ESP32-S3 下位机固件采用自定义 TCP/UDP 二进制协议，与 ROS 1/ROS 2 版本无关，无需重新烧录。

## 1. 安装依赖与编译（Ubuntu 22.04 + ROS 2 Humble）

```bash
chmod +x install_deps.sh
./install_deps.sh

source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 2. 启动 ESP32-S3 无线虚拟串口桥接

```bash
python3 start_conn.py --ip 192.168.64.114 --port 8080
```

脚本会自动通过 `socat` 创建虚拟串口，并更新 `src/` 与 `install/` 中 `chassis_params.yaml` 和 `X2.yaml` 的串口路径。

## 3. 常用功能

### 底盘与雷达单独调试
```bash
ros2 launch chassis_bringup bringup.launch.py open_rviz:=true
ros2 launch ydlidar_ros_driver lidar_view.launch.py
ros2 launch robot_description display.launch.py
ros2 launch robot_description gazebo.launch.py
```

### 校准
```bash
ros2 launch chassis_bringup calibrate_imu.launch.py
ros2 launch chassis_bringup view_imu.launch.py
ros2 launch chassis_bringup calibrate_linear.launch.py
ros2 launch chassis_bringup calibrate_angular.launch.py
```

### SLAM 建图与保存地图
```bash
# 推荐：slam_toolbox
ros2 launch robot_navigation slam_laser.launch.py slam_methods:=slam_toolbox

# 或使用 Cartographer
ros2 launch robot_navigation slam_laser.launch.py slam_methods:=cartographer

# 键盘遥控
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 保存地图
ros2 launch robot_navigation map_saver.launch.py
```

### Nav2 自主导航
```bash
ros2 launch robot_navigation navigation.launch.py
```

### 强化学习导航（`rl_navigation_pkg`）
```bash
ros2 launch rl_navigation_pkg rl_training.launch.py
ros2 run rl_navigation_pkg train_td3.py
```

### 通信示例
```bash
ros2 launch topic_demo_pkg test.launch.py
ros2 run service_demo_pkg detect_server
ros2 run service_demo_pkg detect_client
```
