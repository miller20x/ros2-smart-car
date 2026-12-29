# DRL-robot-navigation (ROS 2 Humble)

基于 TD3 + Velodyne VLP-16（Gazebo Classic）的 Pioneer 3-DX 深度强化学习避障导航工作空间，已从 ROS 1 Noetic 完整升级至 **ROS 2 Humble (Ubuntu 22.04 LTS)**。

## 主要变更

- `multi_robot_scenario`: `package.xml` format 3 + `ament_cmake` + Python launch 文件；迁移差速驱动、关节状态、Hokuyo 雷达与相机插件至 ROS 2 Gazebo Classic 插件；修复模型网格路径。
- `velodyne_simulator` / `velodyne_description` / `velodyne_gazebo_plugins`: 将 `GazeboRosVelodyneLaser` 插件完整移植到 `gazebo_ros::Node` + `rclcpp` + `sensor_msgs::msg::PointCloud2`（移除 ROS 1 `CallbackQueue` / `tf::resolve` / `boost::thread`）。
- `TD3.world`: 注入 `libgazebo_ros_state.so` 插件以提供 `/set_entity_state` 服务。
- `TD3/`: `velodyne_env.py`、`train_velodyne_td3.py`、`re_train_velodyne_td3.py`、`test_velodyne_td3.py` 全部迁移至 `rclpy` + `sensor_msgs_py`，移除对 `squaternion` 的依赖，修复 `torch.load(..., map_location=device)` 与整数型参数 bug。

## 构建与运行

```bash
# 1. 构建 ROS 2 工作空间
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# 2. 终端 1：启动仿真世界
ros2 launch multi_robot_scenario TD3_world.launch.py

# 3. 终端 2：生成 Pioneer 3-DX + Velodyne 机器人
ros2 launch multi_robot_scenario pioneer3dx.gazebo.launch.py

# 4. 终端 3：运行 TD3 训练（或测试）
cd ../TD3
python3 train_velodyne_td3.py
# python3 re_train_velodyne_td3.py
# python3 test_velodyne_td3.py

# 5. 可选：打开 RViz2
rviz2 -d ../ros2_ws/src/multi_robot_scenario/launch/pioneer3dx.rviz
```
