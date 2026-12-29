# ros2-smart-car

基于 **ROS 2 Humble (Ubuntu 22.04 LTS)** 的软硬件一体智能小车开源项目，涵盖底盘驱动、激光雷达 SLAM 建图、Nav2 自主导航、Gazebo Classic 仿真、TD3 深度强化学习避障导航、ESP32-S3 下位机固件以及双层拓展板 PCB 制板文件。

## 仓库结构

| 目录 / 文件 | 说明 |
|---|---|
| [`ros2_ws/`](ros2_ws/) | 核心 ROS 2 Humble 工作空间（YDLIDAR X2 驱动、ESP32 底盘与 EKF、URDF/Gazebo 模型、SLAM/Nav2、`rl_navigation_pkg`、通信示例） |
| [`DRL-robot-navigation-ros2/`](DRL-robot-navigation-ros2/) | 独立深度强化学习导航仿真工作空间（Pioneer 3-DX + Velodyne VLP-16 + TD3） |
| [`firmware/esp32_car/`](firmware/esp32_car/) | ESP32-S3 下位机固件源码（ESP-IDF，电机/编码器、MPU6050、OLED、WiFi TCP/UDP 透传） |
| [`hardware/pcb/`](hardware/pcb/) | 双层 PCB Gerber 制板文件（`.zip`）、BOM 清单（`.xlsm`）与交互式焊接辅助视图（`.html`） |
| [`ROS2指令.txt`](ROS2指令.txt) | Ubuntu 22.04 / ROS 2 Humble 常用启动与调试指令速查表 |

## 核心升级亮点（ROS 1 Noetic → ROS 2 Humble）

- **内置激光雷达 SDK**：`ros2_ws/src/YDLidar-SDK` 随 `colcon build` 直接编译，搭配 `rclcpp` 版 `ydlidar_ros_driver`。
- **零第三方串口依赖底盘驱动**：`chassis_bringup` 采用内置 POSIX `termios` 串口通信与后台接收线程，集成 `robot_localization` EKF 与参数热更新校准脚本。
- **现代导航与建图栈**：`robot_navigation` 完整适配 `slam_toolbox`、Cartographer 与 Nav2 自主导航。
- **Gazebo Classic 仿真与插件迁移**：`robot_description`、`multi_robot_scenario` 与 `velodyne_simulator` 均已升级为 `package.xml` format 3、现代 `xacro` 与 ROS 2 Gazebo 插件。
- **强化学习迁移至 `rclpy`**：`rl_navigation_pkg` 与 `DRL-robot-navigation-ros2/TD3` 移除对 `squaternion` 等旧依赖的要求，支持 Gazebo 训练、测试与实车部署。

## 快速开始

### 1. 硬件 PCB 与 BOM

`hardware/pcb/` 目录提供两版双层板 Gerber 压缩包，可直接上传打样：
- `Gerber_PCB1_2026-03-07.zip`
- `ROS_Gerber_PCB.zip`
- `BOM_ROS小车ESP32拓展板.xlsm`（元器件采购清单）
- `ros小车拓展板焊接辅助视图.html`（浏览器打开辅助焊接定位）

### 2. 烧录 ESP32-S3 下位机固件

进入 `firmware/esp32_car/`，先在 `components/wifi/include/wifi.h` 中填写你的 WiFi 名称与密码（已做开源脱敏占位处理）：

```c
#define DEFAULT_WIFI_SSID           "YOUR_WIFI_SSID"
#define DEFAULT_WIFI_PASSWORD       "YOUR_WIFI_PASSWORD"
#define DEFAULT_WIFI_AP_PSWD        "YOUR_AP_PASSWORD" // 至少 8 位
```

然后使用 ESP-IDF 编译烧录：

```bash
cd firmware/esp32_car
idf.py set-target esp32s3
idf.py build
idf.py -p <串口设备> flash monitor
```

### 3. 构建并运行核心 ROS 2 工作空间（Ubuntu 22.04 + ROS 2 Humble）

```bash
cd ros2_ws
chmod +x install_deps.sh
./install_deps.sh

source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

实车连接（通过 `socat` 创建虚拟串口并自动更新 YAML 配置）：

```bash
python3 start_conn.py --ip <ESP32_IP> --port 8080
```

常用启动示例（完整命令见 [`ROS2指令.txt`](ROS2指令.txt)）：

```bash
# 底盘 + EKF + RViz2
ros2 launch chassis_bringup bringup.launch.py open_rviz:=true

# SLAM 建图（slam_toolbox / cartographer）
ros2 launch robot_navigation slam_laser.launch.py slam_methods:=slam_toolbox

# Nav2 自主导航
ros2 launch robot_navigation navigation.launch.py

# 实车/仿真 TD3 强化学习导航
ros2 launch rl_navigation_pkg rl_training.launch.py
ros2 run rl_navigation_pkg train_td3.py
```

### 4. 独立 DRL 仿真（Pioneer 3-DX + Velodyne VLP-16）

```bash
cd DRL-robot-navigation-ros2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 终端 1：启动仿真世界
ros2 launch multi_robot_scenario TD3_world.launch.py

# 终端 2：生成机器人
ros2 launch multi_robot_scenario pioneer3dx.gazebo.launch.py

# 终端 3：运行 TD3 训练
cd ../TD3
python3 train_velodyne_td3.py
```

## 开源说明

- 本仓库已移除原开发机本地路径、维护者旧邮箱及硬编码 WiFi 密码等敏感信息。
- 第三方开源组件（`YDLidar-SDK`、`ydlidar_ros_driver`、`imu_calib`、`velodyne_simulator` 等）保留其原作者与维护者信息及原始许可证。
