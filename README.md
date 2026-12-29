# ros2-smart-car

基于 **ROS 2 Humble (Ubuntu 22.04 LTS)** 的软硬件一体智能小车开源项目，涵盖底盘驱动、激光雷达 SLAM 建图、Nav2 自主导航、Gazebo Classic 仿真、TD3 深度强化学习避障导航、ESP32-S3 下位机固件以及双层拓展板 PCB 制板文件。

## 仓库结构

| 目录 / 文件 | 说明 |
|---|---|
| [`ros2_ws/`](ros2_ws/) | 核心 ROS 2 Humble 工作空间（YDLIDAR X2 驱动、ESP32 底盘与 EKF、URDF/Gazebo 模型、SLAM/Nav2、`rl_navigation_pkg`、通信示例） |
| [`DRL-robot-navigation-ros2/`](DRL-robot-navigation-ros2/) | 独立深度强化学习导航仿真工作空间（Pioneer 3-DX + Velodyne VLP-16 + TD3） |
| [`firmware/esp32_car/`](firmware/esp32_car/) | ESP32-S3 下位机固件源码（ESP-IDF，电机/编码器、MPU6050、OLED、WiFi TCP/UDP 透传） |
| [`hardware/pcb/`](hardware/pcb/) | 双层 PCB Gerber 制板文件（`.zip`）、BOM 清单（`.xlsm`）与交互式焊接辅助视图（`.html`） |
| [`assets/`](assets/) | 实车与仿真成果图片、视频关键帧截图 |
| [`ROS2指令.txt`](ROS2指令.txt) | Ubuntu 22.04 / ROS 2 Humble 常用启动与调试指令速查表 |

## 成果展示与运行截图

### 1. SLAM 建图与二维栅格地图

<table>
  <tr>
    <td align="center" valign="top" width="50%">
      <img src="assets/slam_mapping_1.png" alt="SLAM 建图过程 1" width="440" /><br/>
      <b>SLAM 实时建图（过程 1）</b><br/>
      <sub>键盘遥控建图与激光点云实时匹配</sub>
    </td>
    <td align="center" valign="top" width="50%">
      <img src="assets/slam_mapping_2.png" alt="SLAM 建图过程 2" width="440" /><br/>
      <b>SLAM 实时建图（过程 2）</b><br/>
      <sub>回环闭合与障碍物轮廓收敛</sub>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2">
      <img src="assets/slam_map.png" alt="保存的二维栅格地图" width="380" /><br/>
      <b>保存的二维栅格地图（<code>map.png</code>）</b><br/>
      <sub>可用于 Nav2 定位与路径规划</sub>
    </td>
  </tr>
</table>

### 2. 自主导航与路径规划

<table>
  <tr>
    <td align="center" valign="top" width="50%">
      <img src="assets/video_autonomous_nav.jpg" alt="实车自主导航测试场景" width="440" /><br/>
      <b>实车室内障碍场地自主导航（<code>自主导航.mp4</code> 01:17）</b><br/>
      <sub>实体小车在多障碍物场地中自主绕障行进</sub>
    </td>
    <td align="center" valign="top" width="50%">
      <img src="assets/video_cruise_path_planning.jpg" alt="自主巡航与全局路径规划" width="440" /><br/>
      <b>自主巡航与全局路径规划（<code>自主巡航及路径规划.mp4</code> 00:28）</b><br/>
      <sub>RViz 全局/局部代价地图与绿色规划路径</sub>
    </td>
  </tr>
  <tr>
    <td align="center" valign="top" width="50%">
      <img src="assets/nav_step_0.png" alt="导航起点定位" width="440" /><br/>
      <b>导航阶段 0：起点初始化定位</b><br/>
      <sub>加载地图与代价地图膨胀层</sub>
    </td>
    <td align="center" valign="top" width="50%">
      <img src="assets/nav_step_1.png" alt="导航过程 1" width="440" /><br/>
      <b>导航阶段 1：绕行中间障碍物</b><br/>
      <sub>雷达实时更新局部障碍与规划路径</sub>
    </td>
  </tr>
  <tr>
    <td align="center" valign="top" width="50%">
      <img src="assets/nav_step_2.png" alt="导航过程 2" width="440" /><br/>
      <b>导航阶段 2：多障碍狭窄通道穿越</b><br/>
      <sub>全局/局部路径协同避障</sub>
    </td>
    <td align="center" valign="top" width="50%">
      <img src="assets/nav_step_2_1.png" alt="导航过程 2-1" width="440" /><br/>
      <b>导航阶段 2-1：姿态修正与路径跟踪</b><br/>
      <sub>持续跟踪目标航向与雷达点云对齐</sub>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2">
      <img src="assets/nav_step_3.png" alt="导航阶段 3" width="440" /><br/>
      <b>导航阶段 3：目标区域抵达与闭环巡航</b><br/>
      <sub>稳定收敛至目标位置</sub>
    </td>
  </tr>
</table>

### 3. 深度强化学习（TD3）训练与动态避障

<table>
  <tr>
    <td align="center" valign="top" width="50%">
      <img src="assets/drl_training_1.png" alt="TD3 强化学习训练环境" width="440" /><br/>
      <b>TD3 强化学习训练环境（<code>强化学习训练1.png</code>）</b><br/>
      <sub>Gazebo 仿真世界、RViz 激光点云与前视相机联动</sub>
    </td>
    <td align="center" valign="top" width="50%">
      <img src="assets/video_drl_ep25.jpg" alt="TD3 训练前 25 轮" width="440" /><br/>
      <b>训练前 25 轮（<code>深度强化学习模型训练前25轮.mp4</code> 66:46）</b><br/>
      <sub>Epoch 20–23 初期探索阶段（Reward -39 ~ -127）</sub>
    </td>
  </tr>
  <tr>
    <td align="center" valign="top" width="50%">
      <img src="assets/video_drl_ep100.jpg" alt="TD3 训练 100 轮" width="440" /><br/>
      <b>训练 100 轮（<code>深度强化学习100轮.mp4</code> 51:11）</b><br/>
      <sub>Epoch 96–99 策略明显收敛（Reward +34 ~ +83）</sub>
    </td>
    <td align="center" valign="top" width="50%">
      <img src="assets/video_drl_ep100plus.jpg" alt="TD3 训练 100+ 轮" width="440" /><br/>
      <b>训练 100+ 轮（<code>深度强化学习100+轮.mp4</code> 09:50）</b><br/>
      <sub>Epoch 113–116 持续优化绕障轨迹</sub>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2">
      <img src="assets/video_drl_dynamic_car.jpg" alt="动态障碍物强化学习避障" width="520" /><br/>
      <b>动态障碍物实时避障（<code>动态深度强化学习小车.mp4</code> 45:43）</b><br/>
      <sub>红/蓝移动圆柱障碍物仿真，前视相机与激光雷达同步感知（Epoch 130–133）</sub>
    </td>
  </tr>
</table>

### 4. ESP32-S3 烧录与整车使用演示

<table>
  <tr>
    <td align="center" valign="top" width="50%">
      <img src="assets/video_esp32_flash.jpg" alt="ESP32-S3 固件配置与烧录" width="440" /><br/>
      <b>ESP32-S3 固件配置环境（<code>ESP32代码烧录.mp4</code> 03:56）</b><br/>
      <sub>VS Code + ESP-IDF SDK 配置编辑器（menuconfig）</sub>
    </td>
    <td align="center" valign="top" width="50%">
      <img src="assets/video_car_tutorial.jpg" alt="ROS 小车整车调试演示" width="440" /><br/>
      <b>整车导航系统调试（<code>ROS小车使用教程.mp4</code> 13:01）</b><br/>
      <sub>RViz 加载地图、代价地图与雷达扫描可视化</sub>
    </td>
  </tr>
</table>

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
