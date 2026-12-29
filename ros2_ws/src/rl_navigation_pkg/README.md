# rl_navigation_pkg (ROS 2 Humble)

基于 TD3（Twin Delayed Deep Deterministic Policy Gradient）的 ROS 2 Humble 强化学习避障导航功能包，支持 Gazebo Classic 仿真训练、仿真测试与实车部署。

## Python 依赖

```bash
pip3 install torch tensorboard numpy
```

（已移除对 `squaternion` 的依赖，使用纯数学四元数工具。）

## 仿真训练

```bash
# 终端 1：启动 Gazebo 训练环境
ros2 launch rl_navigation_pkg rl_training.launch.py

# 终端 2：运行 TD3 训练
ros2 run rl_navigation_pkg train_td3.py --env-dim 20 --model-dir ./pytorch_models --model-name TD3_robot
```

## 仿真测试

```bash
# 终端 1：启动 Gazebo 测试环境与 RViz2
ros2 launch rl_navigation_pkg rl_testing.launch.py

# 终端 2：运行 TD3 测试
ros2 run rl_navigation_pkg test_td3.py --env-dim 20 --model-dir ./pytorch_models --model-name TD3_robot
```

## 实车部署

```bash
ros2 launch rl_navigation_pkg rl_real_robot.launch.py \
  model_path:=/path/to/pytorch_models model_name:=TD3_robot goal_x:=1.0 goal_y:=0.0 open_rviz:=true

# 控制导航启停
ros2 service call /rl_navigation/start std_srvs/srv/SetBool "{data: true}"
ros2 service call /rl_navigation/stop std_srvs/srv/SetBool "{data: true}"
```

实车运行期间也可在 RViz2 中使用 **2D Goal Pose** 工具直接发布 `/goal_pose` 动态更新目标点。
