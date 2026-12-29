#!/usr/bin/env bash
set -e

echo "Installing ROS 2 Humble dependencies for DRL-robot-navigation-ros2..."
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-dev \
  ros-humble-sensor-msgs-py \
  ros-humble-xacro \
  ros-humble-joint-state-publisher \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  python3-colcon-common-extensions \
  python3-pip

pip3 install --upgrade torch tensorboard numpy

echo "Done! Next steps:"
echo "  source /opt/ros/humble/setup.bash"
echo "  cd ros2_ws && colcon build --symlink-install"
echo "  source install/setup.bash"
