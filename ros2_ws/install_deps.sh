#!/usr/bin/env bash
set -e

echo "Installing ROS 2 Humble dependencies for miller_ros_car..."
sudo apt update
sudo apt install -y \
  ros-humble-robot-localization \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-cartographer \
  ros-humble-cartographer-ros \
  ros-humble-imu-filter-madgwick \
  ros-humble-imu-complementary-filter \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-teleop-twist-keyboard \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-rqt-reconfigure \
  ros-humble-sensor-msgs-py \
  python3-colcon-common-extensions \
  socat \
  python3-serial \
  libeigen3-dev \
  libyaml-cpp-dev

echo "Done! Next steps:"
echo "  source /opt/ros/humble/setup.bash"
echo "  colcon build --symlink-install"
echo "  source install/setup.bash"
