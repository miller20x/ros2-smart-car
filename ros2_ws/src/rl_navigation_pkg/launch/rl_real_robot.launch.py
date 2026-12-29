#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rl_share = get_package_share_directory('rl_navigation_pkg')
    chassis_share = get_package_share_directory('chassis_bringup')
    lidar_share = get_package_share_directory('ydlidar_ros_driver')

    params_file = os.path.join(rl_share, 'config', 'rl_real_robot_params.yaml')
    rviz_config = os.path.join(rl_share, 'config', 'rl_real_robot.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value='./pytorch_models'),
        DeclareLaunchArgument('model_name', default_value='TD3_robot'),
        DeclareLaunchArgument('goal_x', default_value='1.0'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('environment_dim', default_value='20'),
        DeclareLaunchArgument('open_rviz', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(chassis_share, 'launch', 'bringup.launch.py')
            ),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lidar_share, 'launch', 'X2.launch.py')
            ),
        ),
        Node(
            package='rl_navigation_pkg',
            executable='rl_navigation_node.py',
            name='rl_navigation_node',
            output='screen',
            parameters=[params_file, {
                'model_path': LaunchConfiguration('model_path'),
                'model_name': LaunchConfiguration('model_name'),
                'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
                'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float),
                'environment_dim': ParameterValue(LaunchConfiguration('environment_dim'), value_type=int),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(LaunchConfiguration('open_rviz')),
            arguments=['-d', rviz_config],
        ),
    ])
