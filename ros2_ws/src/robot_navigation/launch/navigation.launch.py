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
    nav_share = get_package_share_directory('robot_navigation')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')
    chassis_share = get_package_share_directory('chassis_bringup')
    lidar_share = get_package_share_directory('ydlidar_ros_driver')

    default_map = os.path.join(nav_share, 'map', 'map.yaml')
    default_params = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(nav_share, 'rviz', 'navigation.rviz')

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    bringup_hardware = LaunchConfiguration('bringup_hardware')
    open_rviz = LaunchConfiguration('open_rviz')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('bringup_hardware', default_value='true'),
        DeclareLaunchArgument('open_rviz', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(chassis_share, 'launch', 'bringup.launch.py')
            ),
            condition=IfCondition(bringup_hardware),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lidar_share, 'launch', 'X2.launch.py')
            ),
            condition=IfCondition(bringup_hardware),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': map_file,
                'use_sim_time': use_sim_time,
                'params_file': params_file,
                'autostart': autostart,
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(open_rviz),
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            arguments=['-d', rviz_config],
        ),
    ])
