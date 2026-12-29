#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('ydlidar_ros_driver')
    default_params = os.path.join(pkg_share, 'config', 'X2.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('port', default_value=''),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'X2.launch.py')),
            launch_arguments={
                'params_file': LaunchConfiguration('params_file'),
                'port': LaunchConfiguration('port'),
                'publish_tf': LaunchConfiguration('publish_tf'),
            }.items(),
        ),
    ])
