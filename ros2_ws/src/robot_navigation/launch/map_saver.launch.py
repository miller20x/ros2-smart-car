#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('robot_navigation')
    default_map_prefix = os.path.join(nav_share, 'map', 'map')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_file',
            default_value=default_map_prefix,
            description='Output map path prefix (without .pgm/.yaml)',
        ),
        Node(
            package='nav2_map_server',
            executable='map_saver_cli',
            name='map_saver_cli',
            output='screen',
            arguments=['-f', LaunchConfiguration('map_file')],
        ),
    ])
