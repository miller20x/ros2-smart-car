#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('chassis_bringup')
    output_file = os.path.join(pkg_share, 'param', 'imu_calib.yaml')

    return LaunchDescription([
        Node(
            package='imu_calib',
            executable='do_calib',
            name='do_calib',
            output='screen',
            parameters=[{'output_file': output_file}],
            remappings=[('imu', '/imu/imu_raw')],
        ),
    ])
