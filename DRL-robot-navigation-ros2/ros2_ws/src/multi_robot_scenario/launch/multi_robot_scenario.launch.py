#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    mrs_share = get_package_share_directory('multi_robot_scenario')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('robot_name', default_value='p3dx'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mrs_share, 'launch', 'TD3_world.launch.py')
            ),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mrs_share, 'launch', 'pioneer3dx.gazebo.launch.py')
            ),
            launch_arguments={'robot_name': LaunchConfiguration('robot_name')}.items(),
        ),
    ])
