#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    params_file = LaunchConfiguration('params_file').perform(context)
    port = LaunchConfiguration('port').perform(context)
    publish_tf = LaunchConfiguration('publish_tf')

    node_params = [params_file]
    if port:
        node_params.append({'port': port})

    ydlidar_node = Node(
        package='ydlidar_ros_driver',
        executable='ydlidar_ros_driver_node',
        name='ydlidar_ros_driver',
        output='screen',
        parameters=node_params,
    )

    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_footprint_to_laser_frame',
        condition=IfCondition(publish_tf),
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.2',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'laser_frame',
        ],
    )

    return [ydlidar_node, static_tf_node]


def generate_launch_description():
    pkg_share = get_package_share_directory('ydlidar_ros_driver')
    default_params = os.path.join(pkg_share, 'config', 'X2.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to YDLIDAR X2 parameter YAML file',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='',
            description='Optional serial port override (e.g. /path/to/pts/pts1)',
        ),
        DeclareLaunchArgument(
            'publish_tf',
            default_value='true',
            description='Publish static transform base_footprint -> laser_frame',
        ),
        OpaqueFunction(function=launch_setup),
    ])
