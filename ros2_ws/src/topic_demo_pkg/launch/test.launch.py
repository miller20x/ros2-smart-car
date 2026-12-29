#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return LaunchDescription([
        GroupAction([
            PushRosNamespace('topic_ns'),
            Node(
                package='topic_demo_pkg',
                executable='gps_talker',
                name='gps_talker',
                output='screen',
                remappings=[('gps_talker', '/miller_ros_car')],
            ),
            Node(
                package='topic_demo_pkg',
                executable='gps_listener.py',
                name='gps_listener',
                output='screen',
                remappings=[('gps_talker', '/miller_ros_car')],
            ),
        ]),
    ])
