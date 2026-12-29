#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory('robot_navigation')
    chassis_share = get_package_share_directory('chassis_bringup')
    lidar_share = get_package_share_directory('ydlidar_ros_driver')

    slam_methods = LaunchConfiguration('slam_methods').perform(context)
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context)
    use_sim_time = use_sim_time_str.lower() == 'true'
    bringup_hardware = LaunchConfiguration('bringup_hardware').perform(context).lower() == 'true'
    open_rviz = LaunchConfiguration('open_rviz')

    is_cartographer = (slam_methods == 'cartographer')
    actions = []

    if bringup_hardware:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(chassis_share, 'launch', 'bringup.launch.py')
                ),
                launch_arguments={
                    'is_cartographer': 'true' if is_cartographer else 'false',
                }.items(),
            )
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(lidar_share, 'launch', 'X2.launch.py')
                ),
            )
        )

    if slam_methods == 'slam_toolbox':
        slam_params = os.path.join(nav_share, 'config', 'slam_toolbox_params.yaml')
        actions.append(
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[slam_params, {'use_sim_time': use_sim_time}],
            )
        )
    elif slam_methods == 'cartographer':
        config_dir = os.path.join(nav_share, 'config')
        actions.append(
            Node(
                package='cartographer_ros',
                executable='cartographer_node',
                name='cartographer_node',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
                arguments=[
                    '-configuration_directory', config_dir,
                    '-configuration_basename', 'revo_lds.lua',
                ],
            )
        )
        actions.append(
            Node(
                package='cartographer_ros',
                executable='cartographer_occupancy_grid_node',
                name='cartographer_occupancy_grid_node',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
                arguments=[
                    '-resolution', '0.05',
                    '-publish_period_sec', '1.0',
                ],
            )
        )
    else:
        raise ValueError(
            f"Unsupported slam_methods='{slam_methods}'. Choose 'slam_toolbox' or 'cartographer'."
        )

    rviz_config = os.path.join(nav_share, 'rviz', 'slam.rviz')
    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(open_rviz),
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-d', rviz_config],
        )
    )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_methods',
            default_value='slam_toolbox',
            description='SLAM method: slam_toolbox or cartographer',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('bringup_hardware', default_value='true'),
        DeclareLaunchArgument('open_rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
