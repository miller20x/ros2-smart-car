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
    pkg_share = get_package_share_directory('chassis_bringup')
    robot_desc_share = get_package_share_directory('robot_description')

    odom_frame_id = LaunchConfiguration('odom_frame_id').perform(context)
    is_cartographer = LaunchConfiguration('is_cartographer').perform(context).lower() == 'true'
    use_ekf = LaunchConfiguration('use_ekf').perform(context).lower() == 'true'
    params_file = LaunchConfiguration('params_file').perform(context)
    usart_port_name = LaunchConfiguration('usart_port_name').perform(context)
    open_rviz = LaunchConfiguration('open_rviz')

    # Avoid dual TF broadcasters on odom -> base_footprint:
    # - Cartographer provides odom TF itself when is_cartographer=true
    # - EKF provides odom TF when use_ekf=true and is_cartographer=false
    # - chassis_drive broadcasts odom TF directly otherwise
    publish_odom_tf = (not use_ekf) and (not is_cartographer)

    overrides = {
        'odom_frame_id': odom_frame_id,
        'publish_odom_tf': publish_odom_tf,
    }
    if usart_port_name:
        overrides['usart_port_name'] = usart_port_name

    chassis_node = Node(
        package='chassis_bringup',
        executable='chassis_drive_node',
        name='chassis_drive',
        output='screen',
        parameters=[params_file, overrides],
    )

    robot_model_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_desc_share, 'launch', 'robot_model_visual.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false'}.items(),
    )

    actions = [chassis_node, robot_model_launch]

    if use_ekf and not is_cartographer:
        ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')
        actions.append(
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[ekf_config, {
                    'odom_frame': odom_frame_id,
                    'world_frame': odom_frame_id,
                }],
            )
        )

    rviz_config = os.path.join(pkg_share, 'rviz', 'bringup.rviz')
    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(open_rviz),
            arguments=['-d', rviz_config],
        )
    )

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('chassis_bringup')
    default_params = os.path.join(pkg_share, 'config', 'chassis_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('odom_frame_id', default_value='odom'),
        DeclareLaunchArgument('is_cartographer', default_value='false'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('usart_port_name', default_value=''),
        DeclareLaunchArgument('open_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
