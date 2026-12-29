#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('chassis_bringup')
    params_file = os.path.join(pkg_share, 'config', 'chassis_params.yaml')
    imu_calib_file = os.path.join(pkg_share, 'param', 'imu_calib.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'calib_imu.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('odom_frame_id', default_value='odom'),
        Node(
            package='chassis_bringup',
            executable='chassis_drive_node',
            name='chassis_drive',
            output='screen',
            parameters=[params_file, {
                'odom_frame_id': LaunchConfiguration('odom_frame_id'),
                'publish_odom_tf': True,
            }],
        ),
        Node(
            package='imu_calib',
            executable='apply_calib',
            name='apply_calib',
            output='screen',
            parameters=[{
                'calib_file': imu_calib_file,
                'calibrate_gyros': True,
                'gyro_calib_samples': 100,
            }],
            remappings=[
                ('raw', '/imu/imu_raw'),
                ('corrected', '/imu/imu_calib'),
            ],
        ),
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter_madgwick',
            output='screen',
            parameters=[{
                'fixed_frame': 'base_footprint',
                'use_mag': False,
                'publish_tf': False,
                'world_frame': 'enu',
            }],
            remappings=[
                ('imu/data_raw', '/imu/imu_calib'),
                ('imu/data', '/imu/imu_data'),
            ],
        ),
        Node(
            package='imu_complementary_filter',
            executable='complementary_filter_node',
            name='complementary_filter_gain_node',
            output='screen',
            parameters=[{
                'fixed_frame': 'base_footprint',
                'do_bias_estimation': True,
                'do_adaptive_gain': True,
                'use_mag': False,
                'gain_acc': 0.01,
                'gain_mag': 0.01,
            }],
            remappings=[
                ('imu/data_raw', '/imu/imu_data'),
                ('imu/data', '/imu/imu_data2'),
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_imu_link',
            arguments=[
                '--x', '-0.1',
                '--y', '0.01',
                '--z', '0.01',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'base_footprint',
                '--child-frame-id', 'imu_link',
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
