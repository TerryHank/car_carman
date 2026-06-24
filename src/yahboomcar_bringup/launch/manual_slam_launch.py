#!/usr/bin/env python3

"""Manual SLAM launch for DIY R2 Ackermann.

Starts only the hardware, odometry/IMU fusion, lidar, TF tree, and slam_toolbox.
No Nav2, no explore_lite, no autonomous command publisher.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('yahboomcar_bringup')

    enable_ros_joy_arg = DeclareLaunchArgument(
        'enable_ros_joy', default_value='false', choices=['true', 'false'],
        description='Start ROS joy_node plus yahboom joystick teleop. SBUS direct control does not need this.')
    driver_min_xlinear_speed_arg = DeclareLaunchArgument(
        'driver_min_xlinear_speed', default_value='0.30',
        description='Minimum non-zero ROS cmd_vel linear.x accepted by Ackermann driver.')
    driver_xlinear_limit_arg = DeclareLaunchArgument(
        'driver_xlinear_limit', default_value='0.30',
        description='Maximum ROS cmd_vel linear.x accepted by Ackermann driver.')
    driver_angular_limit_arg = DeclareLaunchArgument(
        'driver_angular_limit', default_value='0.80',
        description='Maximum ROS cmd_vel angular.z accepted by Ackermann driver.')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'yahboomcar_bringup_ackermann_launch.py')),
        launch_arguments={
            'enable_joy': LaunchConfiguration('enable_ros_joy'),
            'pub_odom_tf': 'false',
            'driver_cmd_vel_topic': 'cmd_vel',
            'driver_min_xlinear_speed': LaunchConfiguration('driver_min_xlinear_speed'),
            'driver_xlinear_limit': LaunchConfiguration('driver_xlinear_limit'),
            'driver_angular_limit': LaunchConfiguration('driver_angular_limit'),
            'driver_wheelbase': '0.362295943',
            'driver_max_steering_angle': '45.0',
        }.items())

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        condition=IfCondition(LaunchConfiguration('enable_ros_joy')),
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'scan_topic': '/scan',
            'map_start_pose': [0.0, 0.0, 0.0],
            'mode': 'mapping',
            'transform_timeout': 1.0,
            'minimum_time_interval': 1.0,
            'throttle_scans': 2,
            'tf_buffer_duration': 30.0,
            'resolution': 0.05,
            'max_laser_range': 20.0,
            'map_update_interval': 2.0,
            'transform_publish_period': 0.1,
            'scan_queue_size': 30,
        }],
    )

    return LaunchDescription([
        enable_ros_joy_arg,
        driver_min_xlinear_speed_arg,
        driver_xlinear_limit_arg,
        driver_angular_limit_arg,
        bringup,
        joy_node,
        slam,
    ])