#!/usr/bin/env python3

"""Manual SLAM launch that uses wheel odometry yaw for EKF.

This is a test profile for mapping drift diagnosis. It keeps the original
manual_slam_launch.py untouched and swaps only the EKF configuration.
"""

import os

from ament_index_python.packages import get_package_share_directory, get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_dir = get_package_share_directory('yahboomcar_bringup')
    description_dir = get_package_share_path('lunshi_chassis_description')
    default_model_path = description_dir / 'urdf/lunshi_ackermann.urdf.xacro'

    enable_ros_joy_arg = DeclareLaunchArgument(
        'enable_ros_joy',
        default_value='false',
        choices=['true', 'false'],
        description='Start ROS joy_node plus yahboom joystick teleop. SBUS direct control does not need this.',
    )
    driver_min_xlinear_speed_arg = DeclareLaunchArgument(
        'driver_min_xlinear_speed',
        default_value='0.30',
        description='Minimum non-zero ROS cmd_vel linear.x accepted by Ackermann driver.',
    )
    driver_xlinear_limit_arg = DeclareLaunchArgument(
        'driver_xlinear_limit',
        default_value='0.30',
        description='Maximum ROS cmd_vel linear.x accepted by Ackermann driver.',
    )
    driver_angular_limit_arg = DeclareLaunchArgument(
        'driver_angular_limit',
        default_value='0.80',
        description='Maximum ROS cmd_vel angular.z accepted by Ackermann driver.',
    )
    model_arg = DeclareLaunchArgument(
        'model',
        default_value=str(default_model_path),
        description='Absolute path to robot urdf xacro file.',
    )

    robot_description = ParameterValue(Command(['xacro ', LaunchConfiguration('model')]), value_type=str)
    imu_filter_config = os.path.join(bringup_dir, 'param', 'imu_filter_param.yaml')
    ekf_config = os.path.join(bringup_dir, 'param', 'ekf_slam_odom_yaw.yaml')

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    driver_node = Node(
        package='yahboomcar_bringup',
        executable='Ackman_driver_R2',
        parameters=[{
            'linear_direction': -1.0,
            'xlinear_limit': ParameterValue(LaunchConfiguration('driver_xlinear_limit'), value_type=float),
            'min_xlinear_speed': ParameterValue(LaunchConfiguration('driver_min_xlinear_speed'), value_type=float),
            'angular_limit': ParameterValue(LaunchConfiguration('driver_angular_limit'), value_type=float),
            'wheelbase': 0.362295943,
            'max_steering_angle': 45.0,
        }],
        remappings=[('cmd_vel', 'cmd_vel')],
    )

    base_node = Node(
        package='yahboomcar_base_node',
        executable='base_node_R2',
        parameters=[{
            'pub_odom_tf': False,
            'steering_offset': 0.0,
            'wheelbase': 0.362295943,
        }],
    )

    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        parameters=[imu_filter_config],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config],
        remappings=[('/odometry/filtered', '/odom')],
    )

    yahboom_joy_node = Node(
        package='yahboomcar_ctrl',
        executable='yahboom_joy_R2',
        condition=IfCondition(LaunchConfiguration('enable_ros_joy')),
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        condition=IfCondition(LaunchConfiguration('enable_ros_joy')),
    )

    rplidar_s3_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('rplidar_ros'), 'launch'),
            '/rplidar_s3_udp_launch.py',
        ]),
        launch_arguments={'frame_id': 'laser_frame'}.items(),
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
        model_arg,
        joint_state_publisher_node,
        robot_state_publisher_node,
        driver_node,
        base_node,
        imu_filter_node,
        ekf_node,
        joy_node,
        yahboom_joy_node,
        rplidar_s3_node,
        slam,
    ])
