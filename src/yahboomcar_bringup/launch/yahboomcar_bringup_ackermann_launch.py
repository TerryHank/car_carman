#!/usr/bin/env python3

"""
Ackermann chassis bringup (DIY: 215mm track, 360mm wheelbase, 106mm wheels)
- RPLidar S3 UDP
- EKF (apt binary + custom params)
"""

from ament_index_python.packages import get_package_share_path, get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import os

print("---------------------robot_type = ackermann (DIY)---------------------")

def generate_launch_description():
    urdf_tutorial_path = get_package_share_path('lunshi_chassis_description')
    default_model_path = urdf_tutorial_path / 'urdf/lunshi_ackermann.urdf.xacro'
    default_rviz_config_path = urdf_tutorial_path / 'rviz/lunshi_ackermann.rviz'

    gui_arg = DeclareLaunchArgument(name='gui', default_value='false', choices=['true', 'false'],
                                    description='Flag to enable joint_state_publisher_gui')
    model_arg = DeclareLaunchArgument(name='model', default_value=str(default_model_path),
                                      description='Absolute path to robot urdf file')
    rviz_arg = DeclareLaunchArgument(name='rvizconfig', default_value=str(default_rviz_config_path),
                                     description='Absolute path to rviz config file')
    pub_odom_tf_arg = DeclareLaunchArgument('pub_odom_tf', default_value='false',
                                            description='Whether to publish the tf from the original odom to the base_footprint')
    enable_joy_arg = DeclareLaunchArgument('enable_joy', default_value='true', choices=['true', 'false'],
                                           description='Start joystick teleop node')
    driver_xlinear_limit_arg = DeclareLaunchArgument('driver_xlinear_limit', default_value='1.0',
                                                     description='Clamp driver linear.x commands in m/s')
    driver_min_xlinear_speed_arg = DeclareLaunchArgument('driver_min_xlinear_speed', default_value='0.0',
                                                        description='Minimum non-zero driver linear.x command in m/s')
    driver_angular_limit_arg = DeclareLaunchArgument('driver_angular_limit', default_value='1.0',
                                                    description='Clamp driver angular.z commands before steering conversion')
    driver_cmd_vel_topic_arg = DeclareLaunchArgument('driver_cmd_vel_topic', default_value='cmd_vel',
                                                     description='Topic consumed by the Ackermann driver for velocity commands')
    driver_wheelbase_arg = DeclareLaunchArgument('driver_wheelbase', default_value='0.362295943',
                                                 description='Ackermann wheelbase used to convert yaw rate to steering angle')
    driver_max_steering_angle_arg = DeclareLaunchArgument('driver_max_steering_angle', default_value='45.0',
                                                          description='Maximum steering angle in degrees')

    robot_description = ParameterValue(Command(['xacro ', LaunchConfiguration('model')]),
                                       value_type=str)

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=UnlessCondition(LaunchConfiguration('gui'))
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(LaunchConfiguration('gui'))
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
    )

    imu_filter_config = os.path.join(
        get_package_share_directory('yahboomcar_bringup'),
        'param',
        'imu_filter_param.yaml'
    )

    # Ackermann driver (car_type=5)
    driver_node = Node(
        package='yahboomcar_bringup',
        executable='Ackman_driver_R2',
        parameters=[{
            'linear_direction': -1.0,
            'xlinear_limit': ParameterValue(LaunchConfiguration('driver_xlinear_limit'), value_type=float),
            'min_xlinear_speed': ParameterValue(LaunchConfiguration('driver_min_xlinear_speed'), value_type=float),
            'angular_limit': ParameterValue(LaunchConfiguration('driver_angular_limit'), value_type=float),
            'wheelbase': ParameterValue(LaunchConfiguration('driver_wheelbase'), value_type=float),
            'max_steering_angle': ParameterValue(LaunchConfiguration('driver_max_steering_angle'), value_type=float),
        }],
        remappings=[('cmd_vel', LaunchConfiguration('driver_cmd_vel_topic'))],
    )

    base_node = Node(
        package='yahboomcar_base_node',
        executable='base_node_R2',
        parameters=[{
            'pub_odom_tf': LaunchConfiguration('pub_odom_tf'),
            'steering_offset': 0.0,
            'wheelbase': 0.362295943,
        }]
    )

    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        parameters=[imu_filter_config]
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[os.path.join(
            get_package_share_directory('yahboomcar_bringup'),
            'param',
            'ekf_diy_ackermann.yaml')],
        remappings=[('/odometry/filtered', '/odom')]
    )

    yahboom_joy_node = Node(
        package='yahboomcar_ctrl',
        executable='yahboom_joy_R2',
        condition=IfCondition(LaunchConfiguration('enable_joy')),
    )

    # RPLidar S3 UDP (Ethernet)
    rplidar_s3_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('rplidar_ros'), 'launch'),
            '/rplidar_s3_udp_launch.py'])
    )

    return LaunchDescription([
        gui_arg,
        model_arg,
        rviz_arg,
        pub_odom_tf_arg,
        enable_joy_arg,
        driver_xlinear_limit_arg,
        driver_min_xlinear_speed_arg,
        driver_angular_limit_arg,
        driver_cmd_vel_topic_arg,
        driver_wheelbase_arg,
        driver_max_steering_angle_arg,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        # rviz_node,
        driver_node,
        base_node,
        imu_filter_node,
        ekf_node,
        yahboom_joy_node,
        rplidar_s3_node,
    ])
