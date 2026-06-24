import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    bringup_dir = get_package_share_directory('yahboomcar_bringup')
    explore_planner_frequency_arg = DeclareLaunchArgument(
        'explore_planner_frequency', default_value='0.15',
        description='explore_lite planning frequency in Hz')
    explore_return_to_init_arg = DeclareLaunchArgument(
        'explore_return_to_init', default_value='true',
        description='Return to the initial pose when exploration completes')
    enable_explore_arg = DeclareLaunchArgument(
        'enable_explore', default_value='true', choices=['true', 'false'],
        description='Start explore_lite. Set false for SLAM+Nav2 safety checks.')
    auto_save_map_arg = DeclareLaunchArgument(
        'auto_save_map', default_value='false', choices=['true', 'false'],
        description='Save the SLAM map automatically when this launch shuts down.')
    map_save_path_arg = DeclareLaunchArgument(
        'map_save_path', default_value='/home/iecme/maps/site_map',
        description='Map save path prefix used when auto_save_map is true.')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'yahboomcar_bringup_ackermann_launch.py')),
        launch_arguments={
            'enable_joy': 'false',
            'driver_xlinear_limit': '0.30',
            'driver_min_xlinear_speed': '0.30',
            'driver_angular_limit': '0.80',
            'driver_cmd_vel_topic': 'cmd_vel_safe',
        }.items())

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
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
            'map_update_interval': 5.0,
            'transform_publish_period': 0.1,
            'scan_queue_size': 30,
        }])

    cmd_vel_safety_filter = Node(
        package='yahboomcar_bringup',
        executable='cmd_vel_safety_filter',
        name='cmd_vel_safety_filter',
        output='screen',
        parameters=[{
            'cmd_vel_in': '/cmd_vel',
            'cmd_vel_out': '/cmd_vel_safe',
            'scan_topic': '/scan',
            'measured_vel_topic': '/vel_raw',
            'scan_x_direction': -1.0,
            'scan_y_direction': -1.0,
            'min_scan_range': 0.30,
            'stop_x_front': 0.40,
            'stop_x_rear': 0.30,
            'stop_half_width': 0.24,
            'stop_half_width_rear': 0.18,
            'min_stop_points': 5,
            'scan_timeout': 0.6,
            'cmd_timeout': 0.5,
            'auto_backoff_enabled': True,
            'backoff_speed': 0.30,
            'backoff_duration': 1.0,
            'backoff_cooldown': 0.5,
            'repeat_backoff_window': 15.0,
            'max_backoffs_in_window': 3,
            'blocked_hold_duration': 10.0,
            'stuck_cmd_speed': 0.25,
            'stuck_measured_speed': 0.05,
            'stuck_duration': 1.0,
            'measured_vel_timeout': 0.5,
        }])

    # Minimal nav2 for explore_lite
    nav2_params = os.path.join(bringup_dir, 'param', 'nav2_ackermann.yaml')
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'),
                         'launch', 'navigation_launch.py')),
        launch_arguments={'params_file': nav2_params, 'use_sim_time': 'false'}.items())

    explore_config = os.path.join(
        get_package_share_directory('explore_lite'), 'config', 'params_costmap.yaml')
    explore = Node(
        package='explore_lite', executable='explore',
        name='explore_node', output='screen',
        condition=IfCondition(LaunchConfiguration('enable_explore')),
        parameters=[explore_config, {
            'use_sim_time': False,
            'robot_base_frame': 'base_footprint',
            'planner_frequency': ParameterValue(
                LaunchConfiguration('explore_planner_frequency'), value_type=float),
            'return_to_init': ParameterValue(
                LaunchConfiguration('explore_return_to_init'), value_type=bool),
        }],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])

    auto_save_map = RegisterEventHandler(
        OnShutdown(on_shutdown=[
            ExecuteProcess(
                cmd=[
                    'bash', '-lc',
                    'mkdir -p "$(dirname "$1")" && '
                    'source /opt/ros/humble/setup.bash && '
                    'source ~/driver_ws/install/setup.bash && '
                    'ros2 run nav2_map_server map_saver_cli -f "$1"',
                    'auto_save_map',
                    LaunchConfiguration('map_save_path'),
                ],
                condition=IfCondition(LaunchConfiguration('auto_save_map')),
                output='screen'),
        ]))

    slam_start = TimerAction(period=5.0, actions=[slam])
    nav2_start = TimerAction(period=15.0, actions=[cmd_vel_safety_filter, nav2])
    explore_start = TimerAction(period=30.0, actions=[explore])

    return LaunchDescription([
        explore_planner_frequency_arg,
        explore_return_to_init_arg,
        enable_explore_arg,
        auto_save_map_arg,
        map_save_path_arg,
        bringup,
        slam_start,
        nav2_start,
        explore_start,
        auto_save_map,
    ])
