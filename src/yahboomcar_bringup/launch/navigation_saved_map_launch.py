import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory('yahboomcar_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')
    nav2_params = os.path.join(bringup_dir, 'param', 'nav2_ackermann.yaml')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value='/home/iecme/maps/site_map.yaml',
        description='Full path to the saved map yaml file')
    enable_joy_arg = DeclareLaunchArgument(
        'enable_joy',
        default_value='false',
        choices=['true', 'false'],
        description='Start joystick teleop node')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'yahboomcar_bringup_ackermann_launch.py')),
        launch_arguments={
            'enable_joy': LaunchConfiguration('enable_joy'),
            'driver_xlinear_limit': '1.0',
        }.items())

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': nav2_params,
            'use_sim_time': 'false',
        }.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': nav2_params,
            'use_sim_time': 'false',
        }.items())

    return LaunchDescription([
        map_arg,
        enable_joy_arg,
        bringup,
        localization,
        navigation,
    ])
