import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    bringup_dir = get_package_share_directory('yahboomcar_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'yahboomcar_bringup_ackermann_launch.py')))

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
        parameters=[{'odom_frame': 'odom', 'base_frame': 'base_footprint',
                     'scan_topic': '/scan', 'map_start_pose': [0.0, 0.0, 0.0],
                     'mode': 'mapping'}])

    # Minimal nav2 for explore_lite
    nav2_params = os.path.join(bringup_dir, 'param', 'nav2_ackermann.yaml')
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'),
                         'launch', 'navigation_launch.py')),
        launch_arguments={'params_file': nav2_params, 'use_sim_time': 'false'}.items())

    explore_config = os.path.join(
        get_package_share_directory('explore_lite'), 'config', 'params.yaml')
    explore = Node(
        package='explore_lite', executable='explore',
        name='explore_node', output='screen',
        parameters=[explore_config, {'use_sim_time': False}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])

    return LaunchDescription([bringup, slam, nav2, explore])
