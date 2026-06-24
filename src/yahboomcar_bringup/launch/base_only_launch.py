import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    bringup_dir = get_package_share_directory('yahboomcar_bringup')

    driver_node = Node(
        package='yahboomcar_bringup', executable='Ackman_driver_R2',
        parameters=[{'linear_direction': -1.0, 'wheelbase': 0.362295943}])

    base_node = Node(
        package='yahboomcar_base_node', executable='base_node_R2',
        parameters=[{'pub_odom_tf': True, 'steering_offset': 0.0, 'wheelbase': 0.362295943}])

    return LaunchDescription([driver_node, base_node])
