import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    bringup_dir = get_package_share_directory('yahboomcar_bringup')

    driver_node = Node(
        package='yahboomcar_bringup', executable='Mcnamu_driver_X3')

    base_node = Node(
        package='yahboomcar_base_node', executable='base_node_X3',
        parameters=[{'pub_odom_tf': True}])

    return LaunchDescription([driver_node, base_node])
