import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory, get_package_share_path

def generate_launch_description():
    urdf = str(get_package_share_path('yahboomcar_description') / 'urdf/yahboomcar_X3.urdf')
    robot_desc = ParameterValue(Command(['xacro ', urdf]), value_type=str)
    driver = Node(package='yahboomcar_bringup', executable='Mcnamu_driver_X3', name='driver_node')
    base = Node(package='yahboomcar_base_node', executable='base_node_X3', name='base_node', parameters=[{'pub_odom_tf': False}])
    lidar = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('rplidar_ros'), 'launch', 'rplidar_s3_udp_launch.py')))
    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        parameters=[os.path.join(get_package_share_directory('yahboomcar_bringup'), 'param', 'ekf_odom_only.yaml')],
        remappings=[('/odometry/filtered', '/odom')])
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        parameters=[{'odom_frame':'odom','base_frame':'base_link','scan_topic':'/scan','map_start_pose':[0.0,0.0,0.0],'mode':'mapping'}])
    joy = Node(package='yahboomcar_ctrl', executable='yahboom_joy_X3', name='joy_ctrl')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': robot_desc}])
    return LaunchDescription([driver, base, lidar, ekf, slam, joy, rsp])
