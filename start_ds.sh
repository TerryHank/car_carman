#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/iecme/driver_ws/install/setup.bash
# Start discovery server on Orange Pi
fastdds discovery --server-id 0 -p 11811 &
sleep 1
# Set env and launch
export ROS_DISCOVERY_SERVER=192.168.3.100:11811
export ROS_DOMAIN_ID=0
ros2 launch yahboomcar_bringup slam_only_launch.py
