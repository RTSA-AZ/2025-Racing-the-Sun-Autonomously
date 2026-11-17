#!/bin/bash

cleanup() {
    kill $(jobs -p) 2>/dev/null
    wait
    exit 0
}
trap cleanup SIGINT SIGTERM

source /opt/ros/jazzy/setup.bash
source /home/rtsa/ros2_ws/install/setup.bash

sleep 2

# 1. Start Camera and YOLOP (Core System)
ros2 run yolop_ros2 camera_node &
ros2 run yolop_ros2 yolop_node &

# 2. Only start LiDAR nodes if the LiDAR USB hardware is actually plugged in
if [ -e /dev/rplidar ]; then
    ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/rplidar serial_baudrate:=460800 &
    ros2 run yolop_ros2 lidar_obstacle_node &
elif [ -e /dev/ttyUSB0 ]; then
    ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/ttyUSB0 serial_baudrate:=460800 &
    ros2 run yolop_ros2 lidar_obstacle_node &
fi

wait
