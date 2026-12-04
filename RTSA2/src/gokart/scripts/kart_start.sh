#!/usr/bin/env bash
# kart_start.sh - start the go-kart programs one after another. Ctrl+C stops all of them.

source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

trap 'trap - INT TERM EXIT; kill 0' INT TERM EXIT

echo "[kart] 1/4 lidar driver";    ros2 launch rplidar_ros rplidar_c1_launch.py serial_port:=/dev/ttyUSB0 &
sleep 20
echo "[kart] 2/4 lidar obstacle";  ros2 run gokart lidar_obstacle_node &
sleep 20
echo "[kart] 3/4 camera";          ros2 run gokart camera_node &
sleep 20
echo "[kart] 4/4 steering (AI)";   ~/yolo-env/bin/python -m gokart.yolop_node &

wait