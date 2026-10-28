#!/bin/bash

# Cleanly kill all background ROS 2 nodes when the service stops
cleanup() {
    echo "Stopping all go-kart ROS 2 nodes..."
    kill $(jobs -p) 2>/dev/null
    wait
    exit 0
}
trap cleanup SIGINT SIGTERM

# 1. Source ROS 2 Jazzy and workspace
source /opt/ros/jazzy/setup.bash
cd /home/rtsa/ros2_ws || exit 1

# Build workspace (optional on boot, kept from your original script)
colcon build --symlink-install --packages-select yolop_ros2
source /home/rtsa/ros2_ws/install/setup.bash

LOG_DIR="/home/rtsa/ros2_ws/logs"
mkdir -p "$LOG_DIR"

# 2. Wait briefly for USB devices (RPLidar & Arduino) and CSI/USB Camera to initialize
sleep 3

# 3. Launch RPLidar C1 Driver (Checks /dev/rplidar first, falls back to /dev/ttyUSB0)
if [ -e /dev/rplidar ]; then
    LIDAR_PORT="/dev/rplidar"
else
    LIDAR_PORT="/dev/ttyUSB0"
fi
echo "Starting RPLidar C1 on $LIDAR_PORT..."
ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=$LIDAR_PORT serial_baudrate:=460800 > "$LOG_DIR/sllidar.log" 2>&1 &

# 4. Launch LiDAR Obstacle Node
echo "Starting lidar_obstacle_node..."
ros2 run yolop_ros2 lidar_obstacle_node > "$LOG_DIR/lidar_obstacle.log" 2>&1 &

# 5. Launch Camera Node
echo "Starting camera_node..."
ros2 run yolop_ros2 camera_node > "$LOG_DIR/camera.log" 2>&1 &

# 6. Launch YOLOP + Steering Fusion Node
echo "Starting yolop_node..."
ros2 run yolop_ros2 yolop_node > "$LOG_DIR/yolop.log" 2>&1 &

echo "All 4 autonomous go-kart nodes are running headlessly."

# Keep the script alive so systemd can monitor the process group
wait
