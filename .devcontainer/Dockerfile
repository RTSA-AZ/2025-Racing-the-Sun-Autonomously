FROM osrf/ros:humble-desktop

# Basic tools and ROS deps
RUN apt-get update && apt-get install -y \
    python3-colcon-common-extensions \
    python3-pip python3-opencv \
    ros-humble-cv-bridge \
    ros-humble-vision-opencv \
    ros-humble-image-transport \
    ros-humble-sensor-msgs \
    ros-humble-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

# Optional Python libs used by tools/
RUN pip3 install --no-cache-dir numpy matplotlib pyyaml

