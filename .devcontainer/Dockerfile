FROM osrf/ros:humble-desktop

# Basic tools and ROS deps (avoid apt python3-pip due to flaky mirrors)
RUN apt-get update && apt-get install -y --no-install-recommends \
    curl ca-certificates \
    python3-colcon-common-extensions \
    python3-opencv \
    ros-humble-cv-bridge \
    ros-humble-vision-opencv \
    ros-humble-image-transport \
    ros-humble-sensor-msgs \
    ros-humble-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

# Install pip via get-pip to decouple from apt mirror issues
RUN curl -fsSL https://bootstrap.pypa.io/get-pip.py -o /tmp/get-pip.py \
    && python3 /tmp/get-pip.py \
    && rm -f /tmp/get-pip.py

# Optional Python libs used by tools/
RUN pip3 install --no-cache-dir numpy matplotlib pyyaml
