#!/usr/bin/env bash
set -euo pipefail

cd /workspaces/Racing-the-Sun-Autonomously/rts_ws
rosdep update || true
rosdep install --from-paths src -y --ignore-src || true
colcon build || true
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'source /workspaces/Racing-the-Sun-Autonomously/rts_ws/install/setup.bash' >> ~/.bashrc

