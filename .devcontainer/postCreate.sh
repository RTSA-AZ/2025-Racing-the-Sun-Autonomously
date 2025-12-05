#!/usr/bin/env bash
set -euo pipefail

WS=/workspaces/Racing-the-Sun-Autonomously/rts_ws
mkdir -p "$WS/src"
echo "Using workspace: $WS"

source /opt/ros/humble/setup.bash

rosdep update || true
rosdep install --from-paths "$WS/src" -y --ignore-src || true
(cd "$WS" && colcon build) || true

grep -qxF 'source /opt/ros/humble/setup.bash' ~/.bashrc || \
  echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
grep -qxF "source $WS/install/setup.bash" ~/.bashrc || \
  echo "source $WS/install/setup.bash" >> ~/.bashrc
