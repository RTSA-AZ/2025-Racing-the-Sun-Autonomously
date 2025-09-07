#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS="$REPO_DIR/rts_ws"

if [[ ! -f "/opt/ros/humble/setup.bash" ]]; then
  echo "[view_hud] Missing ROS 2 Humble. Run tools/setup_wsl.sh first." >&2
  exit 1
fi

source /opt/ros/humble/setup.bash
if [[ -f "$WS/install/setup.bash" ]]; then
  source "$WS/install/setup.bash"
fi

echo "[view_hud] Opening rqt_image_view bound to /hud/image"
exec ros2 run rqt_image_view rqt_image_view --ros-args -r image:=/hud/image

