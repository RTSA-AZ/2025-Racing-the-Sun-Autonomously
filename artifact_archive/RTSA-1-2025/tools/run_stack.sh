#!/usr/bin/env bash
set -euo pipefail

# Launch the RTS stack from the repo root.
# Usage (inside WSL/Ubuntu):
#   bash tools/run_stack.sh

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS="$REPO_DIR/rts_ws"

if [[ ! -f "/opt/ros/humble/setup.bash" ]]; then
  echo "[run_stack] Missing ROS 2 Humble. Run tools/setup_wsl.sh first." >&2
  exit 1
fi

source /opt/ros/humble/setup.bash

# Decide build layout based on existing install, default to merged
BUILD_FLAGS="--merge-install --symlink-install"
if [[ -f "$WS/install/.colcon-layout" ]]; then
  if grep -q "isolated" "$WS/install/.colcon-layout"; then
    BUILD_FLAGS="--symlink-install"
  fi
fi

# Helper to ensure the workspace overlay is active
ensure_overlay() {
  if [[ -f "$WS/install/setup.bash" ]]; then
    source "$WS/install/setup.bash"
  fi
  if ros2 pkg prefix rts_bringup >/dev/null 2>&1; then
    return 0
  fi
  local pyver
  pyver=$(python3 -c 'import sys;print(f"{sys.version_info.major}.{sys.version_info.minor}")')
  export AMENT_PREFIX_PATH="$WS/install:${AMENT_PREFIX_PATH:-}"
  export CMAKE_PREFIX_PATH="$WS/install:${CMAKE_PREFIX_PATH:-}"
  export PYTHONPATH="$WS/install/lib/python${pyver}/site-packages:${PYTHONPATH:-}"
  if ros2 pkg prefix rts_bringup >/dev/null 2>&1; then
    echo "[run_stack] Overlay detected via fallback environment."
    return 0
  fi
  return 1
}

if ! ensure_overlay; then
  echo "[run_stack] rts_bringup not found in overlay, rebuilding ($BUILD_FLAGS)..."
  (cd "$WS" && colcon build $BUILD_FLAGS)
  if ! ensure_overlay; then
    echo "[run_stack] ERROR: Could not expose workspace overlay. If your repo is on /mnt/c, try building on Linux filesystem (e.g., ~/rts)." >&2
    exit 1
  fi
fi

missing=0
for dev in /dev/video0 /dev/video1 /dev/video2; do
  if [[ ! -e "$dev" ]]; then missing=$((missing+1)); fi
done
if (( missing > 0 )); then
  echo "[run_stack] Warning: One or more /dev/video[0-2] devices not found. Stitcher may not run." >&2
fi

echo "[run_stack] Launching: ros2 launch rts_bringup video_path_usb.launch.py"
exec ros2 launch rts_bringup video_path_usb.launch.py
