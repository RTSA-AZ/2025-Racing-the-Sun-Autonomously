#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS="$REPO_DIR/rts_ws"

if [[ ! -f "/opt/ros/humble/setup.bash" ]]; then
  echo "[run_sim] Missing ROS 2 Humble. Run tools/setup_wsl.sh first." >&2
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

# Helper to ensure the workspace overlay is active
ensure_overlay() {
  # Try to source the overlay
  if [[ -f "$WS/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
  fi
  if ros2 pkg prefix rts_bringup >/dev/null 2>&1; then
    return 0
  fi
  # Fallback: manually extend env if sourcing didn't stick (can happen on /mnt/c)
  local pyver
  pyver=$(python3 -c 'import sys;print(f"{sys.version_info.major}.{sys.version_info.minor}")')
  export AMENT_PREFIX_PATH="$WS/install:${AMENT_PREFIX_PATH:-}"
  export CMAKE_PREFIX_PATH="$WS/install:${CMAKE_PREFIX_PATH:-}"
  export PYTHONPATH="$WS/install/lib/python${pyver}/site-packages:${PYTHONPATH:-}"
  if ros2 pkg prefix rts_bringup >/dev/null 2>&1; then
    echo "[run_sim] Overlay detected via fallback environment."
    return 0
  fi
  return 1
}

# Decide build layout based on existing install, default to merged
BUILD_FLAGS="--merge-install --symlink-install"
if [[ -f "$WS/install/.colcon-layout" ]]; then
  if grep -q "isolated" "$WS/install/.colcon-layout"; then
    BUILD_FLAGS="--symlink-install"
  fi
fi

# Ensure overlay is present; build if not
if ! ensure_overlay; then
  echo "[run_sim] rts_bringup not found in overlay, rebuilding ($BUILD_FLAGS)..."
  (cd "$WS" && colcon build $BUILD_FLAGS)
  if ! ensure_overlay; then
    echo "[run_sim] ERROR: Could not expose workspace overlay. If your repo is on /mnt/c, try building on Linux filesystem (e.g., ~/rts)." >&2
    exit 1
  fi
fi

echo "[run_sim] Launching simulation: ros2 launch rts_bringup video_path_sim.launch.py"
exec ros2 launch rts_bringup video_path_sim.launch.py
