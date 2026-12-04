#!/usr/bin/env bash
# Puts the gokart package into ~/ros2_ws, builds it with the SYSTEM Python and checks the Jetson.
# Run it from the unzipped folder:   bash gokart/scripts/install.sh
WS="$HOME/ros2_ws"
VENV_PY="${VENV_PY:-$HOME/yolo-env/bin/python}"
ENGINE="$WS/models/yolo26s-sem.engine"
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ok()   { echo "  [ OK ] $*"; }
bad()  { echo "  [FAIL] $*"; FAILED=1; }
note() { echo "  [NOTE] $*"; }
FAILED=0

if [ -n "$VIRTUAL_ENV" ]; then
  echo "The venv is active. Type 'deactivate' first: colcon must use the system Python."; exit 1
fi
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy not found in /opt/ros/jazzy"; exit 1; }
source /opt/ros/jazzy/setup.bash

echo "== 1. copy the package =="
mkdir -p "$WS/src" "$WS/models"
if [ "$SRC" != "$WS/src/gokart" ]; then
  if [ -d "$WS/src/gokart" ]; then
    BK="$WS/gokart_backup_$(date +%Y%m%d_%H%M%S)"
    mv "$WS/src/gokart" "$BK" && note "old package moved to $BK"
  fi
  cp -r "$SRC" "$WS/src/gokart"
fi
chmod +x "$WS/src/gokart/scripts/"*.sh
ok "package is in $WS/src/gokart"

echo "== 2. build (system Python) =="
cd "$WS" && colcon build --symlink-install --packages-select gokart || { echo "colcon build failed"; exit 1; }
source "$WS/install/setup.bash"
ok "built"

echo "== 3. checks =="
[ -x "$VENV_PY" ] && ok "venv Python: $VENV_PY" || bad "no venv Python at $VENV_PY"
if [ -x "$VENV_PY" ]; then
  for m in torch tensorrt cv2 numpy serial rclpy; do
    "$VENV_PY" -c "import $m" 2>/dev/null && ok "venv can import $m" \
      || { bad "venv cannot import $m"; [ "$m" = serial ] && note "fix: $VENV_PY -m pip install pyserial"; }
  done
  "$VENV_PY" -c "import torch,sys; sys.exit(0 if torch.cuda.is_available() else 1)" 2>/dev/null \
    && ok "torch sees the GPU" || bad "torch does not see the GPU"
fi
python3 -c "import cv2,sys; sys.exit(0 if 'GStreamer:                   YES' in cv2.getBuildInformation() else 1)" 2>/dev/null \
  && ok "system OpenCV has GStreamer (camera_node needs it)" \
  || bad "system OpenCV has no GStreamer support: camera_node cannot open the CSI camera"
python3 -c "import cv_bridge" 2>/dev/null && ok "cv_bridge" || bad "cv_bridge missing: sudo apt install ros-jazzy-cv-bridge"
ros2 pkg prefix rplidar_ros >/dev/null 2>&1 && ok "rplidar_ros driver" \
  || bad "rplidar_ros missing: sudo apt install ros-jazzy-rplidar-ros  (or build Slamtec/rplidar_ros, branch ros2)"
[ -f "$ENGINE" ] && ok "engine: $ENGINE" || bad "engine not found. Copy it:  cp /path/to/yolo26s-sem.engine $ENGINE"
id -nG | grep -qw dialout && ok "user is in the dialout group (serial ports)" \
  || bad "not in dialout: sudo usermod -aG dialout $USER  then log out and in"
ls /dev/ttyUSB* >/dev/null 2>&1 && ok "lidar port: $(ls /dev/ttyUSB* | tr '\n' ' ')" || note "no /dev/ttyUSB* (lidar not plugged in yet?)"
ls /dev/ttyACM* >/dev/null 2>&1 && ok "Arduino port: $(ls /dev/ttyACM* | tr '\n' ' ')" || note "no /dev/ttyACM* (Arduino not plugged in yet?)"

echo
if [ "$FAILED" = 0 ]; then
  echo "All good. Start the kart with:   ~/ros2_ws/src/gokart/scripts/kart_start.sh"
else
  echo "Fix the [FAIL] lines above, then run this script again."
fi
