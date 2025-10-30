#!/usr/bin/env bash
set -euo pipefail
bash "$(dirname "$0")/common_setup.sh"
LAUNCH_PATH="/home/$USER/rts_ws/launch/database.launch.sh"
mkdir -p ~/rts_ws/launch
cat <<'SH' > "$LAUNCH_PATH"
#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source ~/rts_ws/install/setup.bash
ros2 run rtsa_cam cam_node --ros-args -p camera_name:=cam3 -p width:=640 -p height:=480 -p fps:=10 &
ros2 run rtsa_db_sink sink_node &
wait -n
SH
chmod +x "$LAUNCH_PATH"
echo "$LAUNCH_PATH" | sudo tee /etc/rtsa/launch_script >/dev/null
echo "[Database] Registered and ready."
