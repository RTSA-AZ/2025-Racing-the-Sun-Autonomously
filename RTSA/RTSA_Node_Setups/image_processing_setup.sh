#!/usr/bin/env bash
set -euo pipefail
bash "$(dirname "$0")/common_setup.sh"
LAUNCH_PATH="/home/$USER/rts_ws/launch/image_processing.launch.sh"
mkdir -p ~/rts_ws/launch
cat <<'SH' > "$LAUNCH_PATH"
#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source ~/rts_ws/install/setup.bash
ros2 run rtsa_cam cam_node --ros-args -p camera_name:=cam2 -p width:=640 -p height:=480 -p fps:=10 &
ros2 run rts_stitcher pano_node --ros-args -p cam_topics:="[/cam1/image, /cam2/image, /cam3/image]" -p pano_topic:=/camera/pano &
ros2 run rts_centerline centerline_node --ros-args -p pano_topic:=/camera/pano -p centerline_topic:=/cv/centerline &
ros2 run rtsa_arduino_bridge bridge_node --ros-args -p arduino_ip:=192.168.137.10 -p arduino_port:=6000 &
wait -n
SH
chmod +x "$LAUNCH_PATH"
echo "$LAUNCH_PATH" | sudo tee /etc/rtsa/launch_script >/dev/null
echo "[Image Processing] Registered and ready."
