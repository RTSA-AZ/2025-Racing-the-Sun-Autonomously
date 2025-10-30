#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO="humble"
DOMAIN_ID="42"

echo "[RTSA] ====== Starting RTSA Common Setup ======"

# ---- System Preparation ----
echo "[RTSA] Updating base system..."
sudo apt update -y && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release git build-essential net-tools chrony rsync \
  python3-colcon-common-extensions python3-rosdep python3-vcstool python3-pip \
  libasio-dev libtinyxml2-dev libeigen3-dev libyaml-cpp-dev wget

# ---- ROS 2 Minimal Source Build ----
if [ ! -d "$HOME/ros2_humble/install" ]; then
  mkdir -p ~/ros2_humble/src
  cd ~/ros2_humble

  echo "[RTSA] Fetching ROS 2 Humble sources..."
  wget https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos -O ros2.repos
  vcs import src < ros2.repos

  echo "[RTSA] Removing unnecessary packages (visualization, tests, tools)..."
  rm -rf src/ros2/rviz src/ros2/ros_tutorials src/ros2/rosbag2 \
         src/ros2/ros_base_tests src/ros2/demos/demo_nodes_py \
         src/ros2/teleop_twist_joy src/ros2/teleop_twist_keyboard \
         src/ros2/ros_testing src/ros2/rqt* src/ros2/examples 2>/dev/null || true

  echo "[RTSA] Initializing rosdep..."
  sudo rosdep init || true
  rosdep update
  export ROS_DISTRO=humble

  echo "[RTSA] Installing required dependencies..."
  rosdep install --from-paths src --ignore-src -y \
    --skip-keys="fastcdr urdfdom_headers ignition-math6 ignition-cmake2 rti-connext-dds-6.0.1" || true
  sudo apt install -y libfastcdr-dev liburdfdom-headers-dev || true

  echo "[RTSA] Building minimal ROS 2 core (rclcpp, rclpy, ros2cli, demo_nodes_cpp)..."
  colcon build --symlink-install --parallel-workers $(nproc) \
    --packages-up-to rclcpp rclpy ros2cli demo_nodes_cpp || true
  echo "[RTSA] Minimal ROS 2 build complete."
else
  echo "[RTSA] Found existing ROS 2 installation, skipping build."
fi

# ---- Source ROS Environment ----
if [ -f ~/ros2_humble/install/setup.bash ]; then
  source ~/ros2_humble/install/setup.bash
fi

# ---- RTSA Workspace Setup ----
echo "[RTSA] Setting up RTSA workspace..."
mkdir -p ~/rts_ws/src
cd ~/rts_ws

# Copy project repo into workspace if not already there
if [ ! -d "src/Racing-the-Sun-Autonomously" ]; then
  echo "[RTSA] Copying RTSA project repo into workspace..."
  cp -r ~/Racing-the-Sun-Autonomously ~/rts_ws/src/
fi

source ~/ros2_humble/install/setup.bash
echo "[RTSA] Building RTSA workspace..."
rosdep install -i --from-path src -y || true
colcon build --symlink-install --continue-on-error || true
echo "[RTSA] RTSA workspace build complete."

# ---- Environment Variables ----
if ! grep -q "ROS_DOMAIN_ID" ~/.bashrc; then
cat <<EOF >> ~/.bashrc

# ==== RTSA ROS 2 Environment ====
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ -f ~/ros2_humble/install/setup.bash ]; then
  source ~/ros2_humble/install/setup.bash
fi
if [ -f ~/rts_ws/install/setup.bash ]; then
  source ~/rts_ws/install/setup.bash
fi
# ================================
EOF
fi

# ---- Install RTSA UDP Listeners ----
echo "[RTSA] Installing UDP listeners..."
sudo mkdir -p /etc/rtsa

# Shutdown Listener
cat <<'PYEOF' | sudo tee /usr/local/bin/rtsa_shutdown_listener.py >/dev/null
#!/usr/bin/env python3
import socket, os
UDP_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", UDP_PORT))
print("[Shutdown Listener] Listening on UDP port", UDP_PORT)
while True:
    msg, addr = sock.recvfrom(1024)
    if msg.decode().strip() == "rtsa_shutdown":
        print("[Shutdown] Command received. Shutting down...")
        os.system("sudo shutdown -h now")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_shutdown_listener.py

# Run Listener
cat <<'PYEOF' | sudo tee /usr/local/bin/rtsa_run_listener.py >/dev/null
#!/usr/bin/env python3
import socket, subprocess, os, signal, time
UDP_PORT = 5006
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", UDP_PORT))
print("[Run Listener] Listening on UDP port", UDP_PORT)
proc = None
while True:
    msg, addr = sock.recvfrom(1024)
    cmd = msg.decode().strip()
    if cmd == "rtsa_start":
        if not proc or proc.poll() is not None:
            if os.path.exists("/etc/rtsa/launch_script"):
                with open("/etc/rtsa/launch_script") as f:
                    path = f.read().strip()
                print(f"[Run] Starting {path}")
                proc = subprocess.Popen(["/bin/bash", "-lc", f"exec {path}"], preexec_fn=os.setsid)
            else:
                print("[Run] No launch script defined in /etc/rtsa/launch_script")
    elif cmd == "rtsa_stop":
        if proc and proc.poll() is None:
            print("[Run] Stopping process...")
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc = None
    else:
        print(f"[Run] Ignored command: {cmd}")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_run_listener.py

# ---- Create systemd services ----
echo "[RTSA] Creating systemd services..."
sudo tee /etc/systemd/system/rtsa-shutdown-listener.service >/dev/null <<'UNIT'
[Unit]
Description=RTSA UDP Shutdown Listener
After=network-online.target
[Service]
ExecStart=/usr/bin/python3 /usr/local/bin/rtsa_shutdown_listener.py
Restart=always
User=root
[Install]
WantedBy=multi-user.target
UNIT

sudo tee /etc/systemd/system/rtsa-run-listener.service >/dev/null <<'UNIT'
[Unit]
Description=RTSA UDP Run Listener
After=network-online.target
[Service]
ExecStart=/usr/bin/python3 /usr/local/bin/rtsa_run_listener.py
Restart=always
User=root
[Install]
WantedBy=multi-user.target
UNIT

sudo systemctl daemon-reload
sudo systemctl enable rtsa-shutdown-listener rtsa-run-listener
sudo systemctl restart rtsa-shutdown-listener rtsa-run-listener

# ---- Verify ROS 2 Functionality ----
echo "[RTSA] Verifying ROS 2 runtime..."
if command -v ros2 >/dev/null 2>&1; then
  LOGFILE="$HOME/ros2_talker_test.log"
  nohup bash -lc "ros2 run demo_nodes_cpp talker" > "$LOGFILE" 2>&1 &
  sleep 5
  if pgrep -f "ros2 run demo_nodes_cpp talker" >/dev/null; then
    echo "[RTSA] Talker node launched successfully (check $LOGFILE)"
    echo "[RTSA] Run listener in another terminal with:"
    echo "        ros2 run demo_nodes_cpp listener"
  else
    echo "[RTSA]  Talker failed to start. Check $LOGFILE"
  fi
else
  echo "[RTSA] ROS 2 CLI not found — build may have failed."
fi

echo "[RTSA] ====== RTSA Common Setup Complete ======"
