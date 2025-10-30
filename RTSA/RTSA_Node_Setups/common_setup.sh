#!/usr/bin/env bash
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
export PYTHONWARNINGS="ignore"

ROS_DISTRO="humble"
DOMAIN_ID="42"

# --- Safe sourcing function (prevents unbound variable errors) ---
safe_source() {
  local target="$1"
  if [ -f "$target" ]; then
    set +u        # disable nounset temporarily
    # shellcheck source=/dev/null
    source "$target"
    set -u        # re-enable nounset
  fi
}

echo "[RTSA] ====== Starting RTSA Common Setup ======"

# ---- 0. Verify Internet Connectivity ----
if ! ping -c1 -W3 8.8.8.8 >/dev/null 2>&1; then
  echo "[RTSA] ⚠️ No Internet connectivity detected. Check your laptop sharing or LAN before proceeding."
  exit 1
fi

# ---- 1. System Preparation ----
echo "[RTSA] Updating base system..."
sudo apt update -y && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release git build-essential net-tools chrony rsync \
  python3-colcon-common-extensions python3-rosdep python3-vcstool python3-pip \
  libasio-dev libtinyxml2-dev libeigen3-dev libyaml-cpp-dev wget

# Create swap if needed (for Pi 5 builds)
if [ "$(free -m | awk '/Swap:/ {print $2}')" -lt 2000 ]; then
  echo "[RTSA] Enabling temporary 2 GB swap for build safety..."
  sudo fallocate -l 2G /swapfile || true
  sudo chmod 600 /swapfile
  sudo mkswap /swapfile
  sudo swapon /swapfile
fi

# ---- 2. ROS 2 Minimal Source Build ----
if [ ! -d "$HOME/ros2_humble/install" ]; then
  mkdir -p ~/ros2_humble/src
  cd ~/ros2_humble

  echo "[RTSA] Fetching ROS 2 Humble sources..."
  wget -q https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos -O ros2.repos
  vcs import src < ros2.repos || true

  echo "[RTSA] Pruning non-essential packages..."
  rm -rf src/ros2/rviz src/ros2/ros_tutorials src/ros2/rosbag2 \
         src/ros2/ros_base_tests src/ros2/demos/demo_nodes_py \
         src/ros2/teleop_twist_joy src/ros2/teleop_twist_keyboard \
         src/ros2/ros_testing src/ros2/rqt* src/ros2/examples 2>/dev/null || true

  echo "[RTSA] Setting up rosdep..."
  if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
      sudo rosdep init || true
  fi
  rosdep update
  export ROS_DISTRO=humble

  echo "[RTSA] Installing dependencies..."
  rosdep install --from-paths src --ignore-src -y \
    --skip-keys="fastcdr urdfdom_headers ignition-math6 ignition-cmake2 rti-connext-dds-6.0.1" || true
  sudo apt install -y libfastcdr-dev liburdfdom-headers-dev || true

  echo "[RTSA] Building minimal ROS 2 core..."
  colcon build --symlink-install --parallel-workers $(nproc) \
    --packages-up-to rclcpp rclpy ros2cli demo_nodes_cpp || true
  echo "[RTSA] ROS 2 build complete."
else
  echo "[RTSA] Found existing ROS 2 build at ~/ros2_humble."
fi

# ---- 3. Source ROS Environment safely ----
echo "[RTSA] Sourcing ROS 2 environment safely..."
safe_source ~/ros2_humble/install/setup.bash

# ---- 4. Detect & Rebuild Partial Build (ros2cli missing) ----
if [ ! -d ~/ros2_humble/install/ros2cli ]; then
  echo "[RTSA] Detected partial ROS 2 build — retrying..."
  cd ~/ros2_humble
  colcon build --symlink-install --parallel-workers $(nproc) --continue-on-error \
    --packages-skip iceoryx_hoofs foonathan_memory_vendor pybind11_vendor uncrustify_vendor fastrtps rviz_ogre_vendor || true
  safe_source ~/ros2_humble/install/setup.bash
fi

# ---- 5. RTSA Workspace Setup ----
echo "[RTSA] Setting up RTSA workspace..."
mkdir -p ~/rts_ws/src
cd ~/rts_ws
if [ -d ~/Racing-the-Sun-Autonomously ]; then
  if [ ! -d "src/Racing-the-Sun-Autonomously" ]; then
    cp -r ~/Racing-the-Sun-Autonomously ~/rts_ws/src/
  fi
else
  echo "[RTSA] ⚠️ Project repo not found, skipping copy."
fi

safe_source ~/ros2_humble/install/setup.bash
echo "[RTSA] Building RTSA workspace..."
rosdep install -i --from-path src -y || true
colcon build --symlink-install --continue-on-error || true
echo "[RTSA] RTSA workspace build complete."

# ---- 6. Environment Variables ----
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

# ---- 7. UDP Listeners (Shutdown + Run) ----
echo "[RTSA] Installing UDP listeners..."
sudo mkdir -p /etc/rtsa

# Shutdown listener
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
        print("[Shutdown] Command received. Powering off...")
        os.system("sudo shutdown -h now")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_shutdown_listener.py

# Run listener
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

# Systemd services
sudo tee /etc/systemd/system/rtsa-shutdown-listener.service >/dev/null <<'UNIT'
[Unit]
Description=RTSA UDP Shutdown Listener
After=network-online.target
Wants=network-online.target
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
Wants=network-online.target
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

# ---- 8. Verify ROS 2 Runtime ----
echo "[RTSA] Verifying ROS 2 runtime..."
if command -v ros2 >/dev/null 2>&1; then
  LOGFILE="$HOME/ros2_talker_test.log"
  nohup bash -lc "ros2 run demo_nodes_cpp talker" > "$LOGFILE" 2>&1 &
  sleep 20
  pkill -f "ros2 run demo_nodes_cpp talker" || true
  if grep -q "Publishing:" "$LOGFILE"; then
    echo "[RTSA] ✅ Talker node verified. Log: $LOGFILE"
  else
    echo "[RTSA] ⚠️ Talker did not publish. Check $LOGFILE"
  fi
else
  echo "[RTSA] ❌ ROS 2 CLI missing — build may have failed."
  exit 1
fi

echo "[RTSA] ====== RTSA Common Setup Complete ======"
