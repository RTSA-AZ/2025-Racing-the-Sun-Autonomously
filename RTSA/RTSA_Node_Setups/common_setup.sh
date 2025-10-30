#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO="humble"
WORKSPACE="~/rts_ws"
DOMAIN_ID="42"

echo "[RTSA] Updating base system..."
sudo apt update -y && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release git build-essential net-tools chrony rsync python3-colcon-common-extensions python3-rosdep python3-vcstool

# Detect OS
OS_ID=$(grep '^ID=' /etc/os-release | cut -d'=' -f2 | tr -d '"')
OS_VERSION=$(grep '^VERSION_CODENAME=' /etc/os-release | cut -d'=' -f2 | tr -d '"')

echo "[RTSA] Detected OS: ${OS_ID} (${OS_VERSION})"

# ---- ROS 2 Installation / Setup ----
if [ -d "$HOME/ros2_humble/install" ]; then
    echo "[RTSA] Found existing local ROS 2 Humble build at ~/ros2_humble."
    source ~/ros2_humble/install/setup.bash

elif [[ "$OS_ID" == "ubuntu" && "$OS_VERSION" == "jammy" ]]; then
    echo "[RTSA] Installing ROS 2 Humble via apt (Ubuntu 22.04 detected)..."
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | \
        sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt update
    sudo apt install -y ros-${ROS_DISTRO}-desktop
    source /opt/ros/${ROS_DISTRO}/setup.bash

elif [[ "$OS_ID" == "debian" ]]; then
    echo "[RTSA] Debian detected – checking for local ROS 2 source build..."
    if [ ! -d "$HOME/ros2_humble/install" ]; then
        echo "[RTSA] No local ROS 2 found – building ROS 2 Humble from source (this will take ~2 hours)..."
        sudo apt install -y build-essential cmake git python3-colcon-common-extensions \
            python3-rosdep python3-vcstool python3-pip libasio-dev libtinyxml2-dev \
            libeigen3-dev libyaml-cpp-dev wget

        mkdir -p ~/ros2_humble/src
        cd ~/ros2_humble
        wget https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos -O ros2.repos
        PYTHONWARNINGS="ignore" vcs import src < ros2.repos

        echo "[RTSA] Initializing rosdep..."
        sudo rosdep init || true
        rosdep update

        export ROS_DISTRO=humble

        echo "[RTSA] Resolving ROS 2 dependencies (skipping unmapped Debian keys)..."
        rosdep install --from-paths src --ignore-src -y \
          --skip-keys="fastcdr urdfdom_headers ignition-math6 ignition-cmake2 rti-connext-dds-6.0.1"

        sudo apt install -y libfastcdr-dev liburdfdom-headers-dev libignition-math6-dev libignition-cmake2-dev || true

        echo "[RTSA] Starting ROS 2 build (this may take 1–2 hours)..."
        colcon build --symlink-install --parallel-workers $(nproc) || true
        echo "[RTSA] ROS 2 build complete."
    fi
    source ~/ros2_humble/install/setup.bash
else
    echo "[RTSA] Unsupported OS detected. Please build ROS 2 Humble manually."
    exit 1
fi

# ---- Handle partial builds ----
if [ ! -f "$HOME/ros2_humble/install/ros2cli/local_setup.bash" ]; then
    echo "[RTSA] Detected partial build – rebuilding remaining packages..."
    cd ~/ros2_humble
    export ROS_DISTRO=humble
    colcon build --symlink-install --parallel-workers $(nproc) \
        --continue-on-error \
        --packages-skip iceoryx_hoofs foonathan_memory_vendor pybind11_vendor uncrustify_vendor || true
    source ~/ros2_humble/install/setup.bash
fi

# ---- Verify ROS 2 CLI exists ----
if ! command -v ros2 >/dev/null 2>&1; then
    echo "[RTSA] ⚠️ ROS 2 command still not found – build may be incomplete."
    echo "[RTSA] You can rerun colcon manually later if needed."
else
    echo "[RTSA] ✅ ROS 2 command detected."
fi

# ---- ROS Environment Configuration ----
if ! grep -q "ROS_DOMAIN_ID" ~/.bashrc; then
cat <<EOF >> ~/.bashrc

# ==== RTSA ROS 2 Environment ====
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ -f ~/ros2_humble/install/setup.bash ]; then
  source ~/ros2_humble/install/setup.bash
elif [ -f /opt/ros/${ROS_DISTRO}/setup.bash ]; then
  source /opt/ros/${ROS_DISTRO}/setup.bash
fi
if [ -f ~/rts_ws/install/setup.bash ]; then
  source ~/rts_ws/install/setup.bash
fi
# ================================
EOF
fi

# ---- Build workspace (if exists) ----
mkdir -p ~/rts_ws
cd ~/rts_ws
rosdep install -i --from-path src -y || true
colcon build --symlink-install --continue-on-error || true

# ---- Enable UDP listeners ----
echo "[RTSA] Enabling UDP listeners..."
sudo mkdir -p /etc/rtsa

# Shutdown listener
cat <<'PYEOF' | sudo tee /usr/local/bin/rtsa_shutdown_listener.py >/dev/null
#!/usr/bin/env python3
import socket, os
UDP_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", UDP_PORT))
print("[Shutdown Listener] Active on UDP port", UDP_PORT)
while True:
    msg, addr = sock.recvfrom(1024)
    if msg.decode().strip() == "rtsa_shutdown":
        print("[Shutdown] Command received, powering off...")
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
print("[Run Listener] Active on UDP port", UDP_PORT)
proc = None
while True:
    msg, addr = sock.recvfrom(1024)
    cmd = msg.decode().strip()
    if cmd == "rtsa_start":
        if not proc or proc.poll() is not None:
            with open("/etc/rtsa/launch_script") as f:
                path = f.read().strip()
            print(f"[Run] Starting {path}")
            proc = subprocess.Popen(["/bin/bash", "-lc", f"exec {path}"], preexec_fn=os.setsid)
    elif cmd == "rtsa_stop":
        if proc and proc.poll() is None:
            print("[Run] Stopping process...")
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            time.sleep(1)
            proc = None
    else:
        print(f"[Run] Ignored: {cmd}")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_run_listener.py

# Systemd services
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

# ---- Final verification: launch ROS 2 demo node ----
if command -v ros2 >/dev/null 2>&1; then
    echo "[RTSA] Verifying ROS 2 installation with demo talker node..."
    LOGFILE="$HOME/ros2_talker_test.log"
    nohup bash -lc "ros2 run demo_nodes_cpp talker" > "$LOGFILE" 2>&1 &
    sleep 5
    if pgrep -f "ros2 run demo_nodes_cpp talker" >/dev/null; then
        echo "[RTSA] ROS 2 talker node launched successfully!"
        echo "[RTSA] Output logged to $LOGFILE"
        echo "[RTSA] Stop it anytime with: pkill -f 'ros2 run demo_nodes_cpp talker'"
    else
        echo "[RTSA]  ROS 2 talker failed to start. Check $LOGFILE for details."
    fi
else
    echo "[RTSA] ROS 2 not detected — skipping demo run."
fi

echo "[RTSA] Common setup complete!"
