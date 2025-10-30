#!/usr/bin/env bash
set -euo pipefail
ROS_DISTRO="humble"
WORKSPACE="~/rts_ws"
DOMAIN_ID="42"
GIT_URL="https://github.com/aleksepulveda/Racing-the-Sun-Autonomously.git"
GIT_BRANCH="rtsa_cluster"

echo "[RTSA] Updating system and installing base dependencies..."
sudo apt update -y && sudo apt upgrade -y
sudo apt install -y curl gnupg2 lsb-release software-properties-common git build-essential net-tools chrony rsync

echo "[RTSA] Installing ROS 2 Humble..."
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep python3-vcstool

sudo rosdep init || true
rosdep update

echo "[RTSA] Installing camera and vision dependencies..."
sudo apt install -y python3-opencv python3-picamera2 ros-humble-cv-bridge v4l-utils ffmpeg

echo "[RTSA] Setting ROS environment variables..."
if ! grep -q "ROS_DOMAIN_ID" ~/.bashrc; then
cat <<EOF >> ~/.bashrc

# ==== RTSA ROS 2 Environment ====
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ -f ~/rts_ws/install/setup.bash ]; then
  source ~/rts_ws/install/setup.bash
fi
# ================================
EOF
fi

echo "[RTSA] Cloning or updating repo..."
if [ -d ~/Racing-the-Sun-Autonomously ]; then
  cd ~/Racing-the-Sun-Autonomously && git fetch && git checkout rtsa_cluster && git pull
else
  git clone -b rtsa_cluster https://github.com/aleksepulveda/Racing-the-Sun-Autonomously.git ~/Racing-the-Sun-Autonomously
fi

echo "[RTSA] Syncing workspace..."
rsync -a --delete ~/Racing-the-Sun-Autonomously/rts_ws/ ~/rts_ws/

echo "[RTSA] Building workspace..."
source /opt/ros/humble/setup.bash
cd ~/rts_ws
rosdep install -i --from-path src -y || true
colcon build --symlink-install || true

echo "[RTSA] Creating UDP listeners..."
sudo mkdir -p /etc/rtsa

cat <<'PYEOF' | sudo tee /usr/local/bin/rtsa_shutdown_listener.py >/dev/null
#!/usr/bin/env python3
import socket, os
UDP_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", UDP_PORT))
print("[Shutdown Listener] Active on UDP port", UDP_PORT)
while True:
    msg, addr = sock.recvfrom(1024)
    data = msg.decode().strip()
    if data == "rtsa_shutdown":
        print("[Shutdown] Command received, powering off...")
        os.system("sudo shutdown -h now")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_shutdown_listener.py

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
    data = msg.decode().strip()
    if data == "rtsa_start":
        if not proc or proc.poll() is not None:
            with open("/etc/rtsa/launch_script") as f:
                launch = f.read().strip()
            print("[Run] Starting", launch)
            proc = subprocess.Popen(["/bin/bash", "-lc", f"exec {launch}"], preexec_fn=os.setsid)
    elif data == "rtsa_stop":
        if proc and proc.poll() is None:
            print("[Run] Stopping process...")
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            time.sleep(1)
            proc = None
    else:
        print("[Run] Ignored:", data)
PYEOF
sudo chmod +x /usr/local/bin/rtsa_run_listener.py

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
sudo systemctl start rtsa-shutdown-listener rtsa-run-listener

echo "[RTSA] Common setup complete."
