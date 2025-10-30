#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO="humble"
WORKSPACE="~/rts_ws"
DOMAIN_ID="42"

echo "[RTSA] Installing ROS 2 Humble and dependencies..."
sudo apt update -y && sudo apt upgrade -y
sudo apt install -y curl gnupg2 lsb-release software-properties-common git build-essential net-tools chrony rsync

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null

sudo apt update
sudo apt install -y ros-${ROS_DISTRO}-desktop python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo apt install -y python3-opencv python3-picamera2 ros-${ROS_DISTRO}-cv-bridge v4l-utils ffmpeg

sudo rosdep init || true
rosdep update

echo "[RTSA] Setting environment variables..."
if ! grep -q "ROS_DOMAIN_ID" ~/.bashrc; then
cat <<EOF >> ~/.bashrc

# ==== RTSA ROS 2 Environment ====
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ -f ~/rts_ws/install/setup.bash ]; then
  source ~/rts_ws/install/setup.bash
fi
# ================================
EOF
fi

echo "[RTSA] Building existing workspace..."
source /opt/ros/${ROS_DISTRO}/setup.bash
mkdir -p ~/rts_ws
cd ~/rts_ws
rosdep install -i --from-path src -y || true
colcon build --symlink-install || true

echo "[RTSA] Installing UDP listeners..."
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
