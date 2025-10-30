#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO="humble"
WORKSPACE="~/rts_ws"
DOMAIN_ID="42"

sudo apt update -y && sudo apt upgrade -y
sudo apt install -y curl gnupg2 lsb-release software-properties-common git build-essential net-tools chrony rsync

sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null

sudo apt update
sudo apt install -y ros-${ROS_DISTRO}-desktop python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo apt install -y python3-pip python3-opencv python3-picamera2 ros-${ROS_DISTRO}-cv-bridge libcamera-dev v4l-utils ffmpeg

sudo rosdep init || true
rosdep update

if ! grep -q "ROS_DOMAIN_ID" ~/.bashrc; then
cat <<EOF >> ~/.bashrc

# ==== ROS 2 humble (RTSA) ====
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ -f ~/rts_ws/install/setup.bash ]; then
  source ~/rts_ws/install/setup.bash
fi
# ===================================
EOF
fi

mkdir -p ~/rts_ws/src

sudo systemctl enable chronyd
sudo systemctl restart chronyd

sudo usermod -aG video $USER
if ! grep -q "gpu_mem=" /boot/firmware/config.txt 2>/dev/null; then
  echo "gpu_mem=256" | sudo tee -a /boot/firmware/config.txt
fi

sudo mkdir -p /etc/rtsa

sudo tee /usr/local/bin/rtsa_shutdown_listener.py >/dev/null <<'PYEOF'
#!/usr/bin/env python3
import socket, os
UDP_PORT = 5005
TOKEN = "rtsa_shutdown"
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", UDP_PORT))
print("[SHUTDOWN] UDP %d" % UDP_PORT)
while True:
    msg, addr = sock.recvfrom(1024)
    s = msg.decode().strip()
    print("[SHUTDOWN] '%s' from %s" % (s, addr))
    if s == TOKEN:
        os.system("sudo shutdown -h now")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_shutdown_listener.py

sudo tee /usr/local/bin/rtsa_run_listener.py >/dev/null <<'PYEOF'
#!/usr/bin/env python3
import socket, subprocess, os, signal, time

UDP_PORT = 5006
START = "rtsa_start"
STOP  = "rtsa_stop"
LAUNCH_PATH_FILE = "/etc/rtsa/launch_script"

def read_launch_path():
    try:
        with open(LAUNCH_PATH_FILE, "r") as f:
            p = f.read().strip()
            return p if p else None
    except FileNotFoundError:
        return None

print("[RUN] UDP %d; launch file: %s" % (UDP_PORT, LAUNCH_PATH_FILE))
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", UDP_PORT))
process = None

def start_launch():
    global process
    path = read_launch_path()
    if not path or not os.path.exists(path):
        print("[RUN] Launch script missing: %s" % path)
        return
    if process and process.poll() is None:
        print("[RUN] Already running")
        return
    print("[RUN] Starting %s" % path)
    process = subprocess.Popen(["/bin/bash", "-lc", "exec %s" % path], preexec_fn=os.setsid)

def stop_launch():
    global process
    if process and process.poll() is None:
        print("[RUN] Stopping...")
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGTERM)
        except Exception as e:
            print("[RUN] Kill error: %s" % e)
        time.sleep(1)
    process = None

while True:
    data, addr = sock.recvfrom(1024)
    msg = data.decode().strip()
    print("[RUN] '%s' from %s" % (msg, addr))
    if msg == START:
        start_launch()
    elif msg == STOP:
        stop_launch()
    else:
        print("[RUN] Ignored")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_run_listener.py

sudo tee /etc/systemd/system/rtsa-shutdown-listener.service >/dev/null <<'UNIT'
[Unit]
Description=RTSA UDP Shutdown Listener
After=network-online.target
Wants=network-online.target
[Service]
ExecStart=/usr/bin/python3 /usr/local/bin/rtsa_shutdown_listener.py
Restart=always
User=root
StandardOutput=journal
StandardError=journal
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
StandardOutput=journal
StandardError=journal
[Install]
WantedBy=multi-user.target
UNIT

sudo systemctl daemon-reload
sudo systemctl enable rtsa-shutdown-listener rtsa-run-listener
sudo systemctl start rtsa-shutdown-listener rtsa-run-listener

echo "[Common] Installation complete."
