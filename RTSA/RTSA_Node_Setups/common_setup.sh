#!/usr/bin/env bash
# ===============================================================
# RTSA Common Setup (Ubuntu 24.04 + ROS 2 Jazzy)
# ===============================================================

set -e
ROS_DISTRO=jazzy
WORKSPACE=~/rts_ws
DOMAIN_ID=42
REPO_SSH_URL="git@github.com:aleksepulveda/Racing-the-Sun-Autonomously.git"
BRANCH="rtsa_cluster"

echo "==============================="
echo " RTSA Common Setup (ROS 2 Jazzy)"
echo "==============================="

# ---------------------------------------------------------------
# 1. System packages and dependencies
# ---------------------------------------------------------------
sudo apt update && sudo apt upgrade -y
sudo apt install -y curl gnupg2 lsb-release build-essential git \
    python3-pip python3-venv python3-colcon-common-extensions \
    python3-rosdep2 python3-vcstool net-tools chrony rsync \
    v4l-utils python3-opencv openssh-client ffmpeg

# ---------------------------------------------------------------
# 2. Add ROS 2 Jazzy repository and GPG key
# ---------------------------------------------------------------
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
fi

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu noble main" | \
sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-${ROS_DISTRO}-ros-base ros-${ROS_DISTRO}-rmw-cyclonedds-cpp

# ---------------------------------------------------------------
# 3. Initialize rosdep
# ---------------------------------------------------------------
sudo rosdep init || true
rosdep update
sudo rosdep fix-permissions

# ---------------------------------------------------------------
# 4. SSH key setup for GitHub (idempotent)
# ---------------------------------------------------------------
if [ ! -f ~/.ssh/id_ed25519 ]; then
  echo "[RTSA] Generating SSH key for GitHub..."
  ssh-keygen -t ed25519 -C "rtsa@$(hostname)" -N "" -f ~/.ssh/id_ed25519
  echo
  echo ">>> Copy the key below into GitHub → Settings → SSH and GPG keys:"
  cat ~/.ssh/id_ed25519.pub
  echo
  read -p "Press Enter once the key is added to GitHub..."
fi
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519

# ---------------------------------------------------------------
# 5. Persistent environment configuration
# ---------------------------------------------------------------
if ! grep -q "ROS_DOMAIN_ID" ~/.bashrc; then
cat <<EOF >> ~/.bashrc

# ==== ROS 2 Jazzy environment (RTSA) ====
source /opt/ros/${ROS_DISTRO}/setup.bash
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ -f ${WORKSPACE}/install/setup.bash ]; then
  source ${WORKSPACE}/install/setup.bash
fi
# ========================================
EOF
fi

source /opt/ros/${ROS_DISTRO}/setup.bash

# ---------------------------------------------------------------
# 6. Workspace creation and build
# ---------------------------------------------------------------
mkdir -p ${WORKSPACE}/src
cd ${WORKSPACE}
if [ ! -d "${WORKSPACE}/src/Racing-the-Sun-Autonomously" ]; then
  git clone -b ${BRANCH} ${REPO_SSH_URL} src/Racing-the-Sun-Autonomously
fi

colcon build --symlink-install
source ${WORKSPACE}/install/local_setup.bash

# ---------------------------------------------------------------
# 7. RTSA UDP Shutdown Listener
# ---------------------------------------------------------------
sudo tee /usr/local/bin/rtsa_shutdown_listener.py > /dev/null <<'PYEOF'
#!/usr/bin/env python3
import socket, os
PORT, TOKEN = 5005, "rtsa_shutdown"
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", PORT))
print(f"[RTSA] Listening for shutdown on UDP {PORT}...")
while True:
    data, _ = sock.recvfrom(1024)
    if data.decode().strip() == TOKEN:
        print("[RTSA] Shutdown token received — powering off.")
        os.system("sudo shutdown -h now")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_shutdown_listener.py

sudo tee /etc/systemd/system/rtsa-shutdown-listener.service > /dev/null <<'EOF'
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
EOF

# ---------------------------------------------------------------
# 8. RTSA UDP Run-Control Listener
# ---------------------------------------------------------------
sudo tee /usr/local/bin/rtsa_run_listener.py > /dev/null <<'PYEOF'
#!/usr/bin/env python3
import socket, os
PORT = 5006
START, STOP = "rtsa_start", "rtsa_stop"
SERVICES = ["rtsa-manager.service", "rtsa-image.service", "rtsa-db.service"]
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", PORT))
print(f"[RTSA] Listening for run-control on UDP {PORT}...")
while True:
    data, _ = sock.recvfrom(1024)
    msg = data.decode().strip()
    if msg == START:
        for s in SERVICES:
            os.system(f"sudo systemctl start {s}")
    elif msg == STOP:
        for s in SERVICES:
            os.system(f"sudo systemctl stop {s}")
PYEOF
sudo chmod +x /usr/local/bin/rtsa_run_listener.py

sudo tee /etc/systemd/system/rtsa-run-listener.service > /dev/null <<'EOF'
[Unit]
Description=RTSA UDP Run Control Listener
After=network-online.target
Wants=network-online.target
[Service]
ExecStart=/usr/bin/python3 /usr/local/bin/rtsa_run_listener.py
Restart=always
User=root
[Install]
WantedBy=multi-user.target
EOF

# ---------------------------------------------------------------
# 9. Finalization
# ---------------------------------------------------------------
sudo systemctl daemon-reload
sudo systemctl enable rtsa-shutdown-listener.service rtsa-run-listener.service
sudo systemctl start  rtsa-shutdown-listener.service rtsa-run-listener.service

echo
echo "✅ Common setup complete (Ubuntu + ROS 2 Jazzy)"
echo "Reboot recommended: sudo reboot"
