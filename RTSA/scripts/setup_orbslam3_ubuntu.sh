#!/usr/bin/env bash
set -euo pipefail

echo "[RTSA][ORB-SLAM3 SETUP] Starting..."

ROOT_DIR="$(cd -- \"$(dirname -- \"${BASH_SOURCE[0]}\")/..\" && pwd)"
TP_DIR=\"$ROOT_DIR/rts_ws/third_party\"
ORB_DIR=\"$TP_DIR/ORB_SLAM3\"
PANG_DIR=\"$TP_DIR/Pangolin\"

mkdir -p \"$TP_DIR\"

# ====================================================================
# Swapfile (REQUIRED for Pi 5 compiling ORB-SLAM3)
# ====================================================================
echo \"[+] Checking for swapfile...\"

if ! swapon --show | grep -q swapfile; then
    echo \"[+] Creating 4GB swapfile...\"
    sudo fallocate -l 4G /swapfile
    sudo chmod 600 /swapfile
    sudo mkswap /swapfile
    sudo swapon /swapfile

    # persist swap
    if ! grep -q \"/swapfile\" /etc/fstab; then
        echo \"[+] Adding swapfile to /etc/fstab...\"
        echo \"/swapfile none swap sw 0 0\" | sudo tee -a /etc/fstab
    fi
else
    echo \"[✓] Swapfile already active.\"
fi

# ====================================================================
# System Dependencies
# ====================================================================
echo \"[+] Installing system dependencies...\"
sudo apt-get update
sudo apt-get install -y \\
  build-essential cmake git pkg-config curl \\
  libeigen3-dev libopencv-dev libglew-dev \\
  libglfw3-dev libxkbcommon-dev libfmt-dev \\
  python3-dev python3-pip

# ====================================================================
# Install ROS Jazzy cv_bridge
# ====================================================================
echo \"[+] Installing ROS Jazzy cv_bridge...\"
sudo apt-get install -y ros-jazzy-cv-bridge

# ====================================================================
# Pangolin (stable v0.6 for ARM64 — good for Pi 5)
# ====================================================================
if [[ ! -d \"$PANG_DIR\" ]]; then
    echo \"[+] Cloning Pangolin v0.6...\"
    git clone https://github.com/cggos/pangolin.git \"$PANG_DIR\"
    (cd \"$PANG_DIR\" && git checkout v0.6)
fi

echo \"[+] Building Pangolin...\"
cmake -S \"$PANG_DIR\" -B \"$PANG_DIR/build\" -DCMAKE_BUILD_TYPE=Release
cmake --build \"$PANG_DIR/build\" -- -j$(nproc)
sudo cmake --install \"$PANG_DIR/build\"

# ====================================================================
# ORB-SLAM3 (Clyde McQueen's ARM-stable fork)
# ====================================================================
if [[ ! -d \"$ORB_DIR\" ]]; then
    echo \"[+] Cloning ORB_SLAM3 (Clyde fork)...\"
    git clone --recursive https://github.com/clydemcqueen/ORB_SLAM3.git \"$ORB_DIR\"
fi

echo \"[+] Cleaning old ORB-SLAM3 build...\"
rm -rf \"$ORB_DIR/build\"
mkdir \"$ORB_DIR/build\"

echo \"[+] Configuring ORB-SLAM3...\"
cmake -S \"$ORB_DIR\" -B \"$ORB_DIR/build\" \\
    -DCMAKE_BUILD_TYPE=Release \\
    -DCMAKE_CXX_STANDARD=17

echo \"[+] Building ORB-SLAM3...\"
cmake --build \"$ORB_DIR/build\" -- -j$(nproc)

# ====================================================================
# Vocabulary
# ====================================================================
echo \"[+] Fetching ORBvoc.txt...\"
bash \"$ROOT_DIR/scripts/fetch_orbvoc.sh\"

echo \"[✓] ORB-SLAM3 setup complete.\"
echo \"[RTSA][ORB-SLAM3 SETUP] DONE.\"
