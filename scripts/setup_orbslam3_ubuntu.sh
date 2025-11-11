#!/usr/bin/env bash
set -euo pipefail

# This script sets up ORB_SLAM3 under Ubuntu/WSL for this workspace.
# It installs dependencies, clones ORB_SLAM3 into rts_ws/src/third_party, and builds it.

ROOT_DIR=$(cd "$(dirname "$0")/.." && pwd)
TP_DIR="$ROOT_DIR/rts_ws/src/third_party"
ORB_DIR="$TP_DIR/ORB_SLAM3"

echo "[+] Installing dependencies (requires sudo)"
sudo apt-get update
sudo apt-get install -y build-essential cmake git libeigen3-dev libopencv-dev libfmt-dev
# sudo apt-get install -y libglew-dev libgl1-mesa-dev libglfw3-dev libxkbcommon-dev libpangolin-dev

if [ ! -d "$TP_DIR" ]; then
  mkdir -p "$TP_DIR"
fi

if [ ! -d "$ORB_DIR" ]; then
  echo "[+] Cloning ORB_SLAM3"
  git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$ORB_DIR"
fi

echo "[+] Building ORB_SLAM3"
cd "$ORB_DIR"
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)

echo "[+] Done. Copy ORB vocabulary to rts_ws/src/rts_orbslam3/params"
