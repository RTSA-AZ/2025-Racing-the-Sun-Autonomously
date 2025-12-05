#!/usr/bin/env bash
set -euo pipefail

# What: Setup ORB_SLAM3 under Ubuntu/WSL for this workspace; build Pangolin if the deb is missing; build ORB_SLAM3; fetch ORBvoc if needed.
# Why: Keep heavy artifacts out of Git; make setup reproducible on fresh machines.

# Resolve repo root deterministically even when invoked via symlinks.
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TP_DIR="$ROOT_DIR/rts_ws/src/third_party"
ORB_DIR="$TP_DIR/ORB_SLAM3"

echo "[+] Installing base dependencies (requires sudo)"
sudo apt-get update
sudo apt-get install -y build-essential cmake git curl pkg-config
sudo apt-get install -y libeigen3-dev libopencv-dev libfmt-dev
sudo apt-get install -y libglew-dev libgl1-mesa-dev libglfw3-dev libxkbcommon-dev

# Try libpangolin-dev; if unavailable, build Pangolin from source.
if ! dpkg -s libpangolin-dev >/dev/null 2>&1; then
  echo "[+] Attempting to install libpangolin-dev"
  if ! sudo apt-get install -y libpangolin-dev; then
    echo "[!] libpangolin-dev not found; building Pangolin from source"
    PANG_DIR="$TP_DIR/Pangolin"
    mkdir -p "$TP_DIR"
    if [ ! -d "$PANG_DIR" ]; then
      git clone --depth=1 https://github.com/stevenlovegrove/Pangolin.git "$PANG_DIR"
    fi
    cmake -S "$PANG_DIR" -B "$PANG_DIR/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$PANG_DIR/build" -- -j"$(nproc)"
    sudo cmake --install "$PANG_DIR/build"
  fi
fi

mkdir -p "$TP_DIR"

if [ ! -d "$ORB_DIR" ]; then
  echo "[+] Cloning ORB_SLAM3"
  git clone --recursive https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$ORB_DIR"
fi

echo "[+] Building ORB_SLAM3 (this compiles Thirdparty, too)"
pushd "$ORB_DIR" >/dev/null
# Prefer upstream build script because it wires up Thirdparty correctly.
chmod +x build.sh
./build.sh
popd >/dev/null

echo "[+] Ensuring ORB vocabulary present"
if [ ! -f "$ROOT_DIR/rts_ws/src/rts_orbslam3/params/ORBvoc.txt" ]; then
  bash "$ROOT_DIR/scripts/fetch_orbvoc.sh"
fi

echo "[✓] Setup complete"
