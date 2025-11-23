#!/usr/bin/env bash
set -euo pipefail

# ---------------------------------------------------------------------------
#  ORB-SLAM3 Setup Script for Raspberry Pi 5 + Ubuntu 24.04
#  Fixes all Pangolin, C++11, GCC13, and sigslot issues.
# ---------------------------------------------------------------------------

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TP_DIR="$ROOT_DIR/rts_ws/src/third_party"
ORB_DIR="$TP_DIR/ORB_SLAM3"

echo "[+] Installing dependencies"
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake git curl pkg-config \
  libeigen3-dev libopencv-dev libfmt-dev \
  libglew-dev libgl1-mesa-dev libglfw3-dev libxkbcommon-dev

# ===================================================================
#                         P A N G O L I N
# ===================================================================
# The stock Pangolin repo FAILS on Pi 5 + GCC13 due to sigslot issues.
# Use the ARM64-stable v0.6 branch from cggos/pangolin instead.

echo "[+] Ensuring ARM64-safe Pangolin"
PANG_DIR="$TP_DIR/Pangolin"
mkdir -p "$TP_DIR"

if [ ! -d "$PANG_DIR" ]; then
  echo "[+] Cloning Pangolin (cggos fork)"
  git clone https://github.com/cggos/pangolin.git "$PANG_DIR"
  pushd "$PANG_DIR" >/dev/null
  git checkout v0.6
  popd >/dev/null
fi

echo "[+] Building Pangolin"
cmake -S "$PANG_DIR" -B "$PANG_DIR/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$PANG_DIR/build" -- -j"$(nproc)"
sudo cmake --install "$PANG_DIR/build"

# ===================================================================
#                       O R B   S L A M   3
# ===================================================================
# The original ORB_SLAM3 build.sh forces C++11 → broken on GCC13.
# Replace with a modern CMake build using C++17.

if [ ! -d "$ORB_DIR" ]; then
  echo "[+] Cloning ORB_SLAM3 (UZ-SLAMLab fork)"
  git clone --recursive https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$ORB_DIR"
fi

echo "[+] Configuring ORB_SLAM3 with C++17"
cmake -S "$ORB_DIR" -B "$ORB_DIR/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_STANDARD=17

echo "[+] Building ORB_SLAM3"
cmake --build "$ORB_DIR/build" -- -j"$(nproc)"

# ===================================================================
#                         O R B V O C
# ===================================================================

echo "[+] Ensuring ORB vocabulary present"
if [ ! -f "$ROOT_DIR/rts_ws/src/rts_orbslam3/params/ORBvoc.txt" ]; then
  bash "$ROOT_DIR/scripts/fetch_orbvoc.sh"
fi

echo "[✓] ORB_SLAM3 setup complete for Raspberry Pi 5"
