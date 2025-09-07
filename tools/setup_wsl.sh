#!/usr/bin/env bash
set -euo pipefail

# Setup ROS 2 Humble and build this workspace inside WSL Ubuntu 22.04.
# Usage (inside WSL):
#   bash tools/setup_wsl.sh

echo "[setup_wsl] Starting setup for ROS 2 Humble on Ubuntu $(. /etc/os-release && echo "$PRETTY_NAME")"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS="$REPO_DIR/rts_ws"

# Basic sanity checks
if ! grep -qi wsl /proc/version 2>/dev/null; then
  echo "[setup_wsl] Warning: This doesn't look like WSL. Continuing anyway."
fi

if [[ "$(. /etc/os-release && echo "$VERSION_CODENAME")" != "jammy" ]]; then
  echo "[setup_wsl] Warning: Recommended on Ubuntu 22.04 (jammy). Detected: $(. /etc/os-release && echo "$VERSION_CODENAME")"
fi

export DEBIAN_FRONTEND=noninteractive

# Many networks/VPNs break IPv6 for apt; force IPv4 to avoid timeouts
echo 'Acquire::ForceIPv4 "true";' | sudo tee /etc/apt/apt.conf.d/99force-ipv4 >/dev/null

echo "[setup_wsl] Installing base packages and enabling 'universe'..."
sudo apt-get update -y
sudo apt-get install -y --no-install-recommends \
  locales ca-certificates curl gnupg lsb-release software-properties-common
sudo add-apt-repository -y universe || true

echo "[setup_wsl] Configuring locales..."
sudo locale-gen en_US en_US.UTF-8 || true
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 || true

ROS_LIST_FILE="/etc/apt/sources.list.d/ros2.list"
if [[ ! -f "$ROS_LIST_FILE" ]]; then
  echo "[setup_wsl] Adding ROS 2 apt repository..."
  sudo mkdir -p /etc/apt/keyrings
  curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | \
    sudo tee /etc/apt/keyrings/ros-archive-keyring.gpg >/dev/null
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
    sudo tee "$ROS_LIST_FILE" >/dev/null
fi

echo "[setup_wsl] Installing ROS 2 Humble and required packages..."
sudo apt-get update -y
sudo apt-get install -y --no-install-recommends \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-opencv \
  ros-humble-cv-bridge \
  ros-humble-vision-opencv \
  ros-humble-image-transport \
  ros-humble-sensor-msgs \
  ros-humble-nav-msgs \
  python3-rosdep \
  v4l-utils

echo "[setup_wsl] Ensuring pip and Python deps..."
python3 -m ensurepip --upgrade || sudo apt-get install -y python3-pip
python3 -m pip install --user -U pip
python3 -m pip install --user numpy matplotlib pyyaml

echo "[setup_wsl] Initializing rosdep (safe to ignore if already initialized)..."
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init || true
fi
rosdep update || true

echo "[setup_wsl] Building workspace at $WS ..."
mkdir -p "$WS/src"
source /opt/ros/humble/setup.bash
rosdep install --from-paths "$WS/src" -y --ignore-src || true
(cd "$WS" && colcon build --merge-install --symlink-install)

echo "[setup_wsl] Updating ~/.bashrc ..."
grep -qxF 'source /opt/ros/humble/setup.bash' "$HOME/.bashrc" || \
  echo 'source /opt/ros/humble/setup.bash' >> "$HOME/.bashrc"
grep -qxF "source $WS/install/setup.bash" "$HOME/.bashrc" || \
  echo "source $WS/install/setup.bash" >> "$HOME/.bashrc"

echo "[setup_wsl] Adding user to 'video' group (re-login required to take effect)..."
if ! id -nG "$USER" | grep -qw video; then
  sudo usermod -aG video "$USER" || true
fi

cat <<EOF

[setup_wsl] Done!

Next steps:
  1) On Windows (Admin PowerShell): ensure usbipd is installed
       winget install --source winget usbipd
     Then attach each camera to WSL:
       usbipd list
       usbipd wsl attach --busid <BUSID>
  2) Back in WSL, verify cameras:
       ls /dev/video*
  3) Run the stack:
       bash "$REPO_DIR/tools/run_stack.sh"

Note: If this is your first time being added to the 'video' group, log out of WSL and back in.
EOF
