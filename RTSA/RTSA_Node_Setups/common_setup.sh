#!/usr/bin/env bash
# ==============================================================
# RTSA Raspberry Pi Setup Script
# Ubuntu 24.04 + ROS 2 Jazzy (Pi 5 Cluster)
# ==============================================================
set -euo pipefail

# --- Configuration ------------------------------------------------------------
ROS_DISTRO=jazzy
DOMAIN_ID=42
WORKSPACE=/home/rtsa/Racing-the-Sun-Autonomously/RTSA/rts_ws
REPO_SSH_URL="git@github.com:aleksepulveda/Racing-the-Sun-Autonomously.git"
BRANCH="rtsa_cluster"

BOOST_VER=1_83_0
BOOST_TGZ=boost_${BOOST_VER}.tar.gz
BOOST_URL="https://archives.boost.io/release/1.83.0/source/${BOOST_TGZ}"
LIBCAMERA_DIR=/home/rtsa/libcamera
LIBCAMERA_APPS_DIR=/home/rtsa/libcamera-apps

echo "[RTSA] Starting setup for Ubuntu 24.04 + ROS 2 Jazzy"

# --- Base Packages ------------------------------------------------------------
sudo apt update && sudo apt upgrade -y
sudo apt install -y \
  curl gnupg2 lsb-release ca-certificates \
  build-essential cmake pkg-config ninja-build meson \
  git git-lfs unzip tar rsync net-tools chrony \
  python3 python3-pip python3-venv python3-dev \
  python3-yaml python3-pybind11 \
  libgnutls28-dev libjpeg-dev libtiff5-dev libpng-dev libdrm-dev \
  libevent-dev libyaml-dev libexif-dev libepoxy-dev \
  v4l-utils ffmpeg openssh-client netcat-openbsd

# Install ROS utilities via pip (Noble workaround)
sudo pip install --break-system-packages \
  colcon-common-extensions vcstool rosdep ply jinja2 pyyaml

# --- ROS 2 Jazzy Installation -------------------------------------------------
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
fi

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu noble main" | \
sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-${ROS_DISTRO}-ros-base ros-${ROS_DISTRO}-rmw-cyclonedds-cpp

sudo rosdep init || true
rosdep update
sudo rosdep fix-permissions || true

# --- CycloneDDS Configuration -------------------------------------------------
sudo mkdir -p /etc/cyclonedds
sudo tee /etc/cyclonedds/config.xml > /dev/null <<'EOF'
<CycloneDDS>
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="eth0"/>
      </Interfaces>
      <AllowMulticast>true</AllowMulticast>
      <DontRoute>false</DontRoute>
    </General>
    <Tracing>
      <Verbosity>warning</Verbosity>
    </Tracing>
  </Domain>
</CycloneDDS>
EOF

# --- GitHub SSH Key -----------------------------------------------------------
if [ ! -f ~/.ssh/id_ed25519 ]; then
  ssh-keygen -t ed25519 -C "rtsa@$(hostname)" -N "" -f ~/.ssh/id_ed25519
  echo
  echo "Add this key to GitHub under SSH keys:"
  cat ~/.ssh/id_ed25519.pub
  echo
  read -p "Press Enter after adding the key to GitHub..."
fi
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519

# --- Persistent Environment ---------------------------------------------------
if ! grep -q "ROS 2 Jazzy environment (RTSA)" ~/.bashrc; then
cat <<'EOF' >> ~/.bashrc

# ==== ROS 2 Jazzy environment (RTSA) ====
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds/config.xml

# Picamera2 / libcamera paths
export PYTHONPATH=/usr/local/lib/python3/dist-packages:$PYTHONPATH
export LD_LIBRARY_PATH=/usr/local/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH
export LIBCAMERA_DATA_PATH=/usr/local/share/libcamera
export LIBCAMERA_IPA_CONFIG_PATH=/usr/local/share/libcamera/ipa
export PATH=$PATH:/home/rtsa/libcamera/build/src/apps/cam:/home/rtsa/libcamera-apps/build/src

# Source canonical workspace
if [ -f /home/rtsa/Racing-the-Sun-Autonomously/RTSA/rts_ws/install/setup.bash ]; then
  source /home/rtsa/Racing-the-Sun-Autonomously/RTSA/rts_ws/install/setup.bash
fi
# ========================================
EOF
fi

# --- Workspace Setup ----------------------------------------------------------
echo "[RTSA] Setting up ROS 2 workspace at ${WORKSPACE}"
mkdir -p "${WORKSPACE}/src"
cd "${WORKSPACE}/src"

# --- Clone main repository ----------------------------------------------------
if [ ! -d "${WORKSPACE}/src/Racing-the-Sun-Autonomously" ]; then
  echo "[RTSA] Cloning RTSA repository..."
  git clone -b "${BRANCH}" "${REPO_SSH_URL}" Racing-the-Sun-Autonomously
else
  echo "[RTSA] Repository exists; pulling latest changes..."
  (cd Racing-the-Sun-Autonomously && git pull)
fi

# --- Clone dependencies -------------------------------------------------------
if [ ! -d vision_opencv ]; then
  echo "[RTSA] Cloning vision_opencv (cv_bridge)..."
  git clone -b rolling https://github.com/ros-perception/vision_opencv.git
fi

# --- Clean potential conflicting CMakeLists.txt files -------------------------
echo "[RTSA] Removing stray CMakeLists.txt that confuse colcon..."
find "${WORKSPACE}/src" -maxdepth 2 -name 'CMakeLists.txt' -type f -delete || true

# --- Ensure Python package: rtsa_camera_publisher -----------------------------
PKG_PATH="${WORKSPACE}/src/rtsa_camera_publisher"
mkdir -p "${PKG_PATH}/rtsa_camera_publisher" "${PKG_PATH}/resource"

echo "[RTSA] Creating ament_python package structure for rtsa_camera_publisher..."

# package.xml
cat > "${PKG_PATH}/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>rtsa_camera_publisher</name>
  <version>0.1.0</version>
  <description>RTSA camera publisher (Python)</description>
  <maintainer email="rtsa@localhost">RTSA</maintainer>
  <license>MIT</license>

  <buildtool_depend>ament_python</buildtool_depend>
  <exec_depend>rclpy</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>builtin_interfaces</exec_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
XML

# setup.py
cat > "${PKG_PATH}/setup.py" <<'PYSETUP'
from setuptools import setup

package_name = 'rtsa_camera_publisher'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RTSA',
    maintainer_email='rtsa@localhost',
    description='RTSA camera publisher node (Python)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'record_and_publish_node = rtsa_camera_publisher.record_and_publish_node:main',
        ],
    },
)
PYSETUP

# setup.cfg
cat > "${PKG_PATH}/setup.cfg" <<'CFG'
[develop]
script_dir=$base/lib/rtsa_camera_publisher
[install]
install_scripts=$base/lib/rtsa_camera_publisher
CFG

# --- Build Workspace ----------------------------------------------------------
cd "${WORKSPACE}"
set +u
source /opt/ros/${ROS_DISTRO}/setup.bash
set -u

echo "[RTSA] Installing dependencies with rosdep..."
rosdep install --from-paths src --ignore-src -r -y --rosdistro ${ROS_DISTRO} || true

echo "[RTSA] Cleaning previous build directories..."
rm -rf "${WORKSPACE}/build" "${WORKSPACE}/install" "${WORKSPACE}/log"

echo "[RTSA] Verifying colcon workspace context..."
cd "${WORKSPACE}"
if [ ! -f "${WORKSPACE}/src/rtsa_camera_publisher/setup.py" ]; then
  echo "[RTSA] ERROR: rtsa_camera_publisher setup.py missing!"
  exit 1
fi

# ensure no stray CMake metadata from other repos
find "${WORKSPACE}/src" -maxdepth 3 -name 'CMakeLists.txt' -not -path "${WORKSPACE}/src/rtsa_camera_publisher/*" -delete

echo "[RTSA] Building workspace (Python only)..."
colcon build --base-paths "${WORKSPACE}/src/rtsa_camera_publisher" --symlink-install

set +u
source "${WORKSPACE}/install/setup.bash"
set -u
echo "[RTSA] Workspace built successfully."


# --- Boost 1.83.0 -------------------------------------------------------------
cd /home/rtsa
if [ ! -d "boost_${BOOST_VER}" ]; then
  curl -L -o "${BOOST_TGZ}" "${BOOST_URL}"
  tar xf "${BOOST_TGZ}"
fi
cd "boost_${BOOST_VER}"
if [ ! -f b2 ]; then
  ./bootstrap.sh --prefix=/usr/local
fi
sudo ./b2 -j"$(nproc)" install
echo "/usr/local/lib" | sudo tee /etc/ld.so.conf.d/boost-local.conf >/dev/null
sudo ldconfig


# --- libcamera + libcamera-apps ----------------------------------------------
# Build from Raspberry Pi's fork so Pi5 PiSP pipeline plugin is installed.
RPI_PIPELINE="rpi/pisp"
echo "[RTSA] Building libcamera (Pi fork) with pipeline: ${RPI_PIPELINE}"

# Ensure required dependencies (Ubuntu 24.04 package names)
sudo apt install -y \
  libdrm-dev libexif-dev libevent-dev libyaml-dev libudev-dev \
  python3-pybind11 python3-yaml python3-dev \
  meson ninja-build build-essential pkg-config

# --- libcamera (Raspberry Pi fork) -------------------------------------------
if [ -d "${LIBCAMERA_DIR}" ]; then
  echo "[RTSA] Archiving existing libcamera to ${LIBCAMERA_DIR}-old-$(date +%s)"
  sudo mv "${LIBCAMERA_DIR}" "${LIBCAMERA_DIR}-old-$(date +%s)"
fi

git clone https://github.com/raspberrypi/libcamera.git -b main "${LIBCAMERA_DIR}"
cd "${LIBCAMERA_DIR}"
git submodule update --init --recursive

rm -rf build
meson setup build \
  --prefix=/usr/local \
  -Dpycamera=enabled \
  -Dv4l2=enabled \
  -Dpipelines=rpi/pisp,uvcvideo \
  -Dcam=enabled \
  --buildtype=release

ninja -C build
sudo ninja -C build install
sudo ldconfig

echo "[RTSA] Installed pipeline plugins (expect PiSP):"
ls -l /usr/local/lib/aarch64-linux-gnu/libcamera/pipeline || true

# --- libcamera-apps ----------------------------------------------------------
if [ ! -d "${LIBCAMERA_APPS_DIR}" ]; then
  git clone https://github.com/raspberrypi/libcamera-apps.git "${LIBCAMERA_APPS_DIR}"
fi
cd "${LIBCAMERA_APPS_DIR}"
rm -rf build
meson setup build --prefix=/usr/local --buildtype=release
ninja -C build
sudo ninja -C build install
sudo ldconfig

echo "[RTSA] ✅ libcamera + libcamera-apps successfully built from Raspberry Pi fork."

# --- Raspberry Pi tuning data (for IMX477, IMX708, etc.) --------------------
echo "[RTSA] Installing Raspberry Pi camera tuning files..."
sudo mkdir -p /usr/local/share/libcamera/ipa/rpi/pisp
sudo rsync -av /home/rtsa/libcamera/src/ipa/rpi/pisp/ /usr/local/share/libcamera/ipa/rpi/pisp/ --exclude='*.o' --exclude='CMakeFiles'
sudo ldconfig

# --- Pi 5 IMX477 Camera Fixes (libcamera not detecting) ----------------------
echo "[RTSA] Applying Pi5 IMX477 camera fixes..."

CONF="/boot/firmware/config.txt"
sudo sed -i -E '/^dtoverlay=(imx219|imx708|ov5647).*$/d' "$CONF"
sudo sed -i -E '/^dtoverlay=imx477.*$/d' "$CONF"
sudo tee -a "$CONF" >/dev/null <<'EOF'
# --- RTSA Camera (IMX477 on Pi 5) ---
dtoverlay=imx477,cam0
camera_auto_detect=0
start_x=1
gpu_mem=256
# -------------------------------------
EOF

echo "[RTSA] Ensuring PiSP pipeline configuration..."
sudo mkdir -p /usr/local/share/libcamera/pipeline
sudo tee /usr/local/share/libcamera/pipeline/pipeline_handler_rpi_pisp.conf > /dev/null <<'EOF'
{
    "pipeline_handler": "rpi/pisp",
    "media_device": "rp1-cfe"
}
EOF

echo "[RTSA] Copying sensor tuning and IPA data..."
sudo mkdir -p /usr/local/share/libcamera/ipa/rpi/pisp
sudo rsync -a ${LIBCAMERA_DIR}/src/ipa/rpi/pisp/ /usr/local/share/libcamera/ipa/rpi/pisp/ --exclude='*.o' --exclude='CMakeFiles'

echo "[RTSA] Adjusting permissions for camera devices..."
sudo usermod -aG video rtsa
sudo chmod 660 /dev/video* || true
sudo chown root:video /dev/video* || true

echo "[RTSA] Listing /dev/video* nodes:"
ls -l /dev/video* || true

echo "[RTSA] Camera overlay and pipeline installed — reboot required for detection."
# -------------------------------------------------------------------------------


# --- Picamera2 (Ubuntu 24.04 on Pi 5) ----------------------------------------
echo "[RTSA] Installing Picamera2 (from source) and Python deps..."

# Install runtime & build dependencies
sudo apt install -y \
    python3-opencv python3-pil python3-numpy python3-pyqt5 \
    libjpeg-dev libtiff5-dev libpng-dev linux-libc-dev libcap-dev pkg-config libarchive13

# Install Python deps required for building videodev2.py & helpers
sudo pip install --break-system-packages ctypeslib2 simplejpeg

# Ensure Python can see libcamera bindings built into /usr/local
if ! grep -q "LIBCAMERA paths" ~/.bashrc; then
  cat <<'EOF' >> ~/.bashrc

# LIBCAMERA paths (for Picamera2 import)
export PYTHONPATH=/usr/local/lib/python3/dist-packages:$PYTHONPATH
export LD_LIBRARY_PATH=/usr/local/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH
EOF
fi
export PYTHONPATH=/usr/local/lib/python3/dist-packages:$PYTHONPATH
export LD_LIBRARY_PATH=/usr/local/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH

# Clone or update Picamera2 repository
PICAM2_DIR=/home/rtsa/picamera2
if [ ! -d "${PICAM2_DIR}" ]; then
  git clone https://github.com/raspberrypi/picamera2.git "${PICAM2_DIR}"
else
  cd "${PICAM2_DIR}" && git pull --ff-only
fi
cd "${PICAM2_DIR}"

# Clean and reinstall Picamera2 (force videodev2 generation)
echo "[RTSA] Building Picamera2..."
sudo chown -R rtsa:video "${PICAM2_DIR}" || true
sudo rm -rf "${PICAM2_DIR}/build" "${PICAM2_DIR}/picamera2.egg-info" 2>/dev/null || true
git clean -fdx

# Option 1 (recommended): full install with python-prctl support
sudo pip install --break-system-packages .

# Option 2 (if python-prctl causes issues): skip capability-dropping features
# export PICAMERA2_NO_PRCTL=1
# sudo pip install --break-system-packages .

# Verify successful install and imports (headless-safe)
python3 - <<'PYCHK'
import sys, types
# --- temporary fake modules so import works headless ---
class _FakePixelFormat:
    RGB888=0x1; BGR888=0x2; XRGB8888=0x3; XBGR8888=0x4; ARGB8888=0x5; ABGR8888=0x6; YUV420=0x7; YVU420=0x8
class _FakeKmsModule(types.SimpleNamespace):
    PixelFormat=_FakePixelFormat
    def __init__(self): super().__init__(); self.Connector=object; self.Plane=object; self.Crtc=object
if "kms" not in sys.modules: sys.modules["kms"]=_FakeKmsModule()
if "pykms" not in sys.modules: sys.modules["pykms"]=_FakeKmsModule()
# -------------------------------------------------------
try:
    import videodev2
    from picamera2 import Picamera2
    from libcamera import controls
    print("[RTSA] ✅ Picamera2 + videodev2 + libcamera import OK (headless mode)")
except Exception as e:
    print("[RTSA] ❌ Picamera2 import failed:", e)
    sys.exit(1)
PYCHK


# --- Enable IMX477 on Raspberry Pi 5 (Ubuntu 24.04) --------------------------
CONF="/boot/firmware/config.txt"
echo "[RTSA] Enabling IMX477 camera overlay in ${CONF} (Pi 5)..."
# Backup once
sudo cp -n "${CONF}" "${CONF}.bak.$(date +%Y%m%d%H%M%S)" || true
# Remove any conflicting camera lines
sudo sed -i -E '/^dtoverlay=(imx219|imx708|ov5647).*$/d' "${CONF}"
sudo sed -i -E '/^dtoverlay=imx477.*$/d' "${CONF}"
sudo sed -i -E '/^dtoverlay=vc4-kms-v3d.*$/d' "${CONF}"
sudo sed -i -E '/^camera_auto_detect=.*$/d' "${CONF}"
sudo sed -i -E '/^start_x=.*$/d' "${CONF}"
sudo sed -i -E '/^gpu_mem=.*$/d' "${CONF}"
# Append RTSA camera block (idempotent after sed)
sudo tee -a "${CONF}" >/dev/null <<'EOF'
# --- RTSA Camera (IMX477 on Pi 5) ---
dtoverlay=vc4-kms-v3d
dtoverlay=imx477,cam0
camera_auto_detect=0
start_x=1
gpu_mem=128
# -------------------------------------
EOF

# Ensure user has permission to video devices
if ! id -nG rtsa | grep -qw video; then
  echo "[RTSA] Adding user 'rtsa' to 'video' group..."
  sudo usermod -aG video rtsa
fi


# --- RTSA Scripts & Services --------------------------------------------------
sudo tee /home/rtsa/run_camera.sh > /dev/null <<'BASH'
#!/bin/bash
echo "[RTSA] Waiting for camera to initialize..."
for i in {1..20}; do
    if cam --list 2>/dev/null | grep -q "imx"; then
        echo "[RTSA] Camera detected after $i s."; break
    fi
    if [ -e /dev/video0 ]; then
        echo "[RTSA] /dev/video0 present after $i s."; break
    fi
    sleep 1
    if [ $i -eq 20 ]; then
        echo "[RTSA] ERROR: Camera not detected after 20 s — aborting."; exit 1
    fi
done

export XDG_RUNTIME_DIR=/run/user/1000
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
ROS_SETUP="/opt/ros/jazzy/setup.bash"
RTSA_WS_SETUP="/home/rtsa/Racing-the-Sun-Autonomously/RTSA/rts_ws/install/setup.bash"

source $ROS_SETUP
source $RTSA_WS_SETUP
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds/config.xml
export PYTHONPATH=/usr/local/lib/python3/dist-packages:$PYTHONPATH
export LD_LIBRARY_PATH=/usr/local/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH
export LIBCAMERA_DATA_PATH=/usr/local/share/libcamera
export LIBCAMERA_IPA_CONFIG_PATH=/usr/local/share/libcamera/ipa
export PATH=$PATH:/home/rtsa/libcamera/build/src/apps/cam:/home/rtsa/libcamera-apps/build/src

echo "[RTSA] Launching rtsa_camera_publisher..."
python3 /home/rtsa/Racing-the-Sun-Autonomously/RTSA/rts_ws/src/rtsa_camera_publisher/rtsa_camera_publisher/record_and_publish_node.py \
  2>&1 | systemd-cat -t rtsa-camera
BASH
sudo chmod +x /home/rtsa/run_camera.sh

sudo tee /usr/local/bin/rtsa_run_listener.py > /dev/null <<'PYEOF'
#!/usr/bin/env python3
import socket, os, time, subprocess, signal

PORT = 5006
START, STOP = "rtsa_start", "rtsa_stop"
RUN_CAMERA_SCRIPT = "/home/rtsa/run_camera.sh"
ROS2_PATH = "/opt/ros/jazzy/bin/ros2"

def call_ros_stop_recording():
    try:
        print("[RTSA] Sending stop_recording service call...", flush=True)
        subprocess.run(
            [ROS2_PATH, "service", "call", "/camera/stop_recording", "std_srvs/srv/Trigger", "{}"],
            capture_output=True, text=True, timeout=5)
    except Exception as e:
        print(f"[RTSA] Failed to call stop_recording: {e}", flush=True)

def camera_pids():
    try:
        result = subprocess.run(["pgrep", "-af", "record_and_publish_node.py"], capture_output=True, text=True)
        return [int(line.split()[0]) for line in result.stdout.splitlines() if "record_and_publish_node.py" in line]
    except Exception:
        return []

def camera_is_running(): return bool(camera_pids())

def start_camera_node():
    if camera_is_running():
        print("[RTSA] Camera already running."); return
    if not os.path.exists("/dev/video0"):
        print("[RTSA] /dev/video0 not found."); return
    print(f"[RTSA] Launching camera node via {RUN_CAMERA_SCRIPT}...")
    subprocess.Popen(["bash", RUN_CAMERA_SCRIPT])

def stop_camera_node():
    print("[RTSA] STOP command received.")
    call_ros_stop_recording(); time.sleep(2)
    for sig in [signal.SIGINT, signal.SIGTERM, signal.SIGKILL]:
        pids = camera_pids()
        if not pids: break
        for pid in pids:
            try: os.kill(pid, sig)
            except ProcessLookupError: pass
        time.sleep(3)
    print("[RTSA] Camera node stopped.")

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT))
    print(f"[RTSA] Listening for run-control on UDP {PORT}...", flush=True)
    while True:
        msg = sock.recvfrom(1024)[0].decode().strip()
        if msg == START: start_camera_node()
        elif msg == STOP: stop_camera_node()
        else: print(f"[RTSA] Unknown UDP command: {msg}", flush=True)

if __name__ == "__main__":
    main()
PYEOF
sudo chmod +x /usr/local/bin/rtsa_run_listener.py

# --- Systemd Units ------------------------------------------------------------
sudo mkdir -p /etc/systemd/system/getty@tty1.service.d
sudo tee /etc/systemd/system/getty@tty1.service.d/override.conf > /dev/null <<'EOF'
[Service]
ExecStart=
ExecStart=-/sbin/agetty --autologin rtsa --noclear %I $TERM
EOF

sudo tee /etc/systemd/system/rtsa-run-listener.service > /dev/null <<'EOF'
[Unit]
Description=RTSA UDP Listener (seat attached)
After=getty@tty1.service
Wants=getty@tty1.service

[Service]
WorkingDirectory=/home/rtsa
User=rtsa
Group=video
TTYPath=/dev/tty1
TTYReset=yes
TTYVHangup=yes
TTYVTDisallocate=yes
Environment="XDG_RUNTIME_DIR=/run/user/1000"
Environment="DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus"
Environment="ROS_DOMAIN_ID=42"
Environment="RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
Environment="CYCLONEDDS_URI=file:///etc/cyclonedds/config.xml"
Environment="PYTHONPATH=/usr/local/lib/python3/dist-packages"
Environment="LD_LIBRARY_PATH=/usr/local/lib/aarch64-linux-gnu"
Environment="LIBCAMERA_DATA_PATH=/usr/local/share/libcamera"
Environment="LIBCAMERA_IPA_CONFIG_PATH=/usr/local/share/libcamera/ipa"
Environment="PATH=/usr/local/bin:/usr/bin:/bin:/home/rtsa/.local/bin:/home/rtsa/libcamera/build/src/apps/cam:/home/rtsa/libcamera-apps/build/src"
ExecStart=/usr/bin/bash -lc '/usr/bin/python3 -u /usr/local/bin/rtsa_run_listener.py'
Restart=always
RestartSec=3
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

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
        print("[RTSA] Shutdown command received.")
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

sudo systemctl daemon-reload
sudo systemctl enable getty@tty1.service rtsa-run-listener.service rtsa-shutdown-listener.service
sudo systemctl restart getty@tty1.service
sudo systemctl restart rtsa-run-listener.service rtsa-shutdown-listener.service

sudo chown -R rtsa:video /home/rtsa

echo
echo "--------------------------------------------------------------"
echo "RTSA setup complete."
echo "ROS 2 Jazzy installed, CycloneDDS configured, and all services active."
echo "Test with:"
echo "  echo -n 'rtsa_start' | nc -u -w1 127.0.0.1 5006"
echo "  echo -n 'rtsa_stop'  | nc -u -w1 127.0.0.1 5006"
echo "--------------------------------------------------------------"
echo "Reboot recommended: sudo reboot"

