#!/usr/bin/env bash
set -euo pipefail
ROS_DISTRO="humble"
REPO_URL="https://github.com/aleksepulveda/Racing-the-Sun-Autonomously.git"
REPO_BRANCH="rtsa_cluster"
LAUNCH_PATH="/home/$USER/rts_ws/launch/database.launch.sh"

bash "$(dirname "$0")/common_setup.sh"

if [ ! -d ~/Racing-the-Sun-Autonomously ]; then
  git clone -b "$REPO_BRANCH" "$REPO_URL" ~/Racing-the-Sun-Autonomously
fi
mkdir -p ~/rts_ws
rsync -a --delete ~/Racing-the-Sun-Autonomously/rts_ws/ ~/rts_ws/ || true

bash -lc '# Ensure rtsa_cam exists (raw sensor_msgs/Image)
set -e
if [ ! -d ~/rts_ws/src/rtsa_cam ]; then
  echo "[rtsa_cam] Creating package"
  source /opt/ros/humble/setup.bash
  ros2 pkg create --build-type ament_python rtsa_cam
  mkdir -p rtsa_cam/rtsa_cam
  cat > rtsa_cam/rtsa_cam/cam_node.py <<'PY'
import rclpy, cv2 as cv
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from picamera2 import Picamera2

class CamNode(Node):
    def __init__(self):
        super().__init__('cam_node')
        self.declare_parameter('camera_name', 'cam1')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 10)
        name = self.get_parameter('camera_name').value
        self.pub = self.create_publisher(Image, f'/RTSA_PiCluster_Setup.txt/image', 10)
        self.bridge = CvBridge()
        self.picam = Picamera2()
        w = int(self.get_parameter('width').value)
        h = int(self.get_parameter('height').value)
        self.picam.configure(self.picam.create_preview_configuration(main={'format':'RGB888','size':(w,h)}))
        self.picam.start()
        fps = max(1, int(self.get_parameter('fps').value))
        self.timer = self.create_timer(1.0/float(fps), self.capture)

    def capture(self):
        frame = self.picam.capture_array()  # RGB
        img = cv.cvtColor(frame, cv.COLOR_RGB2BGR)  # cv_bridge expects BGR
        msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        self.pub.publish(msg)

def main():
    rclpy.init()
    n=CamNode()
    try:
        rclpy.spin(n)
    finally:
        n.destroy_node(); rclpy.shutdown()

if __name__=='__main__':
    main()
PY
  cat > rtsa_cam/setup.py <<'PY'
from setuptools import setup
package_name = 'rtsa_cam'
setup(
  name=package_name,
  version='0.0.1',
  packages=[package_name],
  install_requires=['setuptools'],
  entry_points={'console_scripts': ['cam_node=rtsa_cam.cam_node:main']},
)
PY
  cat > rtsa_cam/package.xml <<'XML'
<package format="3">
  <name>rtsa_cam</name><version>0.0.1</version>
  <description>RTSA raw Image camera publisher</description>
  <maintainer email="rtsa@example.com">RTSA</maintainer>
  <license>BSD-3-Clause</license>
  <exec_depend>rclpy</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>cv_bridge</exec_depend>
</package>
XML
  mv rtsa_cam ~/rts_ws/src/
fi
'
bash -lc '# Ensure rtsa_db_sink exists
set -e
if [ ! -d ~/rts_ws/src/rtsa_db_sink ]; then
  echo "[rtsa_db_sink] Creating package"
  source /opt/ros/humble/setup.bash
  ros2 pkg create --build-type ament_python rtsa_db_sink
  mkdir -p rtsa_db_sink/rtsa_db_sink
  cat > rtsa_db_sink/rtsa_db_sink/sink_node.py <<'PY'
import rclpy, os, time
from rclpy.node import Node
from std_msgs.msg import String

LOG_DIR = os.path.expanduser('~/rts_ws/var')
os.makedirs(LOG_DIR, exist_ok=True)
LOG_FILE = os.path.join(LOG_DIR, 'drive_cmd.log')

class Sink(Node):
    def __init__(self):
        super().__init__('db_sink')
        self.create_subscription(String, '/drive_cmd', self.cb, 10)

    def cb(self, msg: String):
        with open(LOG_FILE, 'a') as f:
            f.write(f"{time.time()},{msg.data}\n")

def main():
    rclpy.init(); n=Sink(); rclpy.spin(n); n.destroy_node(); rclpy.shutdown()
PY
  cat > rtsa_db_sink/setup.py <<'PY'
from setuptools import setup
package_name='rtsa_db_sink'
setup(
  name=package_name, version='0.0.1', packages=[package_name],
  install_requires=['setuptools'],
  entry_points={'console_scripts':['sink_node=rtsa_db_sink.sink_node:main']},
)
PY
  cat > rtsa_db_sink/package.xml <<'XML'
<package format="3">
  <name>rtsa_db_sink</name><version>0.0.1</version>
  <description>Minimal logger for /drive_cmd</description>
  <maintainer email="rtsa@example.com">RTSA</maintainer>
  <license>BSD-3-Clause</license>
  <exec_depend>rclpy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
</package>
XML
  mv rtsa_db_sink ~/rts_ws/src/
fi
'

source /opt/ros/humble/setup.bash
cd ~/rts_ws
rosdep install -i --from-path src -y || true
colcon build --symlink-install || true

mkdir -p ~/rts_ws/launch
tee "$LAUNCH_PATH" >/dev/null <<'SH'
#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source ~/rts_ws/install/setup.bash
ros2 run rtsa_cam cam_node --ros-args -p camera_name:=cam3 -p width:=640 -p height:=480 -p fps:=10 &
ros2 run rtsa_db_sink sink_node &
wait -n
SH
chmod +x "$LAUNCH_PATH"

echo "$LAUNCH_PATH" | sudo tee /etc/rtsa/launch_script >/dev/null
echo "[Database] Ready. Send 'rtsa_start' to UDP 5006."
