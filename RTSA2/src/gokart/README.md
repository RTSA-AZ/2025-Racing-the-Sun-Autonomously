# gokart: ROS 2 package for the autonomous go-kart (YOLO26s-sem version)

Jetson Orin Nano, JetPack 7.2, Ubuntu 24.04, ROS 2 Jazzy.

## What is inside

| Node | Python | Listens to | Publishes |
|---|---|---|---|
| `camera_node` | system | IMX477 CSI camera | `camera/image_raw` (sensor_msgs/Image, bgr8, 640x640, 30 Hz) |
| rplidar driver (`rplidar_ros`) | system | `/dev/ttyUSB0` | `/scan` |
| `lidar_obstacle_node` | system | `/scan` | `/lidar_avoid` (Int32MultiArray `[mode, value]`), `/lidar_offset`, `/lidar_debug` |
| `yolop_node` | AI venv (`~/yolo-env`) | `camera/image_raw`, `/lidar_avoid` | `kart/steering_cmd` (std_msgs/Float32), `yolop/inference_result`, `yolop/debug` |

`kart/steering_cmd`: -400..400, positive = right, 400 = 60 deg wheel, 9999 = stop.
`yolop_node` also writes `<steering_cmd>` to the Arduino Uno on `/dev/ttyACM*` at 115200 baud
and reconnects by itself when the Arduino is replugged.

The camera is a CSI camera read through `nvarguscamerasrc` (sensor mode 1, 1920x1080 at 60 fps,
centre 1080x1080 cut out and shrunk to 640x640). It is not read from `/dev/video*`.

## Install

1. Copy the engine: `mkdir -p ~/ros2_ws/models && cp yolo26s-sem.engine ~/ros2_ws/models/`
2. Unzip this package anywhere and run (venv NOT active): `bash gokart/scripts/install.sh`
   It copies the package to `~/ros2_ws/src/gokart`, builds it with the system Python and prints
   an `[ OK ]` / `[FAIL]` line for everything the kart needs.
3. Fix every `[FAIL]` line and run the script again.

## Test in this order

1. Camera hardware: `gst-launch-1.0 nvarguscamerasrc sensor-id=0 num-buffers=60 ! fakesink`
   If it fails after a reflash, the IMX477 is probably not selected:
   `sudo /opt/nvidia/jetson-io/jetson-io.py` -> Configure CSI connector -> IMX477, then reboot.
2. Engine: `~/yolo-env/bin/python ~/ros2_ws/src/gokart/tools/inspect_engine.py ~/ros2_ws/models/yolo26s-sem.engine picture.jpg`
   Look at the input size (best: 640x640), the engine time and `inspect_overlay.png`.
3. Lidar only: `~/ros2_ws/src/gokart/scripts/kart_start.sh camera:=false ai:=false`
   then in a second terminal `ros2 topic echo /lidar_debug`
4. Camera + AI, wheels off the ground: `~/ros2_ws/src/gokart/scripts/kart_start.sh lidar:=false`
   Watch `yolop/inference_result` in rqt and `ros2 topic echo kart/steering_cmd`.
5. Everything: `~/ros2_ws/src/gokart/scripts/kart_start.sh`

## Starting the AI node by hand (two ways)

`ros2 run gokart yolop_node` does NOT work: it uses the system Python, which has no torch.

    # way 1: the launch file (uses ~/yolo-env/bin/python for this node only)
    ros2 launch gokart kart.launch.py

    # way 2: directly
    source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
    ~/yolo-env/bin/python -m gokart.yolop_node

Do not activate the venv in `.bashrc`, and do not run `colcon build` with the venv active.

## Start at boot (optional, only after everything works by hand)

    bash ~/ros2_ws/src/gokart/scripts/install_autostart.sh          # on
    bash ~/ros2_ws/src/gokart/scripts/install_autostart.sh remove   # off

## Launch options

`camera:=false`, `lidar:=false`, `ai:=false`, `lidar_port:=/dev/ttyUSB1`,
`engine:=/path/to.engine`, `venv_python:=/path/to/python`

## Tuning (top of `gokart/yolop_node.py`)

`ROAD_CLASS_NAMES`, `OBSTACLE_CLASS_NAMES`, `CORR_HALF_TOP`, `CORR_HALF_BOTTOM`,
`OBS_MIN_CMD`, `OBS_MAX_CMD`, `KP`, `K_IMBALANCE`. The package is built with
`--symlink-install`, so an edit takes effect on the next start without rebuilding.
