# RTS Autonomy Setup Instructions

This document walks through the entire installation and bring-up process from a clean Raspberry Pi (or Ubuntu/WSL) machine. Follow each step exactly. Repeat the process on every Pi (A, B, C). Stop immediately if a command fails and report the error.

---

## 0. Prerequisites (per Pi)
1. **Log in** (keyboard/monitor or SSH):  
   `ssh rtsa@rpi5-nodeX` (replace `X` with 1/2/3).
2. **Verify network access**:  
   `ping -c 3 google.com`. Fix networking if this fails.
3. **ROS 2**: Ensure the Pi already has ROS 2 Humble (or your distro). If not, install it following the official instructions before continuing.

---

## 1. Clone the repository
```bash
mkdir -p ~/rts_dev
cd ~/rts_dev

# Optional: keep a backup of an old copy
rm -rf Racing-the-Sun-Autonomously.old
mv Racing-the-Sun-Autonomously Racing-the-Sun-Autonomously.old 2>/dev/null || true

# Clone the latest repo
git clone https://github.com/aleksepulveda/Racing-the-Sun-Autonomously/tree/video-path-stack-clean
cd Racing-the-Sun-Autonomously
git checkout main
git pull
```

---

## 2. Run the ORB-SLAM setup script
This installs Pangolin/ORB_SLAM3 dependencies and fetches the 140 MB vocabulary file.
```bash
cd ~/rts_dev/Racing-the-Sun-Autonomously
chmod +x scripts/setup_orbslam3_ubuntu.sh
./scripts/setup_orbslam3_ubuntu.sh
```
The script:
- Installs build dependencies (cmake, OpenCV, Eigen, Pangolin, etc.).
- Clones ORB_SLAM3 to `rts_ws/src/third_party/ORB_SLAM3` (if missing).
- Builds ORB_SLAM3 using the upstream `build.sh`.
- Calls `scripts/fetch_orbvoc.sh`, which downloads `ORBvoc.txt` into `rts_ws/src/rts_orbslam3/params/ORBvoc.txt`.

If a command fails (apt errors, network issues), fix it and rerun the script.

---

## 3. Install ROS package dependencies
```bash
cd ~/rts_dev/Racing-the-Sun-Autonomously
rosdep install --from-paths rts_ws/src --ignore-src -r -y
```
If `rosdep` complains about initialization, run:
```bash
sudo rosdep init 2>/dev/null || true
rosdep update
```
Then rerun the install command.

---

## 4. Build the workspace
1. Source the base ROS environment:
   ```bash
   source /opt/ros/humble/setup.bash
   ```
2. Build using a merged install layout:
   ```bash
   cd ~/rts_dev/Racing-the-Sun-Autonomously
   colcon build --symlink-install --merge-install
   ```
3. Source the overlay so ROS can find the packages:
   ```bash
   source ~/rts_dev/Racing-the-Sun-Autonomously/install/setup.bash
   ```
4. Optional but recommended: add the source line to `~/.bashrc` so every new terminal has the overlay.
   ```bash
   echo 'source ~/rts_dev/Racing-the-Sun-Autonomously/install/setup.bash' >> ~/.bashrc
   ```

---

## 5. Pi-specific launch commands
Hardware layout:
- **Pi A**: two IMX477 cameras (left/right) and an IMU (future).
- **Pi B**: RPLIDAR C1 via `/dev/ttyUSB0`.
- **Pi C**: Network-only; talks to the Arduino/microcontroller via UDP (IP `192.168.137.10`).

### Pi A (Vision + ORB-SLAM + Centerline)
1. Confirm cameras exist:
   ```bash
   ls /dev/video*
   ```
   Expect `/dev/video0` (left) and `/dev/video1` (right).
2. Launch:
   ```bash
   ros2 launch rts_bringup pi_a.launch.py
   ```
3. Verify topics:
   ```bash
   ros2 topic list | grep camera
   ros2 topic list | grep cv
   ros2 topic echo /cv/steering_deg --once
   ```

### Pi B (LiDAR + slam_toolbox)
1. Start the RPLIDAR driver:
   ```bash
   ros2 run rplidar_ros rplidar_node --ros-args \
     -p serial_port:=/dev/ttyUSB0 \
     -p serial_baudrate:=460800
   ```
2. Confirm `/scan` exists:
   ```bash
   ros2 topic list | grep scan
   ```
3. Launch slam_toolbox + TF:
   ```bash
   ros2 launch rts_bringup pi_b.launch.py
   ```
4. Verify map publish:
   ```bash
   ros2 topic list | grep map
   ros2 topic echo /map --once
   ```

### Pi C (EKF + command mux + UDP bridge)
1. Make sure Pi C can reach the Arduino:
   ```bash
   ping -c 3 192.168.137.10
   ```
2. Launch:
   ```bash
   ros2 launch rts_bringup pi_c.launch.py
   ```
3. Check command topics:
   ```bash
   ros2 topic list | grep cmd
   ros2 topic echo /cmd/steering_deg --once
   ```

---

## 6. Calibration & measurements (after hardware is stable)
### Stereo camera calibration (Pi A)
1. Lock camera resolution/FPS (1920×1080 @ 30 fps) and exposure/white balance.
2. Record a calibration bag (both cameras at once):
   ```bash
   ros2 bag record -o cam_calib /rtsa/camera_left/image_raw /rtsa/camera_right/image_raw
   ```
3. Move the checkerboard ( **9 columns × 7 rows of inner corners**, corners aligned with the **black squares**, square size ≈ **0.038 m**) through the field of view for 60–90 seconds: close/far, angled, all corners visible in both cameras.
4. Stop with `Ctrl+C`, zip the `cam_calib` folder, and send it to the software lead. Do not change camera settings afterward.

### LiDAR mounting (Pi B)
The lidar is currently mounted with the following pose relative to `base_link`
(cart center between the rear wheels):
- x = 0.813 m (32 in) forward
- y = 0.464 m (18.25 in) left
- z = 1.048 m (41.25 in) up
- yaw = 0 rad
- pitch = -0.1152 rad (≈ -6.6° forward tilt)
- roll = 0.0017 rad (≈ 0.1° left tilt)

`pi_b.launch.py` publishes this static transform. If the hardware moves,
remeasure and update that launch file accordingly.

#### Reference datasets (repo root → `calibrationdata/cam-lidar/`)
- `cam_calib2_sqlite/`: stereo checkerboard capture (9×7 inner corners, 37.5 mm
  squares) converted to sqlite3 for Rosbag2 Humble.
  ```bash
  ros2 bag play cam_calib2_sqlite --loop
  ```
  Generate calibration YAML with the camera calibration tool (install once via
  `sudo apt install ros-humble-camera-calibration`) while the bag is playing:
  ```bash
  ros2 run camera_calibration cameracalibrator \
    --size 9x7 --square 0.0375 --approximate=0 --queue-size=10 \
    --ros-args \
      -r /image:=/rtsa/left/image_raw \
      -r /left:=/rtsa/left/image_raw \
      -r /right:=/rtsa/middle/image_raw
  ```
  The raw MCAP is still available under `cam_calib2/cam_calib2_0.mcap` if needed.
- `lidardata_sqlite/`: 360° LiDAR sweep from the current mounting pose. Replay with
  ```bash
  ros2 bag play lidardata_sqlite --loop
  ```
  Use this to validate slam_toolbox tuning or to create an offline map. The
  original MCAP lives in `lidardata/lidardata_0.mcap`.

---

## 7. Daily workflow
After a reboot or opening a new terminal:
1. The `.bashrc` sourcing ensures `install/setup.bash` runs. If not, run it manually.
2. Start the Pi-specific launch command(s).
3. Use `ros2 topic list` and `ros2 topic echo` to verify the system.

---

## 8. Offline testing (optional)
If you want to test vision nodes without the cameras, use the video publisher:
```bash
ros2 run rts_test video_file_pub --ros-args \
  -p path:=/absolute/path/to/your_video.mp4 \
  -p topic:=/rtsa/camera_left/image_raw \
  -p resize_width:=1920 -p resize_height:=1080
```
Make sure to supply your own lane video (store it locally or in Drive/Box). We don’t keep large videos in Git.

---

## 9. Checklist
- [ ] Repo cloned under `~/rts_dev/Racing-the-Sun-Autonomously`.
- [ ] `scripts/setup_orbslam3_ubuntu.sh` run successfully (ORB_SLAM3 + ORBvoc present).
- [ ] `rosdep install` + `colcon build --merge-install` completed with no errors.
- [ ] `.bashrc` updated to source `install/setup.bash`.
- [ ] Pi A launch running; `/cv/steering_deg` and `/vslam/odom` publishing.
- [ ] Pi B lidar driver + `pi_b.launch.py` running; `/scan` and `/map` publishing (0.813/0.464/1.048 m static TF).
- [ ] Pi C launch running; `/cmd/steering_deg`, `/cmd/speed_tier` publishing; UDP packets reaching 192.168.137.10.
- [ ] Calibration bag recorded (once cameras are stable).
- [ ] LiDAR pose verified (update `pi_b.launch.py` if the sensor moves).

When everything on the checklist is complete, the software stack is ready for on-cart testing and tuning.
