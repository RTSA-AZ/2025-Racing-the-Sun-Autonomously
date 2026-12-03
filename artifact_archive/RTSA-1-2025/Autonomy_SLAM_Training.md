# Autonomy + SLAM Training Loop

This establishes the LiDAR+VSLAM+GPS pipeline shown in the architecture sketch and wires it to the drive controller so the cart can complete autonomous laps.

## Bring-up (per-Pi workflow)

1. **Pi A (vision stack)**  
   - Plug in the two IMX477 cameras (`/dev/video0` left, `/dev/video1` right).  
   - Launch: `ros2 launch rts_bringup pi_a.launch.py`  
     This starts the panorama stitcher, centerline detector, and ORB-SLAM3.
2. **Pi B (LiDAR + SLAM)**  
   - Start the RPLIDAR driver:  
     `ros2 run rplidar_ros rplidar_node --ros-args -p serial_port:=/dev/ttyUSB0 -p serial_baudrate:=460800`  
   - Launch slam_toolbox/TF: `ros2 launch rts_bringup pi_b.launch.py`  
     (publishes a static TF for the measured pose: x=0.813 m, y=0.464 m, z=1.048 m,
     yaw=0, pitch=-0.1152 rad, roll=0.0017 rad).
3. **Pi C (EKF + command bridge)**  
   - Confirm Ethernet reachability to the Arduino (192.168.137.10).  
   - Launch: `ros2 launch rts_bringup pi_c.launch.py` to spin up robot_localization, the command mux, and the UDP bridge.

## Data flow

- **Perception (Pi A)**: two IMX477 cameras → `rts_stitcher/pano_node` → `rts_centerline/centerline_node` publish `/cv/centerline`, `/cv/steering_deg`, `/vehicle/speed_tier`. `rts_orbslam3/mono_cam_node` outputs `/vslam/odom` (odom→base_link TF).
- **Localization (Pi B + Pi C)**:
  - `slam_toolbox/sync_slam_toolbox_node` consumes `/scan` and maintains `/map`, broadcasting map→odom.
  - `robot_localization/ekf_node` (Pi C) currently fuses `/vslam/odom` only (IMU + GPS are offline for now) to produce `/localization/odometry`.
- **Navigation & Control (Pi C)**:
  - `rts_navigation/command_mux` consumes `/cv/steering_deg` and `/vehicle/speed_tier` (and, in the future, `/nav/*` topics) to publish `/cmd/steering_deg` and `/cmd/speed_tier`.
  - `rts_actuator/udp_bridge` converts `/cmd/*` into the `RtsaAutoCmdPacket` and streams it over UDP to the Arduino/microcontroller.

## Training loop for two autonomous laps

1. **Vision verification**: Run Pi A (or the video playback node) and confirm `/cv/steering_deg` responds correctly to the lane geometry.
2. **LiDAR mapping**: With Pi B running, drive a slow lap to let slam_toolbox build the occupancy map. Optionally enable `serialize_map` + `map_file_name` for reuse.
3. **Command bridge check**: With Pi C on, ensure `/cmd/*` topics exist and that the UDP packets reach the Arduino (watch the controller logs/behavior).
4. **Track testing**: Once the above steps are stable, perform slow-speed track tests, gradually increasing steering authority and speed tiers.
5. **(Future)** When GPS is reliable, re-enable `navsat_transform_node`, `rts_gps/gps_logger`, and `rts_navigation/path_follower` to blend global path tracking with the vision centerline.

Reference datasets for offline work live in `calibrationdata/cam-lidar/`:
- `cam_calib2_sqlite/…`: synchronized left/right camera capture (9×7 board, 37.5 mm squares).
  Play with `ros2 bag play cam_calib2_sqlite --loop` and run the calibrator via
  ```
  ros2 run camera_calibration cameracalibrator \
    --size 9x7 --square 0.0375 --approximate=0 --queue-size=10 \
    --ros-args \
      -r /image:=/rtsa/left/image_raw \
      -r /left:=/rtsa/left/image_raw \
      -r /right:=/rtsa/middle/image_raw
  ```
- `lidardata_sqlite/…`: stationary LiDAR sweep from the current mounting pose
  (`ros2 bag play lidardata_sqlite --loop`). MCAP originals are kept in the same
  folder if needed.

Key topics: `/camera/pano`, `/cv/centerline`, `/scan`, `/vslam/odom`, `/localization/odometry`, `/cmd/*`.
