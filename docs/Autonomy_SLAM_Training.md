# Autonomy + SLAM Training Loop

This establishes the LiDAR+VSLAM+GPS pipeline shown in the architecture sketch and wires it to the drive controller so the cart can complete autonomous laps.

## Bring-up (single or multi SBC)

1. Ensure `/scan` is published (RPLIDAR C1 driver) and `/imu/data` + `/fix` are available.
2. Build the workspace: `colcon build --symlink-install` then `. install/setup.bash`.
3. Launch the full stack:
   ```bash
   ros2 launch rts_bringup autonomy_slam.launch.py
   ```
   Use `use_v4l2` devices if cameras are attached to this SBC; otherwise remap `/cam{i}/image_raw` if cameras live on another Pi.

## Data flow

- **Perception (Pi A)**: three IMX477 cameras → `rts_stitcher/pano_node` → `rts_centerline/centerline_node` publishes `/cv/centerline`, `/cv/steering_deg`, `/vehicle/speed_tier`.
- **Localization (Pi B)**:
  - `rts_orbslam3/mono_cam_node` → `/vslam/odom` (odom→base_link TF).
  - `robot_localization/ekf_node` fuses `/vslam/odom`, `/imu/data`, `/odometry/gps` → `/localization/odometry` (odom→base_link TF).
  - `navsat_transform_node` converts `/fix` → `/odometry/gps` using EKF yaw.
  - `slam_toolbox/sync_slam_toolbox_node` consumes `/scan`, publishes `/map` and TF map→odom.
- **Navigation & Control (Pi C)**:
  - `rts_navigation/path_follower` runs pure-pursuit on `/gps_path` using `/localization/odometry`, with centerline bias from `/cv/centerline` → `/nav/steering_deg`, `/nav/speed_tier`.
  - `rts_navigation/command_mux` blends `/nav/*` with vision `/cv/*` → `/cmd/steering_deg`, `/cmd/speed_tier`.
  - `rts_actuator/serial_bridge` frames `/cmd/*` into the Arduino packet and drives the microcontroller.

## Training loop for two autonomous laps

1. **Mapping/record lap**: drive one slow lap (manual or low-tier autonomous) with the stack running. `slam_toolbox` builds the occupancy map; `rts_gps/gps_logger` writes `/gps_path` and logs to CSV/GeoJSON; `robot_localization` fuses IMU+VSLAM+GPS for odom.
2. **Autonomous laps**: keep `autonomy_slam.launch.py` running. The path follower uses the live `/gps_path` and fused odometry to generate steering, while the command mux blends in the vision centerline for near-field correction. The actuator bridge sends tiered speed + steering bytes to the microcontroller.
3. **Map reuse (optional)**: set `map_file_name` in `slam_toolbox.yaml` to a persistent location and restart in `localization` mode for repeatable laps using the saved map.

Key topics: `/camera/pano`, `/cv/centerline`, `/scan`, `/vslam/odom`, `/localization/odometry`, `/gps_path`, `/nav/*`, `/cmd/*`.
