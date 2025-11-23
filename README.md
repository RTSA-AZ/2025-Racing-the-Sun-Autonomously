# Racing-the-Sun-Autonomously
A Full Stack Software for Self-Driving Race Cars

## About

This project is being developed for the University of Arizona's Department of Systems and Industrial Engineering Department through the Engineering Department's Senior Design Program (ENGR498).

## Team

- Alek Sepulveda
- Koby Butler
- Emil Fischer
- Jacob Mooney
- Eric Stewart
- Kyle Letsinger
- Connor Johnson
  
## Project Description

The objective of this project is to develop reliable autonomous (automated) driving capabilities to the ‘Racing the Sun’ solar vehicles. [Racing the Sun](https://sarsef.org/programs/competitions/racing-the-sun/) is a STEM event where regional high school teams convert gasoline-powered go karts into solar-powered race cars and then compete in an annual race event at Musselman Honda race track. Students assemble and test the vehicles before the big race day. At the race, student teams compete in different divisions to see who can run the longest and furthest. The goal of the Engineering Senior Design project is to develop an autonomous driving racing the sun go cart. At the end of the project the Engineering Senior Design team will demonstrate the reliable self-driving capability by having their vehicle complete one or more laps at the Musselman Honda racetrack.

The project will require the team to develop the mechanical steering and speed control systems, select and add sensors (video, lidar, radar, and/or GPS), and develop a self-driving stack (software) that can successfully control the vehicle around the Musselman Honda racetrack. GPS is not accurate enough for vehicle control, so other sensors are needed to sense the roadway and plan the driving path. For this project, there will not be any obstacles or other vehicles on the track when the vehicle is operating in autonomous mode.

## Expected outcome:

The final product will include the vehicle autonomously driving one or more laps around the MUsselman Honda racetrack and detailed documentation, including source code in github, that could be used by another team in the future or high school teams that want to create autonomous racing the sun go carts.

## Getting Started (developers & on-cart bring-up)

1. **Clone the repo** (`git clone ... && cd Racing-the-Sun-Autonomously`).
2. **Run the ORB-SLAM setup script** (fetches Pangolin/ORB_SLAM3 deps *and* downloads `ORBvoc.txt` into `rts_ws/src/rts_orbslam3/params`):
   ```bash
   chmod +x scripts/setup_orbslam3_ubuntu.sh
   ./scripts/setup_orbslam3_ubuntu.sh
   ```
   This prevents the 140 MB vocabulary from being checked into Git and guarantees everyone has the same data.
3. **Install ROS dependencies & build**:
   ```bash
   rosdep install --from-paths rts_ws/src --ignore-src -r -y
   colcon build --symlink-install --merge-install
   source install/setup.bash
   ```
4. **Supply camera input**:
   - **On-cart**: plug in the IMX477 cameras and run `ros2 launch rts_bringup pi_a.launch.py`.
   - **Offline/testing**: play back any lane video (e.g., a 1920×1080 panoramic clip) with `ros2 run rts_test video_file_pub --ros-args -p path:=/absolute/path/to/your_video.mp4 -p topic:=/cam_center/image_raw`. Record your own clip or share via Drive/Box if teammates need the same footage.

Following these steps ensures every developer/machine has ORBvoc, ORB-SLAM3, and the expected video input without keeping huge binaries in Git.

For a full end-to-end guide (cloning, building, per-Pi launch commands, calibration steps, etc.) see **README_SetupInstructions.md** in the repo root.
