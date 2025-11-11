# ORB-SLAM3 Integration (Three Cameras)

This repository now includes a ROS2 package `rts_orbslam3` that runs three independent ORB‑SLAM3 monocular trackers (one per camera) in parallel. It subscribes to three image topics (defaults: `/cam0/image_raw`, `/cam1/image_raw`, `/cam2/image_raw`) and feeds them to separate ORB‑SLAM3 instances. Each tracker can save trajectories on shutdown.

Note: This setup runs three monocular trackers side‑by‑side. It does not fuse maps across cameras (ORB‑SLAM3 does not provide out‑of‑the‑box multi‑camera map fusion). You can still obtain robust odometry by selecting one camera as primary, or by fusing externally using your rig extrinsics.

## Prerequisites

- Ubuntu 20.04/22.04 (native or WSL) recommended for building ORB‑SLAM3 and ROS2 colcon workspace
- ROS2 (Humble or Foxy) already set up for the existing `rts_ws`
- OpenCV development libs
- ORB‑SLAM3 and its dependencies (Pangolin optional if you disable the viewer)

## Setup

1) Fetch and build ORB‑SLAM3 into third_party:

- Preferred (Ubuntu/WSL):

```
./scripts/setup_orbslam3_ubuntu.sh
```

- Manual:
  - Clone into `rts_ws/src/third_party/ORB_SLAM3`
  - Install required deps per ORB‑SLAM3 docs
  - Build with `cmake .. && make -j`

2) Vocabulary file:

- Download the ORB vocabulary (ORBvoc.txt or ORBvoc.bin) from the official ORB‑SLAM3 repository releases.
- Place it at `rts_ws/src/rts_orbslam3/params/ORBvoc.txt` (or update the launch file to point to your path).

3) Camera calibration:

- Edit camera settings templates:
  - `rts_ws/src/rts_orbslam3/params/cam0_orb.yaml`
  - `rts_ws/src/rts_orbslam3/params/cam1_orb.yaml`
  - `rts_ws/src/rts_orbslam3/params/cam2_orb.yaml`
- Fill with your intrinsics (fx, fy, cx, cy), distortion (k1,k2,p1,p2,k3), resolution and fps.

## Build

```
cd rts_ws
colcon build --packages-select rts_orbslam3
source install/setup.bash
```

If ORB_SLAM3 was cloned into `rts_ws/src/third_party/ORB_SLAM3`, it is auto‑added via `add_subdirectory`. If you installed it elsewhere, set `ORB_SLAM3_DIR` env var to its install prefix before building.

## Run

- With your existing bringup (`rts_bringup`) that provides `/cam{0,1,2}/image_raw` topics:

```
ros2 launch rts_orbslam3 three_cam.launch.py
```

Parameters:

- `voc_file`: path to ORB vocabulary file
- `settings_files`: list of three ORB‑SLAM3 camera YAMLs
- `image_topics`: list of three image topics (defaults to `/cam0/image_raw`, `/cam1/image_raw`, `/cam2/image_raw`)
- `use_viewer`: enable/disable Pangolin viewer (False by default)
- `save_kf_traj_dir`: directory to write keyframe trajectories on shutdown (optional)
- `save_cam_traj_dir`: directory to write camera trajectories on shutdown (optional)

Example saving trajectories:

```
ros2 launch rts_orbslam3 three_cam.launch.py \
  three_cam.save_kf_traj_dir:=/tmp/slam_out \
  three_cam.save_cam_traj_dir:=/tmp/slam_out
```

Trajectories are saved as:
- `/tmp/slam_out/cam0_kf.txt`, `/tmp/slam_out/cam1_kf.txt`, `/tmp/slam_out/cam2_kf.txt`
- `/tmp/slam_out/cam0_cam.txt`, `/tmp/slam_out/cam1_cam.txt`, `/tmp/slam_out/cam2_cam.txt`

## Notes

- This package does not publish odometry topics by design to avoid API coupling with ORB‑SLAM3 internals. If you want odometry topics, we can extend the node to publish per‑camera poses as `nav_msgs/Odometry` based on the return of `TrackMonocular`.
- Multi‑camera map fusion is non‑trivial and not part of upstream ORB‑SLAM3. If you require true multi‑camera SLAM, consider multi‑camera SLAM frameworks or extending ORB‑SLAM3.

## Troubleshooting

- If CMake fails to find ORB‑SLAM3, ensure it is cloned into `rts_ws/src/third_party/ORB_SLAM3` or set `ORB_SLAM3_DIR`.
- If you build without a display, set `use_viewer:=False`.
- Large ORB vocabulary load can take several seconds on first run.

