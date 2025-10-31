Here's about where we're at:

You can start putting ROS packages/images into the cluster (build and run are clean), but autonomous driving won’t actuate until we/I implement the actuator node

Here's a roadmap:
```
Deployment Readiness and Roadmap

Current Status
- Vision, centerline extraction, speed/steering decomposition, GPS logging, and HUD overlay run in ROS 2, with simulation and USB camera launch files.
- Topics produced for actuation: `/cv/steering_deg` (Float32) and `/cv/target_speed` (Float32).
- No actuator/hardware interface node is present in this repo. No safety interlocks or watchdog documented.

Go/No-Go
- Not ready for on-vehicle autonomous deployment yet due to missing actuator interface and safety envelope.

Gaps to Close
- Actuator interface: ROS 2 node subscribing to `/cv/steering_deg` and `/cv/target_speed`, outputting servo/motor commands (PWM/CAN/UART) with rate limiting, bounds, deadman, and E‑stop.
- Camera bring-up: verify V4L2 device mapping, exposure/white balance locks, and frame timing on target SBC.
- Calibration: ROI fit per camera, HUD homography, and (optional) pixel→world mapping if needed downstream.
- Telemetry: record rosbag and CSV logs; add minimal diagnostics and topic rates.
- Safety: physical E‑stop and software watchdog; startup/shutdown procedures.

High-Level Roadmap (estimates)
- Actuator node (PWM/CAN glue, config, bounds, rate limiting, topic interfacing): 2–3 days
- Safety interlocks (E‑stop input, watchdog, manual override): 1 day
- Camera bring-up and ROI tuning on hardware (mount, params, exposure locks): 0.5–1 day
- Homography calibration for HUD (and optional world projection): 1 day
- Integration test loop (dry‑run in place, low speed track exercise): 1–2 days
- Latency profiling and tuning (frame rate, CPU/GPU, node rates): 0.5 day
- Packaging and deploy scripts (systemd, colcon build on device, containers if needed): 1 day

Minimal Viable Deployment Checklist
- [ ] Actuator node installed, tested on bench (loopback or dyno)
- [ ] E‑stop verified; safe default on signal loss
- [ ] Cameras stable at target FPS; ROI parameters validated
- [ ] Steering and speed bounds configured per vehicle limits
- [ ] HUD homography validated; centerline stable across course
- [ ] Test plan executed: start/stop, obstacle‑free loop, log review

Next Steps
- Implement actuator node and safety; integrate into launch
- Run end‑to‑end in simulation; then on-vehicle at crawl speeds
- Iterate ROI and gains; document final parameters
```

And here is some further composition and pseudocode:

```
Autonomous Workflow and Module Composition

Overview
- Pipeline: stitch cameras → extract ROI centerline → decompose to steering/speed → (optional) GPS path logging and HUD overlay.
- Modes: USB cameras (V4L2) or synthetic panorama (simulation).

Modules and Topics
- rts_stitcher.pano_node
  - In: V4L2 devices or three /cam{i}/image_raw topics
  - Out: /camera/pano (sensor_msgs/Image, BGR8)
- rts_centerline.centerline_node
  - In: /camera/pano
  - Out: /cv/centerline (nav_msgs/Path, pixel coordinates)
- rts_centerline.decompose_node
  - In: /cv/centerline, /camera/pano (for fork band)
  - Out: /cv/steering_deg (std_msgs/Float32), /cv/target_speed (Float32)
         /cv/fork_detected (Bool), /cv/fork_sep_px (Float32), /cv/fork_widening (Float32)
         /cv/lap_count (Int32), /cv/lap_crossed (Bool)
- rts_gps.gps_logger
  - In: /fix (sensor_msgs/NavSatFix)
  - Out: /gps_path (nav_msgs/Path), CSV + GeoJSON logs
- rts_hud.overlay_node
  - In: /camera/pano, /cv/centerline, /gps_path
  - Out: /hud/image (sensor_msgs/Image)
- actuator_node (external, not in repo)
  - In: /cv/steering_deg, /cv/target_speed
  - Out: PWM/CAN/UART to vehicle controllers

Process Flow (ASCII)

  [Cameras] --(V4L2)--> [pano_node] --/camera/pano--> [centerline_node] --/cv/centerline--> [decompose_node]
                                                   \                                                       
                                                    \--> [overlay_node] --/hud/image--> Display              
  [NavSatFix] --> [gps_logger] --/gps_path------------------------------------^                               
  [decompose_node] --/cv/steering_deg,/cv/target_speed--> [actuator_node (TBD)] --> Vehicle                   

Detailed Pseudocode

centerline_node (per frame):
- Read pano image
- Build trapezoid ROI from params (top_y, bot_y, left/right x fractions)
- ROI mask → ROI image
- HSV boost: s_mask in [Smin,Smax], v_mask in [Vmin,Vmax], boost = s_mask & v_mask
- Gray → Gaussian blur → Canny edges
- binary = edges | boost
- Sliding windows over binary to collect lane pixels (left/right)
- Fit x(y) quadratics for left/right; sample y across ROI; xc = (xl+xr)/2
- Smooth centerline points; emit nav_msgs/Path with (x=xc, y=y)

decompose_node (centerline → commands):
- Fit x(y) to centerline points
- Compute lookahead row y_look within ROI (fraction)
- x_des = x(y_look)
- If fork recently detected, bias x_des left per params
- Lateral error e = (x_des − ROI_center_x) / (0.5*ROI_width)
- steering_deg = clip(gain * e * max_angle_deg)
- Curvature κ ≈ |2a|/(1+x'²)^(3/2); x' = 2*a*y_look + b; speed = clip(base*(1 − k*κ), [min, base])
- Publish /cv/steering_deg, /cv/target_speed
- (Optional) Lap count using bottom-most centerline point vs configured line

decompose_node (fork detection):
- From pano, compute edges within ROI
- In fork band [top_frac, bot_frac], column-histogram peaks → two-peak separation ≥ min_sep_px
- Compute widening rate across band; if widening ≥ min_widen_rate and two peaks → fork_detected=true
- Publish fork telemetry and arm left-bias timer

gps_logger:
- On NavSatFix, initialize origin (first fix), convert to local ENU meters
- Decimate by distance, append to Path (/gps_path) and store for CSV/GeoJSON export on shutdown

overlay_node:
- On pano, draw polyline for centerline (green)
- Project GPS path to image using mode: pixel | affine | homography; draw (blue)
- Publish /hud/image

Key Files:
- rts_ws/src/rts_stitcher/rts_stitcher/pano_node.py:1
- rts_ws/src/rts_centerline/rts_centerline/centerline_node.py:1
- rts_ws/src/rts_centerline/rts_centerline/decompose_node.py:1
- rts_ws/src/rts_gps/rts_gps/gps_logger.py:1
- rts_ws/src/rts_hud/rts_hud/overlay_node.py:1
- rts_ws/src/rts_bringup/launch/video_path_usb.launch.py:1
- rts_ws/src/rts_bringup/launch/video_path_sim.launch.py:1

Calibration and Tuning
- ROI tuning GUI: rtsa/Software/vision/roi_centerline/roi_tuner_gui.py:1
- Homography calibration GUI: tools/calibrate_homography_gui.py:1 (produces hud.yaml homography)
- HUD params: rts_ws/src/rts_hud/params/hud.yaml:1

Notes
- Actuator integration is not included; a subscriber to /cv/steering_deg and /cv/target_speed must be added for vehicle control.

```