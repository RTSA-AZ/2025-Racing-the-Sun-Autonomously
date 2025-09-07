TDP Week 1 – Path Generation and Overlay

Overview
- Goal: produce a verifiable baseline that generates a drivable path from video and can overlay a GPS-derived path on the panorama for comparison/validation.
- Scope delivered in Week 1:
  - Baseline centerline path generation from panorama frames (vision-based).
  - HUD overlay that draws the centerline and a GPS path over the image.
  - GPS→image projection options (pixel/affine/homography) to align GNSS paths with the image.
  - Simulation path to run without hardware and visually verify outcomes.

Path Generation (Vision)
- Pipeline summary:
  - Input: stitched panorama image (/camera/pano).
  - Region of Interest (ROI): trapezoid covering road.
  - Feature extraction: grayscale + Gaussian blur + Canny edges; HSV S/V threshold to boost lane paint.
  - Sliding-window lane search to find left/right borders.
  - Quadratic fits per border; centerline is midpoint of L/R polynomial x-locations across y.
  - Output: nav_msgs/Path on /cv/centerline in pixel coordinates.
- Implementation: rts_ws/src/rts_centerline/rts_centerline/centerline_node.py
  - Tunable parameters (see below) let us adjust sensitivity, ROI shape, and smoothness.

ROI and Centerline Parameters
- Source: rts_ws/src/rts_centerline/params/
- roi.yaml (key fields):
  - top_y: 0.50
  - bot_y: 0.98
  - left_top_x: 0.05
  - right_top_x: 0.95
  - left_bot_x: 0.00
  - right_bot_x: 1.00
- centerline.yaml (key fields):
  - canny_low: 50
  - canny_high: 150
  - s_thresh: [120, 255]
  - v_thresh: [180, 255]
  - nwindows: 12
  - margin_px: 60
  - minpix: 40
  - resample_ds: 0.5
  - smooth_window: 7
  - max_curvature: 0.25

GPS Path and Overlay
- gps_logger node: subscribes to /fix (NavSatFix), converts to local ENU (map frame), decimates, publishes /gps_path (nav_msgs/Path), and exports CSV/GeoJSON on shutdown.
  - File: rts_ws/src/rts_gps/rts_gps/gps_logger.py
  - Output frame: map (meters).
- HUD overlay node: draws centerline (pixel) and GPS path projected into image pixels.
  - File: rts_ws/src/rts_hud/rts_hud/overlay_node.py
  - Projection modes:
    - pixel: treat GPS path as already in pixels (used by simulation).
    - affine: u = sx*x + ox, v = sy*y + oy (optional flip_y).
    - homography: full 3x3 projective transform, row-major param list.
  - Parameters in rts_ws/src/rts_hud/params/hud.yaml under overlay_node.projection.

Projection Calibration (Homography)
- Use 4+ correspondences between map-frame points (x,y in meters) and their image pixel locations (u,v):
  - Place cones/markers at known (x,y) in ENU (relative to chosen origin), and click the same points in the image.
  - Fit H with tools/fit_homography.py:
    - python3 tools/fit_homography.py --csv correspondences.csv
    - csv rows: x,y,u,v
    - Copy the printed YAML snippet into hud.yaml and set projection.mode: homography.
- Notes:
  - If the scene is roughly planar and the camera is rigid, a homography is a good approximation for the road surface.
  - For sloped/curved scenes, prefer Inverse Perspective Mapping (IPM) from camera intrinsics + extrinsics; homography here still helps alignment on/near the ground plane.

Simulation & Verification
- Start the simulation:
  - bash tools/run_sim.sh
- View the overlay:
  - bash tools/view_hud.sh (or use VS Code task “view (HUD image)”).
- Expected:
  - The synthetic road shows two yellow borders and a dashed center guideline.
  - The centerline (green) lies between borders and tracks motion.
  - The GPS path (blue) renders over the image (pixel mode by default in sim).
- CLI checks:
  - ros2 topic list → /camera/pano, /cv/centerline, /gps_path, /hud/image
  - ros2 topic hz /hud/image → ~15 Hz

Next Steps (beyond Week 1)
- Replace pixel GPS overlay with true homography from a short calibration.
- Record a brief GNSS path (real device or bag), export CSV/GeoJSON, include figures.
- Extend to multi-machine 3-camera setup (stitcher subscribes to /cam{i}/image_raw from camera Pis; gen Pi runs centerline + HUD).
- Begin actuator/control bridge and potentiometer calibration flow for steering/throttle.

