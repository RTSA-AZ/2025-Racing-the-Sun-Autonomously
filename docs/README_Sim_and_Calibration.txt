Simulation and HUD Calibration – Quickstart

This guide shows how to run the pipeline without hardware and how to align a GPS path onto the HUD image using affine or homography projection.

Prerequisites (WSL2 Ubuntu 22.04)
- One-time setup from repo root: bash tools/setup_wsl.sh
- Run the simulation: bash tools/run_sim.sh
- View the HUD image: bash tools/view_hud.sh

Expected: a synthetic road image with a green centerline (vision path) and a blue path overlay at ~15 Hz. Topics include /camera/pano, /cv/centerline, /gps_path, /hud/image.

Configure HUD Projection
- Edit rts_ws/src/rts_hud/params/hud.yaml under overlay_node.projection:
  - mode: pixel | affine | homography
  - affine_scale: [sx, sy]
  - affine_offset: [ox, oy]
  - affine_flip_y: true|false
  - homography: [h11, h12, h13, h21, h22, h23, h31, h32, h33] (row-major)

Calibrate a Homography
Option 1: Interactive point picker (click pixels, enter ENU x,y)
1) Save a panorama frame (e.g., from rqt_image_view) to a PNG.
2) Run: python3 tools/calibrate_homography_gui.py --image <pano.png> --output correspondences.csv
3) Left-click 4+ pixel points in order; press Enter to finish.
4) In the terminal, enter ENU (x y) for each pixel.
5) The script writes correspondences.csv and prints a YAML snippet for homography.

Option 2: Fit from CSV directly
- Prepare a CSV with columns: x,y,u,v (meters, meters, pixels, pixels)
- Run: python3 tools/fit_homography.py --csv correspondences.csv
- Paste the printed YAML into hud.yaml and set mode: homography.

Rebuild and Run
- cd rts_ws && colcon build --merge-install --symlink-install
- bash tools/run_sim.sh

File References
- Overlay with projection: rts_ws/src/rts_hud/rts_hud/overlay_node.py
- HUD params: rts_ws/src/rts_hud/params/hud.yaml
- Homography tools: tools/fit_homography.py, tools/calibrate_homography_gui.py
