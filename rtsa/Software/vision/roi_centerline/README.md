ROI + Centerline Extraction

Purpose: Mask ROI, run Canny edges, compute per-row centerline midpoints.

Run (synthetic video example):
- Ensure venv deps (see tools/build_drive_drops.ps1) or install opencv-python and numpy.
- Generate test video: run gen_synth.py
- Example command:
  python roi_centerline.py --video synth_lane.mp4 --out ./sample_outputs --roi "0.05w,0.55h; 0.95w,0.55h; 1.0w,1.0h; 0.0w,1.0h" --track_width_ft 36 --sample_every 10 --limit_frames 180

Inputs:
- --video: path to mp4
- --roi: polygon string x,y; x,y; ... Units allowed: pixels (e.g., 120,300) or percentages (e.g., 0.1w,0.7h or 10%,70%).

Outputs:
- sample_outputs/frame_*.jpg (annotated)
- sample_outputs/centerline.csv (frame,x_px,y_px)

Notes:
- track_width_ft sets a simple pixel-to-feet scale near bottom of the frame.
