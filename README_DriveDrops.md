Drive Drops Quickstart and Checklist

Purpose: Run, verify, and package the “Drive drops” artifacts (ROI/centerline, path metrics, GPS path, logs schema, and report) so you can upload to Drive and update SRD/SRVM.

Prerequisites
- Python 3.10+ installed
- PowerShell available (Windows)

One‑Click Run (recommended)
- Command (from repo root):
  pwsh tools/build_drive_drops.ps1

What it does
- Creates .venv and installs deps
- Generates a synthetic lane video (for repeatable tests)
- Runs ROI/centerline and writes annotated frames + centerline.csv
- Generates expected/actual paths and computes MSE + p95; writes metrics.txt + overlay.png
- Generates demo GPS centerline; outputs CSV and GeoJSON
- Prints a summary of artifacts to upload

Artifacts to upload
- rtsa/Software/vision/roi_centerline/roi_centerline.py
- rtsa/Software/vision/roi_centerline/sample_outputs/ (images, centerline.csv)
- rtsa/Analysis/path_metrics/path_metrics.py
- rtsa/Analysis/path_metrics/expected.csv, actual.csv, out/metrics.txt, out/overlay.png
- rtsa/Software/gps_path_gen/gps_path_gen.py
- rtsa/Software/gps_path_gen/out/centerline_ft.csv, out/centerline_local.geojson
- rtsa/Reports/optical_resolution.md
- rtsa/Logs/schema_v1/schema.json, example.jsonl

Expected results (sanity check)
- ROI/Centerline: sample_outputs/frame_*.jpg show yellow ROI polygon, blue edges overlay, and red dots down the lane center; sample_outputs/centerline.csv is non‑empty.
- Path metrics: rtsa/Analysis/path_metrics/out/metrics.txt contains lines like:
  MSE_ft2=0.250
  P95_ft=0.500
  PASS=True
  and out/overlay.png shows two overlaid paths.
- GPS path: rtsa/Software/gps_path_gen/out/centerline_ft.csv has rows (x_ft,y_ft); centerline_local.geojson is a non‑empty LineString.
- Logs schema: example.jsonl validates against schema.json (optional step below).

Manual Runs (if not using one‑click)
1) Environment
   python -m venv .venv
   .\.venv\Scripts\Activate.ps1
   pip install --upgrade pip
   pip install opencv-python numpy pandas matplotlib scipy shapely tqdm jsonschema

2) ROI + Centerline
   # Create synthetic video
   python rtsa/Software/vision/roi_centerline/gen_synth.py
   # Run ROI/centerline
   python rtsa/Software/vision/roi_centerline/roi_centerline.py \
     --video rtsa/Software/vision/roi_centerline/synth_lane.mp4 \
     --out rtsa/Software/vision/roi_centerline/sample_outputs \
     --roi "0.05w,0.55h; 0.95w,0.55h; 1.0w,1.0h; 0.0w,1.0h" \
     --track_width_ft 36 --sample_every 10 --limit_frames 180

3) Path Metrics
   # Build expected/actual from centerline
   python rtsa/Analysis/path_metrics/gen_paths_from_centerline.py
   # Compute metrics
   python rtsa/Analysis/path_metrics/path_metrics.py \
     --expected_csv rtsa/Analysis/path_metrics/expected.csv \
     --actual_csv rtsa/Analysis/path_metrics/actual.csv \
     --out_dir rtsa/Analysis/path_metrics/out --threshold_ft 3

4) GPS Path Generation
   python rtsa/Software/gps_path_gen/gen_gps_demo.py
   python rtsa/Software/gps_path_gen/gps_path_gen.py \
     --gps_csv rtsa/Software/gps_path_gen/gps_demo.csv \
     --out_dir rtsa/Software/gps_path_gen/out

5) Log Schema Validation (optional)
   python - << 'PY'
from jsonschema import Draft202012Validator
import json
sch=json.load(open('rtsa/Logs/schema_v1/schema.json'))
v=Draft202012Validator(sch)
for i,l in enumerate(open('rtsa/Logs/schema_v1/example.jsonl'),1):
    v.validate(json.loads(l))
print('OK: all log lines valid')
PY

Using real track videos
- Replace --video with your clip path and adjust --roi so the polygon covers the drivable surface in the lower half of the frame. Artifacts still export to the same places.
- For accurate feet scaling, calibrate a pixel→feet mapping (e.g., track width = 36 ft, or use tools/calibrate_homography_gui.py).

Paste‑Ready #software Update (fill links)
Drive drops (new):
- Software/vision/roi_centerline/ — ROI + centerline code and sample outputs
  <paste Drive link>
- Analysis/path_metrics/ — MSE + p95 scripts; plots; metrics.txt
  <paste Drive link>
- Software/gps_path_gen/ — GPS path generation + smoothing; CSV + GeoJSON
  <paste Drive link>
- Reports/optical_resolution.md — edge detectability plan/results
  <paste Drive link>
- Logs/schema_v1/ — JSONL schema + example entries
  <paste Drive link>

Status Report Checklist (paste)
- ROI/Centerline: ran on synthetic video; annotated frames and centerline.csv generated.
- Path Metrics: expected/actual created; metrics.txt shows PASS against 3‑ft threshold; overlay.png reviewed.
- GPS Path: centerline_ft.csv and centerline_local.geojson generated from demo track.
- Log Schema: example.jsonl validated against schema.json (optional).
- Optical Resolution (SRD 4.4.9): plan doc updated; next fill results using real MHC clip.

Troubleshooting
- Activation: If venv activation is blocked, prefix scripts with .\.venv\Scripts\python instead of activating.
- Video read errors: confirm the file path and format; try MP4 with mp4v codec; tune --roi to include pavement.
- PASS=False in metrics: acceptable for early data; indicates >3 ft deviation. Tune thresholds, ROI, or expected path.

