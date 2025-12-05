# Optical Resolution & Detectability — ROI Pipeline

**Goal:** Verify track-edge detectability to ≥50 ft (SRD 4.4.9).

## Method
- Inputs: recorded MHC clips (daylight); ROI polygon fixed per camera.
- Algorithm: Gaussian→Canny; per-row edge pairs→centerline.
- Scale: pixel→feet via homography/scale assumption (see `roi_centerline.py` notes).

## Results (fill in)
- Max detection distance (ft): ___
- True-positive edge rate @ 10/25/50 ft: ___/___/___
- Failure cases: glare; deep shadow; motion blur.

## Artifacts
- `Software/vision/roi_centerline/sample_outputs/*.jpg`
- `Analysis/path_metrics/out/metrics.txt`

