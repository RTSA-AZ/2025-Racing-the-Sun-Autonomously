Path Metrics (MSE and p95)

Purpose: Compare an actual path to an expected path and compute MSE (ft^2) and 95th percentile lateral error (ft). Writes metrics.txt and overlay.png.

Quick start:
1) Build expected/actual from ROI centerline: run gen_paths_from_centerline.py
2) Run metrics:
   python path_metrics.py --expected_csv expected.csv --actual_csv actual.csv --out_dir ./out --threshold_ft 3

Inputs:
- expected.csv, actual.csv with columns: x,y in feet (same units).

Outputs:
- out/metrics.txt (MSE_ft2, P95_ft, PASS boolean)
- out/overlay.png (plot)
