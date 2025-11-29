GPS Path Generation

Purpose: Convert GPS lat/lon samples into a smoothed, resampled centerline. Exports both local GeoJSON (meters) and feet CSV.

Input CSV:
- Columns: time,lat,lon (speed optional)

Run (demo):
- Generate demo track: python gen_gps_demo.py
- Build outputs:
  python gps_path_gen.py --gps_csv gps_demo.csv --out_dir ./out

Outputs:
- out/centerline_ft.csv (x_ft,y_ft)
- out/centerline_local.geojson (LineString in local meters)
