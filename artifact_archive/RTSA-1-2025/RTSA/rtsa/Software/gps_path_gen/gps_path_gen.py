#!/usr/bin/env python3
import argparse, pandas as pd, numpy as np, json
from pathlib import Path
from scipy.signal import savgol_filter

def latlon_to_local_xy(lat, lon, lat0=None, lon0=None):
    # Equirectangular projection; fine for short tracks
    R = 6371000.0  # meters
    if lat0 is None: lat0 = lat.mean()
    if lon0 is None: lon0 = lon.mean()
    x = np.deg2rad(lon - lon0) * R * np.cos(np.deg2rad(lat0))
    y = np.deg2rad(lat - lat0) * R
    return x, y

def smooth_xy(x, y, win=21, poly=3):
    win = win if win % 2 == 1 else win+1
    xs = savgol_filter(x, win, poly, mode='interp')
    ys = savgol_filter(y, win, poly, mode='interp')
    return xs, ys

def resample_xy(x, y, step=0.5):
    # resample by arc length (meters)
    pts = np.column_stack([x,y])
    segs = np.sqrt(((pts[1:]-pts[:-1])**2).sum(axis=1))
    s = np.concatenate([[0], np.cumsum(segs)])
    s_new = np.arange(0, s[-1], step)
    x_new = np.interp(s_new, s, x)
    y_new = np.interp(s_new, s, y)
    return x_new, y_new

def write_geojson(xm, ym, out_path):
    coords = [[float(x), float(y)] for x, y in zip(xm, ym)]
    gj = {
        "type": "FeatureCollection",
        "features": [{
            "type":"Feature",
            "properties": {},
            "geometry":{"type":"LineString", "coordinates": coords}
        }]
    }
    Path(out_path).write_text(json.dumps(gj))

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--gps_csv", required=True, help="CSV with columns: time,lat,lon (and optionally speed)")
    ap.add_argument("--out_dir", required=True)
    ap.add_argument("--smooth_win", type=int, default=21)
    ap.add_argument("--smooth_poly", type=int, default=3)
    ap.add_argument("--resample_m", type=float, default=0.5)
    args = ap.parse_args()

    Path(args.out_dir).mkdir(parents=True, exist_ok=True)
    df = pd.read_csv(args.gps_csv)
    lat, lon = df["lat"].values, df["lon"].values
    x, y = latlon_to_local_xy(lat, lon)
    xs, ys = smooth_xy(x, y, args.smooth_win, args.smooth_poly)
    xr, yr = resample_xy(xs, ys, args.resample_m)

    m_to_ft = 3.28084
    pd.DataFrame({"x_ft": xr*m_to_ft, "y_ft": yr*m_to_ft}).to_csv(Path(args.out_dir)/"centerline_ft.csv", index=False)
    write_geojson(xr, yr, Path(args.out_dir)/"centerline_local.geojson")

