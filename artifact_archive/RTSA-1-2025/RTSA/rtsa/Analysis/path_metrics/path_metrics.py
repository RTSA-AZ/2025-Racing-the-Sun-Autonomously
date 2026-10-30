#!/usr/bin/env python3
import argparse, pandas as pd, numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

def load_path(csv, x_col="x", y_col="y"):
    df = pd.read_csv(csv)
    return df[[x_col,y_col]].to_numpy()

def mse_and_p95(expected_xy, actual_xy):
    n = min(len(expected_xy), len(actual_xy))
    if n == 0:
        raise ValueError("Empty paths")
    diffs = expected_xy[:n] - actual_xy[:n]
    dists = np.sqrt((diffs**2).sum(axis=1))
    mse = np.mean(dists**2)
    p95 = np.percentile(dists, 95)
    return mse, p95, dists

def plot_paths(exp_xy, act_xy, out_png):
    plt.figure()
    plt.plot(exp_xy[:,0], exp_xy[:,1], label="expected")
    plt.plot(act_xy[:,0], act_xy[:,1], label="actual")
    plt.axis('equal'); plt.legend(); plt.title("Path overlay")
    plt.savefig(out_png, dpi=150); plt.close()

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--expected_csv", required=True, help="CSV with x,y in feet (or lon,lat pre-projected)")
    ap.add_argument("--actual_csv", required=True, help="CSV with x,y in same units")
    ap.add_argument("--out_dir", required=True)
    ap.add_argument("--threshold_ft", type=float, default=3.0)
    args = ap.parse_args()

    Path(args.out_dir).mkdir(parents=True, exist_ok=True)
    exp_xy = load_path(args.expected_csv)
    act_xy = load_path(args.actual_csv)
    mse, p95, dists = mse_and_p95(exp_xy, act_xy)

    with open(Path(args.out_dir)/"metrics.txt","w") as f:
        f.write(f"MSE_ft2={mse:.3f}\nP95_ft={p95:.3f}\nPASS={(mse <= args.threshold_ft**2 and p95 <= args.threshold_ft)}\n")

    plot_paths(exp_xy, act_xy, Path(args.out_dir)/"overlay.png")

