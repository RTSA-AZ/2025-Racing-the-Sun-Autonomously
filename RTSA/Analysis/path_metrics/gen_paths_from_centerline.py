#!/usr/bin/env python3
import argparse
import sys
import pandas as pd
from pathlib import Path

def main():
    ap = argparse.ArgumentParser(description="Generate expected/actual x,y CSVs from ROI centerline.csv")
    ap.add_argument("--src", help="Path to centerline.csv (defaults to ../../Software/vision/roi_centerline/sample_outputs/centerline.csv)")
    args = ap.parse_args()

    default_src = Path("..")/".."/"Software"/"vision"/"roi_centerline"/"sample_outputs"/"centerline.csv"
    src = Path(args.src) if args.src else default_src
    if not src.exists():
        print(f"ERROR: centerline.csv not found at: {src}")
        print("Hint: run roi_centerline.py first, e.g. with --out rtsa/Software/vision/roi_centerline/sample_outputs")
        sys.exit(1)

    cl = pd.read_csv(src)
    a = cl.groupby("y_px")["x_px"].mean().reset_index()
    a["x"] = (a["x_px"]*0.02)
    a["y"] = (a["y_px"]*0.02)
    a[["x","y"]].to_csv("actual.csv", index=False)
    exp = a.copy(); exp["x"] = exp["x"] + 0.5
    exp[["x","y"]].to_csv("expected.csv", index=False)
    print("Wrote expected.csv and actual.csv")

if __name__ == "__main__":
    main()
