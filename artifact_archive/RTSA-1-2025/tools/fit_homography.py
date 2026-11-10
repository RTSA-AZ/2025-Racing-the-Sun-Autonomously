#!/usr/bin/env python3
"""
Fit a homography H (3x3) mapping 2D points X=(x,y,1)^T in meters to image pixels U=(u,v,1)^T.

Usage examples:
  # Provide pairs inline: x y u v (repeat at least 4 times)
  python3 tools/fit_homography.py --pairs 0 0 640 360  1 0 740 360  0 1 640 460  1 1 740 460

  # From CSV with columns: x,y,u,v
  python3 tools/fit_homography.py --csv correspondences.csv

Outputs row-major H and a YAML snippet suitable for rts_hud params.
"""
import argparse
import sys
import numpy as np


def dlt_homography(xy, uv):
    xy = np.asarray(xy, dtype=float)
    uv = np.asarray(uv, dtype=float)
    assert xy.shape[0] >= 4 and xy.shape == uv.shape
    n = xy.shape[0]
    A = []
    for i in range(n):
        x, y = xy[i]
        u, v = uv[i]
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y, -u])
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y, -v])
    A = np.asarray(A)
    # Solve Ah=0 via SVD; h is the last column of V (or last row of V^T)
    _, _, Vt = np.linalg.svd(A)
    h = Vt[-1, :]
    H = h.reshape(3, 3)
    # Normalize so H[2,2] == 1 for readability
    if H[2, 2] != 0:
        H = H / H[2, 2]
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pairs", nargs="*", type=float, help="Sequence of x y u v ...")
    ap.add_argument("--csv", type=str, help="CSV file with x,y,u,v columns", default=None)
    args = ap.parse_args()

    pts_xy = []
    pts_uv = []
    if args.csv:
        import csv

        with open(args.csv, "r", newline="") as f:
            for row in csv.reader(f):
                if not row or row[0].strip().startswith("#"):
                    continue
                if len(row) < 4:
                    continue
                x, y, u, v = map(float, row[:4])
                pts_xy.append((x, y))
                pts_uv.append((u, v))
    elif args.pairs:
        vals = args.pairs
        if len(vals) % 4 != 0:
            print("--pairs must be a multiple of 4 (x y u v ...)", file=sys.stderr)
            sys.exit(2)
        for i in range(0, len(vals), 4):
            x, y, u, v = vals[i : i + 4]
            pts_xy.append((x, y))
            pts_uv.append((u, v))
    else:
        print("Provide --pairs or --csv", file=sys.stderr)
        sys.exit(2)

    if len(pts_xy) < 4:
        print("Need at least 4 point pairs", file=sys.stderr)
        sys.exit(2)

    H = dlt_homography(pts_xy, pts_uv)
    flat = H.reshape(-1)
    print("Homography H (row-major):")
    np.set_printoptions(precision=6, suppress=True)
    print(flat)
    print()
    print("HUD params snippet:")
    print("projection:")
    print("  mode: \"homography\"")
    print("  homography: [" + ", ".join(f"{v:.6f}" for v in flat) + "]")


if __name__ == "__main__":
    main()

