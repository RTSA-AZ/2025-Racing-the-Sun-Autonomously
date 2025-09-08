#!/usr/bin/env python3
"""
Interactive point picker to build (x,y in meters) ↔ (u,v in pixels) correspondences
for homography fitting, then compute H and print a YAML snippet for HUD.

Usage:
  python3 tools/calibrate_homography_gui.py --image <pano_image.png> \
      --output correspondences.csv

Controls:
  - Left click: add a pixel point (u,v) in order
  - 'u': undo last point
  - 'c': clear points
  - 'ENTER' or 'SPACE': finish picking and proceed
  - 'q' or 'ESC': quit without saving

After picking, the script will prompt for (x,y) ENU coordinates for each clicked
pixel in the terminal. When done, it writes a CSV (x,y,u,v) and prints the H
matrix and a YAML snippet for rts_hud params (homography mode).
"""
import argparse
import csv
import sys
from typing import List, Tuple

import cv2
import numpy as np


def dlt_homography(xy: List[Tuple[float, float]], uv: List[Tuple[float, float]]):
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
    _, _, Vt = np.linalg.svd(A)
    h = Vt[-1, :]
    H = h.reshape(3, 3)
    if H[2, 2] != 0:
        H = H / H[2, 2]
    return H


def pick_points(img_path: str) -> List[Tuple[int, int]]:
    points: List[Tuple[int, int]] = []
    img = cv2.imread(img_path, cv2.IMREAD_COLOR)
    if img is None:
        print(f"Could not read image: {img_path}", file=sys.stderr)
        sys.exit(2)

    disp = img.copy()
    win = "Pick Points (u,v). Keys: u=undo, c=clear, Enter=finish, q=quit"

    def redraw():
        nonlocal disp
        disp = img.copy()
        for i, (u, v) in enumerate(points):
            cv2.circle(disp, (u, v), 6, (0, 255, 255), -1)
            cv2.putText(
                disp,
                str(i + 1),
                (u + 8, v - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            points.append((x, y))
            redraw()

    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, on_mouse)
    redraw()

    while True:
        cv2.imshow(win, disp)
        key = cv2.waitKey(20) & 0xFF
        if key in (13, 32):  # Enter or Space
            break
        if key in (27, ord("q")):
            points = []
            break
        if key == ord("u") and points:
            points.pop()
            redraw()
        if key == ord("c"):
            points.clear()
            redraw()

    cv2.destroyWindow(win)
    return points


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True, help="Path to panorama image")
    ap.add_argument("--output", default="correspondences.csv", help="Output CSV path (x,y,u,v)")
    args = ap.parse_args()

    uv_pts = pick_points(args.image)
    if len(uv_pts) < 4:
        print("Need at least 4 points. Aborting.", file=sys.stderr)
        sys.exit(1)

    print("Enter ENU (x,y in meters) for each clicked pixel in order.")
    xy_pts: List[Tuple[float, float]] = []
    for i, (u, v) in enumerate(uv_pts, 1):
        while True:
            try:
                s = input(f"Point {i} at pixel (u={u}, v={v}). Enter x y: ").strip()
                x_str, y_str = s.split()
                x, y = float(x_str), float(y_str)
                xy_pts.append((x, y))
                break
            except Exception as e:
                print("Invalid input. Please enter two numbers, e.g., '12.3 4.56'.")

    # Write CSV
    with open(args.output, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["x", "y", "u", "v"])
        for (x, y), (u, v) in zip(xy_pts, uv_pts):
            w.writerow([x, y, u, v])
    print(f"Wrote correspondences to {args.output}")

    # Fit H and print YAML snippet
    H = dlt_homography(xy_pts, uv_pts)
    flat = H.reshape(-1)
    np.set_printoptions(precision=6, suppress=True)
    print("Homography H (row-major):", flat)
    print()
    print("HUD params snippet:")
    print("projection:")
    print("  mode: \"homography\"")
    print("  homography: [" + ", ".join(f"{v:.6f}" for v in flat) + "]")


if __name__ == "__main__":
    main()

