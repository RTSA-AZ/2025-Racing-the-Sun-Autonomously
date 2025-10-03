#!/usr/bin/env python3
import argparse, sys
from pathlib import Path
import cv2, numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from roi_centerline import detect_edges  # we only need edges


# ---------- utilities ----------
def make_trackbar(win, name, init, maxv):
    cv2.createTrackbar(name, win, int(init), int(maxv), lambda v: None)
    cv2.setTrackbarPos(name, win, int(init))


def get_trackbar(win, name):
    return cv2.getTrackbarPos(name, win)


def percent_to_px(pct, total):
    return int(np.clip(pct / 100.0 * total, 0, total - 1))


def polygon_mask(shape, points):
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.fillPoly(mask, [np.array(points, dtype=np.int32)], 255)
    return mask


def draw_points(img, pts, color, radius=3, step=1):
    if pts is None:
        return
    for i in range(0, len(pts), step):
        cv2.circle(img, tuple(pts[i]), radius, color, -1)


def draw_polyline(img, pts, color, thickness=2):
    if pts is None or len(pts) < 2:
        return
    for i in range(1, len(pts)):
        cv2.line(img, tuple(pts[i - 1]), tuple(pts[i]), color, thickness)


def draw_direction_arrows(img, center_pts, hop=8, thickness=2, tip=0.35):
    if center_pts is None or len(center_pts) < (hop + 1):
        return
    for i in range(0, len(center_pts) - hop, hop):
        cv2.arrowedLine(
            img,
            tuple(center_pts[i]),
            tuple(center_pts[i + hop]),
            (0, 0, 255),
            thickness,
            tipLength=tip,
        )


def build_roi_from_trackbars(win, w, h):
    tlx = get_trackbar(win, "TL_x%")
    tly = get_trackbar(win, "TL_y%")
    trx = get_trackbar(win, "TR_x%")
    try_ = get_trackbar(win, "TR_y%")
    brx = get_trackbar(win, "BR_x%")
    bry = get_trackbar(win, "BR_y%")
    blx = get_trackbar(win, "BL_x%")
    bly = get_trackbar(win, "BL_y%")
    pts_pct = [(tlx, tly), (trx, try_), (brx, bry), (blx, bly)]
    return [(percent_to_px(x, w), percent_to_px(y, h)) for (x, y) in pts_pct]


# ---------- bottom-seeded road mask & robust centerline ----------
def seeded_road_mask(edges, close_iters=2, seed_x=None, seed_y=None):
    # interior (non-edge) fill
    inv = cv2.bitwise_not(edges)  # 255 where non-edge
    if close_iters > 0:
        kernel = np.ones((3, 3), np.uint8)
        inv = cv2.morphologyEx(
            inv, cv2.MORPH_CLOSE, kernel, iterations=int(close_iters)
        )
    h, w = inv.shape
    sx = w // 2 if seed_x is None else int(np.clip(seed_x, 0, w - 1))
    sy = h - 5 if seed_y is None else int(np.clip(seed_y, 0, h - 1))
    ff = inv.copy()
    mask = np.zeros((h + 2, w + 2), np.uint8)
    cv2.floodFill(
        ff, mask, (sx, sy), 128, loDiff=5, upDiff=5, flags=cv2.FLOODFILL_MASK_ONLY
    )
    ffmask = (mask[1:-1, 1:-1] != 0).astype(np.uint8) * 255  # 255 where filled interior
    return ffmask  # interior only (edges are NOT included yet)


def raw_lane_lines_from_edges(
    edges, road_mask=None, y_step=2, min_gap_px=10, prev_center=None, jump_px=None
):
    h, w = edges.shape
    left, right, center = [], [], []
    for y in range(0, h, y_step):
        row = edges[y]
        if road_mask is not None:
            row = cv2.bitwise_and(row, road_mask[y])  # keep edges inside expanded mask
        xs = np.flatnonzero(row)
        if xs.size < 2:
            continue
        xL, xR = int(xs[0]), int(xs[-1])
        if (xR - xL) < min_gap_px:
            continue
        xC = (xL + xR) // 2
        if (
            prev_center is not None
            and jump_px is not None
            and abs(xC - prev_center) > jump_px
        ):
            continue
        left.append([xL, y])
        right.append([xR, y])
        center.append([xC, y])
        prev_center = xC

    def arr(lst):
        return np.array(lst, dtype=np.int32) if lst else None

    return arr(left), arr(right), arr(center)


def median_filter_centers(C, win=9, jump_px=80):
    if C is None or len(C) < 3:
        return C
    xs = C[:, 0].astype(np.float32)
    ys = C[:, 1]
    k = int(max(3, win | 1))  # odd
    pad = k // 2
    xpad = np.pad(xs, (pad, pad), mode="edge")
    xmed = np.empty_like(xs)
    for i in range(len(xs)):
        xmed[i] = np.median(xpad[i : i + k])
    ok = np.abs(xs - xmed) <= float(jump_px)
    C2 = np.column_stack([xmed, ys]).astype(np.int32)
    return C2[ok] if np.any(ok) else None


# ------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description="ROI/edge/centerline tuner (seeded mask + robust CL)"
    )
    ap.add_argument("--video", required=True)
    ap.add_argument("--fps", type=int, default=15)
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print(f"Cannot open video: {args.video}")
        sys.exit(1)
    ret, frame = cap.read()
    if not ret:
        print("Empty video")
        sys.exit(1)
    h, w = frame.shape[:2]
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

    win = "ROI Tuner"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, min(1280, w), min(720, h))
    cv2.namedWindow("Edge Debug", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Edge Debug", 480, 270)
    cv2.namedWindow("Road Mask", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Road Mask", 480, 270)

    # ROI defaults
    make_trackbar(win, "TL_x%", 0, 100)
    make_trackbar(win, "TL_y%", 57, 100)
    make_trackbar(win, "TR_x%", 100, 100)
    make_trackbar(win, "TR_y%", 57, 100)
    make_trackbar(win, "BR_x%", 100, 100)
    make_trackbar(win, "BR_y%", 100, 100)
    make_trackbar(win, "BL_x%", 0, 100)
    make_trackbar(win, "BL_y%", 100, 100)

    # Edge defaults
    make_trackbar(win, "method (0=c,1=s)", 0, 1)
    make_trackbar(win, "canny_low", 0, 255)
    make_trackbar(win, "canny_high", 122, 255)
    make_trackbar(win, "blur_idx(0..20)", 2, 20)
    make_trackbar(win, "dilate_iters", 7, 10)

    # Raw extraction + viz
    make_trackbar(win, "raw_y_step", 5, 20)
    make_trackbar(win, "raw_min_gap", 60, 200)
    make_trackbar(win, "arrow_hop", 5, 40)

    # Seed mask + robustness
    make_trackbar(win, "use_seed_mask (0/1)", 1, 1)
    make_trackbar(win, "mask_close", 0, 10)
    make_trackbar(win, "mask_expand", 4, 40)
    make_trackbar(win, "seed_y_off", 5, 60)
    make_trackbar(win, "center_med_win", 5, 21)
    make_trackbar(win, "center_jump_px", 96, 240)

    playing = True
    frame_idx = 0

    while True:
        if playing:
            ret, frame = cap.read()
            if not ret:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                continue
            frame_idx += 1

        show = frame.copy()

        # ROI
        pts_use = build_roi_from_trackbars(win, w, h)
        cv2.polylines(show, [np.array(pts_use, np.int32)], True, (0, 255, 255), 2)
        mask_roi = polygon_mask(frame.shape, pts_use)
        roi = cv2.bitwise_and(frame, frame, mask=mask_roi)
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        # Edge params
        method = "canny" if get_trackbar(win, "method (0=c,1=s)") == 0 else "sobel"
        bidx = get_trackbar(win, "blur_idx(0..20)")
        blur_ksize = 3 + 2 * int(bidx)
        canny_low = get_trackbar(win, "canny_low")
        canny_high = max(canny_low + 10, get_trackbar(win, "canny_high"))
        dilate_iters = get_trackbar(win, "dilate_iters")
        edges = detect_edges(
            gray,
            method=method,
            canny_low=canny_low,
            canny_high=canny_high,
            blur_ksize=blur_ksize,
            dilate_iters=dilate_iters,
        )
        cv2.imshow("Edge Debug", edges)

        # Seeded road mask
        road_mask = None
        if get_trackbar(win, "use_seed_mask (0/1)") == 1:
            close_iters = max(0, get_trackbar(win, "mask_close"))
            expand_iters = max(0, get_trackbar(win, "mask_expand"))  # include edges
            seed_y_off = max(0, get_trackbar(win, "seed_y_off"))
            seed_x = w // 2
            seed_y = h - 1 - seed_y_off

            rm_interior = seeded_road_mask(
                edges, close_iters=close_iters, seed_x=seed_x, seed_y=seed_y
            )
            # expand interior so boundary edges fall inside mask
            if expand_iters > 0:
                kernel = np.ones((3, 3), np.uint8)
                rm_expanded = cv2.dilate(rm_interior, kernel, iterations=expand_iters)
            else:
                rm_expanded = rm_interior
            road_mask = cv2.bitwise_and(rm_expanded, mask_roi)
            cv2.imshow("Road Mask", road_mask)
        else:
            cv2.imshow("Road Mask", np.zeros_like(edges))

        # Blue edge tint overlay
        e3 = np.zeros_like(show)
        e3[:, :, 0] = edges
        show = cv2.addWeighted(show, 1.0, e3, 0.6, 0)

        # Extract lanes within mask & build centerline
        y_step = max(1, get_trackbar(win, "raw_y_step"))
        min_gap = max(5, get_trackbar(win, "raw_min_gap"))
        jump_px = max(10, get_trackbar(win, "center_jump_px"))
        L, R, C = raw_lane_lines_from_edges(
            edges,
            road_mask=road_mask,
            y_step=y_step,
            min_gap_px=min_gap,
            prev_center=None,
            jump_px=jump_px,
        )

        C_f = median_filter_centers(
            C, win=max(3, get_trackbar(win, "center_med_win") | 1), jump_px=jump_px
        )

        # Draw
        draw_points(show, L, (0, 255, 0), radius=3, step=1)
        draw_points(show, R, (255, 0, 255), radius=3, step=1)
        draw_polyline(show, L, (0, 180, 0), thickness=2)
        draw_polyline(show, R, (180, 0, 180), thickness=2)
        if C_f is not None and len(C_f) > 1:
            draw_points(show, C_f, (0, 0, 255), radius=2, step=1)
            draw_polyline(show, C_f, (0, 0, 255), thickness=2)
            draw_direction_arrows(
                show,
                C_f,
                hop=max(2, get_trackbar(win, "arrow_hop")),
                thickness=2,
                tip=0.35,
            )

        # HUD
        roi_str = "; ".join([f"{x/w:.2f}w,{y/h:.2f}h" for (x, y) in pts_use])
        cv2.putText(
            show,
            f"frame {frame_idx}",
            (10, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2,
        )
        cv2.putText(
            show,
            f"roi: {roi_str}",
            (10, 46),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
        )

        cv2.imshow(win, show)
        key = cv2.waitKey(int(1000 / max(1, args.fps))) & 0xFF
        if key in (27, ord("q")):
            break
        elif key == ord(" "):
            playing = not playing
        elif key == ord("n"):
            playing = False
            frame_idx += 1
            ret, frame = cap.read()
            if not ret:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
        elif key == ord("p"):
            playing = False
            pos = max(0, int(cap.get(cv2.CAP_PROP_POS_FRAMES)) - 2)
            cap.set(cv2.CAP_PROP_POS_FRAMES, pos)
        elif key == ord("c"):
            print(f"ROI polygon: {roi_str}")
        elif key == ord("r"):
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            frame_idx = 0

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
