#!/usr/bin/env python3
import argparse, sys
from pathlib import Path
import cv2, numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from artifact_archive.RTSA.rtsa.Software.vision.roi_centerline.roi_centerline import detect_edges  # we only need edges


# ---------- utilities ----------
def make_trackbar(win, name, init, maxv):
    cv2.createTrackbar(name, win, int(init), int(maxv), lambda v: None)
    cv2.setTrackbarPos(name, win, int(init))


def get_trackbar(win, name):
    return cv2.getTrackbarPos(name, win)


def set_trackbar(win, name, val):
    try:
        cv2.setTrackbarPos(name, win, int(val))
    except Exception:
        pass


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


def center_from_mask_rows(mask, y_step=2, min_gap_px=10):
    """Compute centerline purely from interior mask by scanning rows.
    Robust when true edges are out of view or cluttered.
    """
    h, w = mask.shape
    left, right, center = [], [], []
    for y in range(0, h, max(1, int(y_step))):
        row = mask[y]
        xs = np.flatnonzero(row)
        if xs.size == 0:
            continue
        xL, xR = int(xs[0]), int(xs[-1])
        if (xR - xL) < int(min_gap_px):
            # When mask fills ROI (very wide track), still accept but enforce a minimum gap of 1
            if (xR - xL) <= 0:
                continue
        xC = (xL + xR) // 2
        left.append([xL, y]); right.append([xR, y]); center.append([xC, y])
    def arr(lst):
        return np.array(lst, dtype=np.int32) if lst else None
    return arr(left), arr(right), arr(center)


def filter_small_components(edges, min_area=0):
    if min_area <= 0:
        return edges
    n, labels, stats, _ = cv2.connectedComponentsWithStats(edges, connectivity=8, ltype=cv2.CV_32S)
    out = np.zeros_like(edges)
    for i in range(1, n):  # skip background 0
        if stats[i, cv2.CC_STAT_AREA] >= int(min_area):
            out[labels == i] = 255
    return out


# ---------------- HSV color helpers ----------------
def hsv_color_mask(bgr_img, h_lo, h_hi, s_lo, s_hi, v_lo, v_hi):
    hsv = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2HSV)
    # OpenCV Hue range 0..179
    h_lo = int(max(0, min(179, h_lo)))
    h_hi = int(max(0, min(179, h_hi)))
    s_lo = int(max(0, min(255, s_lo)))
    s_hi = int(max(0, min(255, s_hi)))
    v_lo = int(max(0, min(255, v_lo)))
    v_hi = int(max(0, min(255, v_hi)))
    if h_lo <= h_hi:
        mask1 = cv2.inRange(hsv, (h_lo, s_lo, v_lo), (h_hi, s_hi, v_hi))
        return mask1
    else:
        # wrap-around on hue
        m1 = cv2.inRange(hsv, (0, s_lo, v_lo), (h_hi, s_hi, v_hi))
        m2 = cv2.inRange(hsv, (h_lo, s_lo, v_lo), (179, s_hi, v_hi))
        return cv2.bitwise_or(m1, m2)


def learn_hsv_band(bgr_img, band_top_pct=85, band_h_pct=10, k=2.0):
    """Compute HSV mean/std from a horizontal band; return threshold ranges."""
    h, w = bgr_img.shape[:2]
    y0 = int(h * (band_top_pct / 100.0))
    y1 = int(min(h, y0 + h * (band_h_pct / 100.0)))
    if y0 >= y1:
        y0 = max(0, h - 20); y1 = h
    roi = bgr_img[y0:y1, :]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV).reshape(-1, 3)
    mean = hsv.mean(axis=0)
    std = hsv.std(axis=0) + 1e-6
    lo = np.maximum([0, 0, 0], (mean - k * std)).astype(np.int32)
    hi = np.minimum([179, 255, 255], (mean + k * std)).astype(np.int32)
    return int(lo[0]), int(hi[0]), int(lo[1]), int(hi[1]), int(lo[2]), int(hi[2])


# ---------------- Preprocessing (contrast/saturation/shadows) ----------------
def apply_pre_adjustments(bgr_img, contrast_100=0, saturation_100=0, shadows_100=0):
    """Apply adjustments before processing.
    - contrast_100: [-100,100], 0 raw. Alpha=(c+100)/100, around mid-gray (128).
    - saturation_100: [-100,100], 0 raw. Factor=(s+100)/100 on HSV S channel.
    - shadows_100: [-100,100], 0 raw. Gamma=1 - shadows/200 on HSV V channel.
    """
    img = bgr_img.astype(np.float32)
    # Contrast around mid-gray
    alpha = max(0.0, (contrast_100 + 100) / 100.0)  # 0..2
    img = 128.0 + alpha * (img - 128.0)
    img = np.clip(img, 0, 255).astype(np.uint8)

    # HSV adjustments
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    s_factor = max(0.0, (saturation_100 + 100) / 100.0)  # 0..2
    hsv[:,:,1] = np.clip(hsv[:,:,1].astype(np.float32) * s_factor, 0, 255).astype(np.uint8)
    # Shadows via gamma on V channel (gamma<1 brightens)
    gamma = 1.0 - (shadows_100 / 200.0)
    gamma = max(0.1, min(3.0, gamma))
    v = hsv[:,:,2].astype(np.float32) / 255.0
    v = np.power(v, gamma)
    hsv[:,:,2] = np.clip(v * 255.0, 0, 255).astype(np.uint8)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


# ---------------- Autotune helpers ----------------
def center_quality(C, w, h):
    if C is None or len(C) < 12:
        return 0.0, 0.0, 1e9
    ys = C[:, 1].astype(np.float32)
    xs = C[:, 0].astype(np.float32)
    # coverage fraction along height
    cov = float((ys.max() - ys.min()) / max(1.0, (h - 1)))
    # quadratic fit residual
    try:
        fit = np.polyfit(ys, xs, 2)
        xs_hat = fit[0] * ys ** 2 + fit[1] * ys + fit[2]
        rmse = float(np.sqrt(np.mean((xs - xs_hat) ** 2)) / max(1.0, w))
    except Exception:
        rmse = 1.0
    # score: prefer high coverage and low residual
    score = 0.7 * cov + 0.3 * (1.0 - min(1.0, rmse * 2.0))
    return score, cov, rmse


def pipeline_once(frame, mask_roi, params):
    # Build ROI view
    roi = cv2.bitwise_and(frame, frame, mask=mask_roi)
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    # Edges
    edges = detect_edges(
        gray,
        method=params.get('method', 'canny'),
        canny_low=params.get('canny_low', 50),
        canny_high=params.get('canny_high', 150),
        blur_ksize=params.get('blur_ksize', 5),
        dilate_iters=params.get('dilate_iters', 5),
    )
    kv = params.get('open_vert', 0)
    if kv > 0:
        kvert = np.ones((kv, 1), np.uint8)
        edges = cv2.morphologyEx(edges, cv2.MORPH_OPEN, kvert)
    min_area = params.get('edge_min_area', 0)
    if min_area > 0:
        edges = filter_small_components(edges, min_area)

    # Seed mask
    road_mask = None
    if params.get('use_seed', True):
        close_iters = params.get('mask_close', 1)
        expand_iters = params.get('mask_expand', 10)
        h, w = edges.shape
        seed_y_off = params.get('seed_y_off', 10)
        rm_interior = seeded_road_mask(edges, close_iters=close_iters, seed_x=w // 2, seed_y=h - 1 - seed_y_off)
        if expand_iters > 0:
            kernel = np.ones((3, 3), np.uint8)
            rm_expanded = cv2.dilate(rm_interior, kernel, iterations=expand_iters)
        else:
            rm_expanded = rm_interior
        road_mask = cv2.bitwise_and(rm_expanded, mask_roi)

    # Color mask
    color_mask = None
    if params.get('use_color', False):
        if params.get('auto_color', True):
            hlo, hhi, slo, shi, vlo, vhi = learn_hsv_band(
                roi,
                band_top_pct=params.get('band_top', 85),
                band_h_pct=params.get('band_h', 10),
                k=params.get('color_k', 2.0),
            )
        else:
            hlo, hhi = params.get('H_lo', 0), params.get('H_hi', 179)
            slo, shi = params.get('S_lo', 0), params.get('S_hi', 120)
            vlo, vhi = params.get('V_lo', 40), params.get('V_hi', 255)
        color_mask = hsv_color_mask(roi, hlo, hhi, slo, shi, vlo, vhi)
        op = params.get('color_open', 1)
        if op > 0:
            k3 = np.ones((op, op), np.uint8)
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_OPEN, k3)
        color_mask = cv2.bitwise_and(color_mask, mask_roi)

    # Combine masks
    if road_mask is None and color_mask is not None:
        road_mask = color_mask
    elif road_mask is not None and color_mask is not None:
        if params.get('mask_or', True):
            road_mask = cv2.bitwise_or(road_mask, color_mask)
        else:
            road_mask = cv2.bitwise_and(road_mask, color_mask)

    # Centerline
    if params.get('center_mode_mask', True) and road_mask is not None:
        _, _, C = center_from_mask_rows(road_mask, y_step=params.get('y_step', 6), min_gap_px=params.get('min_gap', 80))
    else:
        _, _, C = raw_lane_lines_from_edges(
            edges,
            road_mask=road_mask,
            y_step=params.get('y_step', 6),
            min_gap_px=params.get('min_gap', 80),
            prev_center=None,
            jump_px=params.get('jump_px', 96),
        )
    return edges, road_mask, C


def autotune(frame, pts_use, ctrl_win):
    h, w = frame.shape[:2]
    mask_roi = polygon_mask(frame.shape, pts_use)
    # Build a small candidate list; prioritize mask+color approach
    base = dict(center_mode_mask=True, use_color=True, auto_color=True, mask_or=True,
                band_top=88, band_h=12, color_k=2.4, color_open=2,
                use_seed=True, mask_close=2, mask_expand=14, seed_y_off=12,
                method='canny', canny_low=60, canny_high=160, blur_ksize=7, dilate_iters=6,
                open_vert=8, edge_min_area=500, y_step=6, min_gap=80, jump_px=96)
    cands = [base]
    # Slight variants
    for kk in (2.0, 2.6, 3.0):
        p = base.copy(); p['color_k'] = kk; cands.append(p)
    for exp in (10, 18, 24):
        p = base.copy(); p['mask_expand'] = exp; cands.append(p)
    for ov in (6, 10):
        p = base.copy(); p['open_vert'] = ov; cands.append(p)
    # Fallback to edge-only if needed
    edge_fallback = base.copy(); edge_fallback.update(dict(center_mode_mask=False, use_color=False, use_seed=True))
    for low, high in ((40,120),(80,200)):
        q = edge_fallback.copy(); q['canny_low']=low; q['canny_high']=high; cands.append(q)

    best = None; best_score = -1.0
    for params in cands:
        _, _, C = pipeline_once(frame, mask_roi, params)
        score, cov, rmse = center_quality(C, w, h)
        if score > best_score:
            best_score = score; best = params
        if best_score > 0.80:  # good enough
            break

    # Apply best back to the UI trackbars
    if best is None:
        return False
    set_trackbar(ctrl_win, "center_mode (0=edge,1=mask)", 1 if best.get('center_mode_mask', True) else 0)
    set_trackbar(ctrl_win, "use_color_mask(0/1)", 1 if best.get('use_color', False) else 0)
    set_trackbar(ctrl_win, "auto_color(0/1)", 1 if best.get('auto_color', True) else 0)
    set_trackbar(ctrl_win, "band_top%", best.get('band_top', 88))
    set_trackbar(ctrl_win, "band_h%", best.get('band_h', 12))
    set_trackbar(ctrl_win, "color_k*0.1", int(best.get('color_k', 2.4) * 10))
    set_trackbar(ctrl_win, "color_open", best.get('color_open', 2))
    set_trackbar(ctrl_win, "mask_combine(0=AND,1=OR)", 1 if best.get('mask_or', True) else 0)
    set_trackbar(ctrl_win, "use_seed_mask (0/1)", 1 if best.get('use_seed', True) else 0)
    set_trackbar(ctrl_win, "mask_close", best.get('mask_close', 2))
    set_trackbar(ctrl_win, "mask_expand", best.get('mask_expand', 14))
    set_trackbar(ctrl_win, "seed_y_off", best.get('seed_y_off', 12))
    set_trackbar(ctrl_win, "method (0=c,1=s)", 0 if best.get('method','canny')=='canny' else 1)
    set_trackbar(ctrl_win, "canny_low", best.get('canny_low', 60))
    set_trackbar(ctrl_win, "canny_high", best.get('canny_high', 160))
    set_trackbar(ctrl_win, "blur_idx(0..20)", max(0, (best.get('blur_ksize',7)-3)//2))
    set_trackbar(ctrl_win, "dilate_iters", best.get('dilate_iters',6))
    set_trackbar(ctrl_win, "open_vert(0..15)", best.get('open_vert',8))
    set_trackbar(ctrl_win, "edge_min_area", best.get('edge_min_area',500))
    return True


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


# ---------- fallback helpers for left boundary ----------
def left_edge_from_mask(mask, y_step=2):
    if mask is None:
        return None
    h, w = mask.shape
    pts = []
    step = max(1, int(y_step))
    for y in range(0, h, step):
        row = mask[y]
        xs = np.flatnonzero(row)
        if xs.size == 0:
            continue
        pts.append([int(xs[0]), y])
    return np.array(pts, dtype=np.int32) if pts else None


def smooth_polyline(pts, win=7):
    if pts is None or len(pts) < 3:
        return pts
    k = max(3, int(win) | 1)  # odd window
    kernel = np.ones(k, dtype=np.float32) / float(k)
    xs = pts[:, 0].astype(np.float32)
    pad = k // 2
    xs_pad = np.pad(xs, (pad, pad), mode="edge")
    xs_smooth = np.convolve(xs_pad, kernel, mode="valid")
    ys = pts[:, 1].astype(np.int32)
    sm = np.column_stack([xs_smooth, ys]).astype(np.int32)
    return sm


def _interp_x_at_y(poly_pts, ys):
    if poly_pts is None or len(poly_pts) < 2:
        return None
    pts = np.array(poly_pts, dtype=np.float32)
    order = np.argsort(pts[:, 1])
    pts = pts[order]
    unique_y, uniq_idx = np.unique(pts[:, 1], return_index=True)
    if unique_y.size < 2:
        return None
    xs_unique = pts[uniq_idx, 0]
    return np.interp(
        ys, unique_y, xs_unique, left=np.nan, right=np.nan
    )


def _roi_bounds_for_y(ys, tl, tr, br, bl):
    ys = np.asarray(ys, dtype=np.float32)
    tlx, tly = tl
    trx, try_ = tr
    brx, bry = br
    blx, bly = bl
    denom_left = max(1.0, float(bly - tly))
    denom_right = max(1.0, float(bry - try_))
    t_left = np.clip((ys - tly) / denom_left, 0.0, 1.0)
    t_right = np.clip((ys - try_) / denom_right, 0.0, 1.0)
    x_left = tlx + t_left * (blx - tlx)
    x_right = trx + t_right * (brx - trx)
    return x_left, x_right


def _polyline_normals(points):
    pts = np.array(points, dtype=np.float32)
    if len(pts) < 2:
        return None
    diffs = np.zeros_like(pts, dtype=np.float32)
    diffs[1:-1] = pts[2:] - pts[:-2]
    diffs[0] = pts[1] - pts[0]
    diffs[-1] = pts[-1] - pts[-2]
    normals = np.column_stack([diffs[:, 1], -diffs[:, 0]])
    norm = np.linalg.norm(normals, axis=1, keepdims=True) + 1e-6
    normals /= norm
    return normals


def projected_path_from_left_edge(
    left_pts,
    right_pts,
    offset_m,
    road_w_m,
    roi_pts,
    min_width_px=8.0,
    guard_px=3.0,
    smooth_win=11,
):
    """
    Offset the detected left edge by a physical distance, expressed as a
    fraction of the measured lane width (falling back to ROI width).
    """
    if left_pts is None or len(left_pts) < 3:
        return None
    road_w_m = max(0.1, float(road_w_m))
    tl, tr, br, bl = roi_pts
    pts = np.array(left_pts, dtype=np.float32)
    order = np.argsort(pts[:, 1])
    pts = pts[order]
    ys = pts[:, 1]
    x_left_roi, x_right_roi = _roi_bounds_for_y(ys, tl, tr, br, bl)
    roi_width = np.maximum(x_right_roi - x_left_roi, min_width_px)

    rx_interp = (
        _interp_x_at_y(right_pts, ys) if right_pts is not None else None
    )
    if rx_interp is not None:
        lane_width = rx_interp - pts[:, 0]
        lane_width = np.where(
            (lane_width > min_width_px) & np.isfinite(lane_width),
            lane_width,
            np.nan,
        )
    else:
        lane_width = np.full_like(roi_width, np.nan)

    if np.any(np.isfinite(lane_width)):
        valid_idx = np.flatnonzero(np.isfinite(lane_width))
        interp_vals = np.interp(
            np.arange(len(lane_width)), valid_idx, lane_width[valid_idx]
        )
        width_px = interp_vals
    else:
        width_px = roi_width.copy()

    width_px = np.where(np.isfinite(width_px), width_px, roi_width)
    width_px = np.clip(width_px, min_width_px, roi_width + 20.0)

    offset_frac = np.clip(float(offset_m) / road_w_m, 0.0, 0.98)
    offset_px = offset_frac * width_px
    xs = pts[:, 0] + offset_px
    xs = np.clip(xs, x_left_roi + guard_px, x_right_roi - guard_px)
    shifted = np.column_stack([xs, ys]).astype(np.int32)
    shifted = smooth_polyline(shifted, win=smooth_win)
    shifted[:, 0] = np.clip(
        shifted[:, 0], x_left_roi + guard_px, x_right_roi - guard_px
    )
    return shifted


# ------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description="ROI/edge/centerline tuner (seeded mask + robust CL)"
    )
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--video", help="Path to a video file to tune against.")
    src.add_argument("--image", help="Path to a single image to tune against.")
    ap.add_argument("--fps", type=int, default=15)
    args = ap.parse_args()

    image_mode = args.image is not None
    cap = None
    if image_mode:
        frame = cv2.imread(args.image)
        if frame is None:
            print(f"Cannot load image: {args.image}")
            sys.exit(1)
    else:
        cap = cv2.VideoCapture(args.video)
        if not cap.isOpened():
            print(f"Cannot open video: {args.video}")
            sys.exit(1)
        ret, frame = cap.read()
        if not ret:
            print("Empty video")
            sys.exit(1)
        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
    h, w = frame.shape[:2]

    win_img = "ROI Tuner"
    win_ctrl = "Controls"
    cv2.namedWindow(win_img, cv2.WINDOW_NORMAL)
    cv2.namedWindow(win_ctrl, cv2.WINDOW_NORMAL)
    # Layout: image on left, controls narrow on right
    img_w = min(900, w); img_h = min(560, h)
    cv2.resizeWindow(win_img, img_w, img_h)
    # Wider controls window so full slider names are visible
    cv2.resizeWindow(win_ctrl, 640, img_h)
    try:
        cv2.moveWindow(win_img, 50, 50); cv2.moveWindow(win_ctrl, 50 + img_w + 10, 50)
    except Exception:
        pass
    cv2.namedWindow("Edge Debug", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Edge Debug", 480, 270)
    cv2.namedWindow("Road Mask", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Road Mask", 480, 270)

    # ROI defaults
    make_trackbar(win_ctrl, "TL_x%", 0, 100)
    make_trackbar(win_ctrl, "TL_y%", 57, 100)
    make_trackbar(win_ctrl, "TR_x%", 100, 100)
    make_trackbar(win_ctrl, "TR_y%", 57, 100)
    make_trackbar(win_ctrl, "BR_x%", 100, 100)
    make_trackbar(win_ctrl, "BR_y%", 100, 100)
    make_trackbar(win_ctrl, "BL_x%", 0, 100)
    make_trackbar(win_ctrl, "BL_y%", 100, 100)

    # Edge defaults
    make_trackbar(win_ctrl, "method (0=c,1=s)", 0, 1)
    make_trackbar(win_ctrl, "canny_low", 0, 255)
    make_trackbar(win_ctrl, "canny_high", 80, 255)
    make_trackbar(win_ctrl, "blur_idx(0..20)", 5, 20)
    make_trackbar(win_ctrl, "dilate_iters", 3, 10)
    make_trackbar(win_ctrl, "open_vert(0..15)", 0, 15)   # crack suppression (vertical)
    make_trackbar(win_ctrl, "edge_min_area", 0, 2000)   # remove tiny edge blobs

    # Color helpers (HSV)
    make_trackbar(win_ctrl, "use_color_mask(0/1)", 1, 1)
    make_trackbar(win_ctrl, "auto_color(0/1)", 0, 1)
    make_trackbar(win_ctrl, "band_top%", 85, 100)
    make_trackbar(win_ctrl, "band_h%", 11, 40)
    make_trackbar(win_ctrl, "color_k*0.1", 20, 60)
    make_trackbar(win_ctrl, "H_lo", 179, 179)
    make_trackbar(win_ctrl, "H_hi", 179, 179)
    make_trackbar(win_ctrl, "S_lo", 255, 255)
    make_trackbar(win_ctrl, "S_hi", 255, 255)
    make_trackbar(win_ctrl, "V_lo", 255, 255)
    make_trackbar(win_ctrl, "V_hi", 255, 255)
    make_trackbar(win_ctrl, "color_open", 1, 10)
    make_trackbar(win_ctrl, "mask_combine(0=AND,1=OR)", 1, 1)

    # Raw extraction + viz
    make_trackbar(win_ctrl, "raw_y_step", 5, 20)
    make_trackbar(win_ctrl, "raw_min_gap", 60, 200)
    make_trackbar(win_ctrl, "arrow_hop", 7, 40)
    make_trackbar(win_ctrl, "center_mode (0=edge,1=mask)", 1, 1)
    # Left-edge offset path controls (units scaled by 10 for precision)
    make_trackbar(win_ctrl, "offset_right_m*10", 0, 200)    # start on left edge
    make_trackbar(win_ctrl, "road_width_m*10", 34, 400)     # 3.4 m default
    # Pre-processing sliders tuned for sunlit track imagery
    make_trackbar(win_ctrl, "pre_contrast(-100..100)", 106, 200)    # +6 contrast
    make_trackbar(win_ctrl, "pre_saturation(-100..100)", 200, 200)  # 200 -> +100
    make_trackbar(win_ctrl, "pre_shadows(-100..100)", 200, 200)     # 200 -> +100

    # Seed mask + robustness
    make_trackbar(win_ctrl, "use_seed_mask (0/1)", 1, 1)
    make_trackbar(win_ctrl, "mask_close", 0, 10)
    make_trackbar(win_ctrl, "mask_expand", 35, 40)
    make_trackbar(win_ctrl, "seed_y_off", 16, 60)
    make_trackbar(win_ctrl, "center_med_win", 21, 21)
    make_trackbar(win_ctrl, "center_jump_px", 240, 240)
    make_trackbar(win_ctrl, "fallback_left_offset_px(-100..100)", 0, 200)

    base_frame = frame.copy() if image_mode else None
    playing = False if image_mode else True
    frame_idx = 0

    while True:
        if image_mode:
            frame = base_frame.copy()
            frame_idx = 0
        elif playing:
            ret, frame = cap.read()
            if not ret:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                continue
            frame_idx += 1

        # Read pre-processing sliders (0..200 mapped to -100..100)
        pc = get_trackbar(win_ctrl, "pre_contrast(-100..100)") - 100
        ps = get_trackbar(win_ctrl, "pre_saturation(-100..100)") - 100
        psh= get_trackbar(win_ctrl, "pre_shadows(-100..100)") - 100

        # Apply adjustments to the full frame so the live picture changes immediately
        frame_adj = apply_pre_adjustments(frame, contrast_100=pc, saturation_100=ps, shadows_100=psh)
        show = frame_adj.copy()

        # ROI for processing (on adjusted image)
        pts_use = build_roi_from_trackbars(win_ctrl, w, h)
        cv2.polylines(show, [np.array(pts_use, np.int32)], True, (0, 255, 255), 2)
        mask_roi = polygon_mask(frame.shape, pts_use)
        roi = cv2.bitwise_and(frame_adj, frame_adj, mask=mask_roi)
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        # Edge params
        method = "canny" if get_trackbar(win_ctrl, "method (0=c,1=s)") == 0 else "sobel"
        bidx = get_trackbar(win_ctrl, "blur_idx(0..20)")
        blur_ksize = 3 + 2 * int(bidx)
        canny_low = get_trackbar(win_ctrl, "canny_low")
        canny_high = max(canny_low + 10, get_trackbar(win_ctrl, "canny_high"))
        dilate_iters = get_trackbar(win_ctrl, "dilate_iters")
        edges = detect_edges(
            gray,
            method=method,
            canny_low=canny_low,
            canny_high=canny_high,
            blur_ksize=blur_ksize,
            dilate_iters=dilate_iters,
        )
        # Optional vertical opening to suppress thin crack-like edges
        kv = max(0, get_trackbar(win_ctrl, "open_vert(0..15)"))
        if kv > 0:
            kvert = np.ones((kv, 1), np.uint8)
            edges = cv2.morphologyEx(edges, cv2.MORPH_OPEN, kvert)
        # Remove tiny edge components
        min_area = max(0, get_trackbar(win_ctrl, "edge_min_area"))
        if min_area > 0:
            edges = filter_small_components(edges, min_area=min_area)
        cv2.imshow("Edge Debug", edges)

        # Seeded road mask
        road_mask = None
        if get_trackbar(win_ctrl, "use_seed_mask (0/1)") == 1:
            close_iters = max(0, get_trackbar(win_ctrl, "mask_close"))
            expand_iters = max(0, get_trackbar(win_ctrl, "mask_expand"))  # include edges
            seed_y_off = max(0, get_trackbar(win_ctrl, "seed_y_off"))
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
        # Color mask (HSV)
        color_mask = None
        if get_trackbar(win_ctrl, "use_color_mask(0/1)") == 1:
            if get_trackbar(win_ctrl, "auto_color(0/1)") == 1:
                k = get_trackbar(win_ctrl, "color_k*0.1") / 10.0
                hlo,hhi,slo,shi,vlo,vhi = learn_hsv_band(
                    roi,
                    band_top_pct=get_trackbar(win_ctrl, "band_top%"),
                    band_h_pct=get_trackbar(win_ctrl, "band_h%"),
                    k=k,
                )
            else:
                hlo = get_trackbar(win_ctrl, "H_lo"); hhi = get_trackbar(win_ctrl, "H_hi")
                slo = get_trackbar(win_ctrl, "S_lo"); shi = get_trackbar(win_ctrl, "S_hi")
                vlo = get_trackbar(win_ctrl, "V_lo"); vhi = get_trackbar(win_ctrl, "V_hi")
            color_mask = hsv_color_mask(roi, hlo, hhi, slo, shi, vlo, vhi)
            op = max(0, get_trackbar(win_ctrl, "color_open"))
            if op > 0:
                k3 = np.ones((op, op), np.uint8)
                color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_OPEN, k3)
            color_mask = cv2.bitwise_and(color_mask, mask_roi)

        # Combine masks
        if road_mask is None and color_mask is not None:
            road_mask = color_mask
        elif road_mask is not None and color_mask is not None:
            if get_trackbar(win_ctrl, "mask_combine(0=AND,1=OR)") == 1:
                road_mask = cv2.bitwise_or(road_mask, color_mask)
            else:
                road_mask = cv2.bitwise_and(road_mask, color_mask)

        # Show mask window
        if road_mask is not None:
            cv2.imshow("Road Mask", road_mask)
        else:
            cv2.imshow("Road Mask", np.zeros_like(edges))

        # Blue edge tint overlay
        e3 = np.zeros_like(show)
        e3[:, :, 0] = edges
        show = cv2.addWeighted(show, 1.0, e3, 0.6, 0)

        # Extract lanes within mask & build centerline
        y_step = max(1, get_trackbar(win_ctrl, "raw_y_step"))
        min_gap = max(5, get_trackbar(win_ctrl, "raw_min_gap"))
        jump_px = max(10, get_trackbar(win_ctrl, "center_jump_px"))
        if get_trackbar(win_ctrl, "center_mode (0=edge,1=mask)") == 1 and road_mask is not None:
            L, R, C = center_from_mask_rows(
                road_mask,
                y_step=y_step,
                min_gap_px=min_gap,
            )
        else:
            L, R, C = raw_lane_lines_from_edges(
                edges,
                road_mask=road_mask,
                y_step=y_step,
                min_gap_px=min_gap,
                prev_center=None,
                jump_px=jump_px,
            )

        C_f = median_filter_centers(
            C, win=max(3, get_trackbar(win_ctrl, "center_med_win") | 1), jump_px=jump_px
        )

        min_left_pts = 12
        tl, tr, br, bl = pts_use
        tlx, tly = tl
        trx, try_ = tr
        brx, bry = br
        blx, bly = bl

        left_source = "detected" if L is not None and len(L) >= min_left_pts else "missing"
        fallback_offset_px = get_trackbar(
            win_ctrl, "fallback_left_offset_px(-100..100)"
        ) - 100

        if left_source != "detected":
            mask_for_left = road_mask if road_mask is not None else None
            if mask_for_left is not None:
                L_candidate = left_edge_from_mask(mask_for_left, y_step=y_step)
                if L_candidate is not None and len(L_candidate) >= min_left_pts:
                    L = L_candidate
                    left_source = "mask"
            if left_source != "detected":
                L_candidate = left_edge_from_mask(mask_roi, y_step=y_step)
                if L_candidate is not None and len(L_candidate) >= min_left_pts:
                    L = L_candidate
                    left_source = "roi"

        if L is not None:
            L = smooth_polyline(L, win=9)

            roi_height = max(1.0, float(bly - tly))
            trim_px = int(max(6.0, 0.04 * roi_height))
            valid_y_min = int(tly + trim_px)

            def first_dense_row(mask):
                if mask is None:
                    return None
                row_counts = (mask > 0).sum(axis=1)
                width = mask.shape[1]
                thresh = max(5, int(width * 0.05))
                dense_rows = np.where(row_counts > thresh)[0]
                if dense_rows.size == 0:
                    return None
                return int(dense_rows[0])

            y_dense = first_dense_row(road_mask if road_mask is not None else mask_roi)
            if y_dense is not None:
                valid_y_min = max(valid_y_min, y_dense + trim_px)

            if valid_y_min > tly:
                L = L[L[:, 1] >= valid_y_min]

            if len(L) >= min_left_pts and left_source != "detected" and fallback_offset_px != 0:
                ysL = L[:, 1].astype(np.float32)
                xsL = L[:, 0].astype(np.float32) + float(fallback_offset_px)
                denom_left = max(1.0, float(bly - tly))
                denom_right = max(1.0, float(bry - try_))
                t_left = np.clip((ysL - tly) / denom_left, 0.0, 1.0)
                t_right = np.clip((ysL - try_) / denom_right, 0.0, 1.0)
                x_left_roi = tlx + t_left * (blx - tlx)
                x_right_roi = trx + t_right * (brx - trx)
                xsL = np.clip(xsL, x_left_roi + 1.0, x_right_roi - 2.0)
                L = np.column_stack([xsL.astype(np.int32), ysL.astype(np.int32)])

            if len(L) < min_left_pts:
                L = None
                left_source_text = f"{left_source}(trim)"
            else:
                left_source_text = left_source
        else:
            left_source_text = "none"

        # Draw lanes
        draw_points(show, L, (0, 255, 0), radius=3, step=1)
        draw_points(show, R, (255, 0, 255), radius=3, step=1)
        draw_polyline(show, L, (0, 180, 0), thickness=2)
        draw_polyline(show, R, (180, 0, 180), thickness=2)

        # Left-edge projected path (preferred)
        C_off = None
        if L is not None and len(L) >= min_left_pts:
            offset_m = get_trackbar(win_ctrl, "offset_right_m*10") / 10.0
            road_w_m = max(0.1, get_trackbar(win_ctrl, "road_width_m*10") / 10.0)
            C_off = projected_path_from_left_edge(
                L,
                R,
                offset_m=offset_m,
                road_w_m=road_w_m,
                roi_pts=(tl, tr, br, bl),
            )

        # If we have offset path, draw it as the primary path
        if C_off is not None and len(C_off) > 1:
            draw_points(show, C_off, (0, 0, 255), radius=4, step=1)
            draw_polyline(show, C_off, (0, 0, 255), thickness=4)
            draw_direction_arrows(
                show,
                C_off,
                hop=max(2, get_trackbar(win_ctrl, "arrow_hop")),
                thickness=3,
                tip=0.35,
            )
        elif C_f is not None and len(C_f) > 1:
            # Fallback to classic mask/edge centerline
            draw_points(show, C_f, (0, 165, 255), radius=2, step=1)
            draw_polyline(show, C_f, (0, 165, 255), thickness=2)
            draw_direction_arrows(
                show,
                C_f,
                hop=max(2, get_trackbar(win_ctrl, "arrow_hop")),
                thickness=2,
                tip=0.35,
            )

        # HUD
        roi_str = "; ".join([f"{x/w:.2f}w,{y/h:.2f}h" for (x, y) in pts_use])
        # Annotate offset settings
        off_m = get_trackbar(win_ctrl, "offset_right_m*10")/10.0
        rdw_m = get_trackbar(win_ctrl, "road_width_m*10")/10.0
        frame_label = frame_idx if not image_mode else 0
        cv2.putText(
            show,
            f"frame {frame_label} | offset={off_m:.1f} m | road_w={rdw_m:.1f} m",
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
        cv2.putText(
            show,
            f"left_src: {left_source_text}",
            (10, 70),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (180, 255, 255),
            1,
        )

        cv2.imshow(win_img, show)
        key = cv2.waitKey(int(1000 / max(1, args.fps))) & 0xFF
        if key in (27, ord("q")):
            break
        elif key == ord(" "):
            playing = not playing
        elif key == ord("n"):
            if not image_mode and cap is not None:
                playing = False
                ret, next_frame = cap.read()
                if not ret:
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    frame_idx = 0
                else:
                    frame = next_frame
                    frame_idx += 1
        elif key == ord("p"):
            if not image_mode and cap is not None:
                playing = False
                pos = max(0, int(cap.get(cv2.CAP_PROP_POS_FRAMES)) - 2)
                cap.set(cv2.CAP_PROP_POS_FRAMES, pos)
        elif key == ord("c"):
            print(f"ROI polygon: {roi_str}")
        elif key == ord("r"):
            if not image_mode and cap is not None:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            frame_idx = 0


    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
