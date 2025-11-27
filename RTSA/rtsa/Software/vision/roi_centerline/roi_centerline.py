#!/usr/bin/env python3
import argparse, cv2, numpy as np
from pathlib import Path


def polygon_mask(shape, points):
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.fillPoly(mask, [np.array(points, dtype=np.int32)], 255)
    return mask


def detect_edges(
    gray, method="canny", canny_low=80, canny_high=160, blur_ksize=5, dilate_iters=0
):
    k = blur_ksize if blur_ksize % 2 == 1 else max(3, blur_ksize - 1)
    g = cv2.GaussianBlur(gray, (k, k), 0)
    if method.lower() == "sobel":
        sx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
        sy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
        mag = cv2.magnitude(sx, sy)
        mag = cv2.convertScaleAbs(mag)
        # simple threshold; could use OTSU
        _, edges = cv2.threshold(mag, 50, 255, cv2.THRESH_BINARY)
    else:
        edges = cv2.Canny(g, canny_low, canny_high, L2gradient=True)
    if dilate_iters:
        edges = cv2.dilate(
            edges, np.ones((3, 3), np.uint8), iterations=int(dilate_iters)
        )
    return edges


def centerline_from_edges(edges):
    # For each row, take leftmost and rightmost edge pixel; midpoint is centerline x.
    h, w = edges.shape
    xs = []
    ys = []
    for y in range(h):
        row = edges[y]
        xs_idx = np.flatnonzero(row)
        if xs_idx.size < 2:
            continue
        x_left, x_right = xs_idx[0], xs_idx[-1]
        if (x_right - x_left) < 10:
            continue
        xs.append((x_left + x_right) // 2)
        ys.append(y)
    if not xs:
        return None
    pts = np.column_stack([xs, ys]).astype(np.int32)
    return pts


def homography_pixels_to_feet(frame_shape, track_width_ft=36.0):
    # Simple scale model; assumes ROI spans full lane width near bottom of frame.
    h, w = frame_shape[:2]
    px_width_near = int(w * 0.9)  # conservative; tweak per camera
    ft_per_px = track_width_ft / px_width_near
    return ft_per_px


def process_frame(frame, roi_poly=None, draw=True, ft_per_px=None, edge_params=None):
    if roi_poly is not None:
        mask = polygon_mask(frame.shape, roi_poly)
        roi = cv2.bitwise_and(frame, frame, mask=mask)
    else:
        roi = frame
        mask = np.full(frame.shape[:2], 255, dtype=np.uint8)

    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    edge_params = edge_params or {}
    edges = detect_edges(gray, **edge_params)
    edges_for_vis = cv2.dilate(edges, np.ones((3, 3), np.uint8), iterations=1)
    cl = centerline_from_edges(edges)

    out = frame.copy() if draw else None
    if draw:
        # draw ROI
        if roi_poly is not None:
            cv2.polylines(
                out, [np.array(roi_poly, dtype=np.int32)], True, (0, 255, 255), 2
            )
        # draw edges with blue tint
        e3 = np.zeros_like(out)
        e3[:, :, 0] = edges  # blue channel
        out = cv2.addWeighted(out, 1.0, e3, 0.6, 0)
        # draw centerline
        if cl is not None and cl.shape[0] > 1:
            for p in cl[::10]:
                cv2.circle(out, tuple(p), 2, (0, 0, 255), -1)
    length_ft = None
    if cl is not None and ft_per_px is not None and cl.shape[0] > 1:
        # crude arc length in feet
        diffs = np.diff(cl, axis=0)
        pix_len = np.sum(np.sqrt((diffs**2).sum(axis=1)))
        length_ft = pix_len * ft_per_px
    return out, edges, cl, length_ft


def sliding_centerline(edges, n_windows=12, margin=60, minpix=40, bottom_frac=0.5):
    h, w = edges.shape
    # histogram of bottom region
    hist = np.sum(edges[int(h * (1 - bottom_frac)) :, :], axis=0)
    midpoint = w // 2
    leftx_base = int(np.argmax(hist[:midpoint])) if hist[:midpoint].size else 0
    rightx_base = (
        int(np.argmax(hist[midpoint:]) + midpoint) if hist[midpoint:].size else w - 1
    )

    window_height = max(1, h // n_windows)
    nonzero = edges.nonzero()
    nonzeroy = np.array(nonzero[0])
    nonzerox = np.array(nonzero[1])

    leftx_current = leftx_base
    rightx_current = rightx_base
    left_lane_inds = []
    right_lane_inds = []

    for win in range(n_windows):
        win_y_low = h - (win + 1) * window_height
        win_y_high = h - win * window_height
        win_xleft_low = max(0, leftx_current - margin)
        win_xleft_high = min(w, leftx_current + margin)
        win_xright_low = max(0, rightx_current - margin)
        win_xright_high = min(w, rightx_current + margin)

        good_left = (
            (nonzeroy >= win_y_low)
            & (nonzeroy < win_y_high)
            & (nonzerox >= win_xleft_low)
            & (nonzerox < win_xleft_high)
        ).nonzero()[0]
        good_right = (
            (nonzeroy >= win_y_low)
            & (nonzeroy < win_y_high)
            & (nonzerox >= win_xright_low)
            & (nonzerox < win_xright_high)
        ).nonzero()[0]
        left_lane_inds.append(good_left)
        right_lane_inds.append(good_right)

        if len(good_left) > minpix:
            leftx_current = int(np.mean(nonzerox[good_left]))
        if len(good_right) > minpix:
            rightx_current = int(np.mean(nonzerox[good_right]))

    left_lane_inds = (
        np.concatenate(left_lane_inds) if len(left_lane_inds) else np.array([])
    )
    right_lane_inds = (
        np.concatenate(right_lane_inds) if len(right_lane_inds) else np.array([])
    )
    if left_lane_inds.size == 0 or right_lane_inds.size == 0:
        return None

    leftx = nonzerox[left_lane_inds]
    lefty = nonzeroy[left_lane_inds]
    rightx = nonzerox[right_lane_inds]
    righty = nonzeroy[right_lane_inds]

    if leftx.size < 100 or rightx.size < 100:
        return None

    # Fit a 2nd order polynomial x = a*y^2 + b*y + c
    left_fit = np.polyfit(lefty, leftx, 2)
    right_fit = np.polyfit(righty, rightx, 2)
    ys = np.arange(0, h, 10)
    xs_left = left_fit[0] * ys**2 + left_fit[1] * ys + left_fit[2]
    xs_right = right_fit[0] * ys**2 + right_fit[1] * ys + right_fit[2]

    pts = []
    for y, xl, xr in zip(ys, xs_left, xs_right):
        if xr - xl > 10:
            xmid = int((xl + xr) / 2)
            pts.append([xmid, int(y)])
    if not pts:
        return None
    return np.array(pts, dtype=np.int32)


def lane_fits(edges, n_windows=12, margin=60, minpix=40, bottom_frac=0.5):
    """Return (left_fit, right_fit) polynomials (x = a*y^2 + b*y + c) or (None, None)."""
    h, w = edges.shape
    hist = np.sum(edges[int(h * (1 - bottom_frac)) :, :], axis=0)
    midpoint = w // 2
    leftx_base = int(np.argmax(hist[:midpoint])) if hist[:midpoint].size else 0
    rightx_base = (
        int(np.argmax(hist[midpoint:]) + midpoint) if hist[midpoint:].size else w - 1
    )

    window_height = max(1, h // n_windows)
    nonzero = edges.nonzero()
    nonzeroy = np.array(nonzero[0])
    nonzerox = np.array(nonzero[1])

    leftx_current = leftx_base
    rightx_current = rightx_base
    left_lane_inds = []
    right_lane_inds = []

    for win in range(n_windows):
        win_y_low = h - (win + 1) * window_height
        win_y_high = h - win * window_height
        win_xleft_low = max(0, leftx_current - margin)
        win_xleft_high = min(w, leftx_current + margin)
        win_xright_low = max(0, rightx_current - margin)
        win_xright_high = min(w, rightx_current + margin)

        good_left = (
            (nonzeroy >= win_y_low)
            & (nonzeroy < win_y_high)
            & (nonzerox >= win_xleft_low)
            & (nonzerox < win_xleft_high)
        ).nonzero()[0]
        good_right = (
            (nonzeroy >= win_y_low)
            & (nonzeroy < win_y_high)
            & (nonzerox >= win_xright_low)
            & (nonzerox < win_xright_high)
        ).nonzero()[0]
        left_lane_inds.append(good_left)
        right_lane_inds.append(good_right)

        if len(good_left) > minpix:
            leftx_current = int(np.mean(nonzerox[good_left]))
        if len(good_right) > minpix:
            rightx_current = int(np.mean(nonzerox[good_right]))

    left_lane_inds = (
        np.concatenate(left_lane_inds) if len(left_lane_inds) else np.array([])
    )
    right_lane_inds = (
        np.concatenate(right_lane_inds) if len(right_lane_inds) else np.array([])
    )
    if left_lane_inds.size == 0 or right_lane_inds.size == 0:
        return None, None
    leftx = nonzerox[left_lane_inds]
    lefty = nonzeroy[left_lane_inds]
    rightx = nonzerox[right_lane_inds]
    righty = nonzeroy[right_lane_inds]
    if leftx.size < 100 or rightx.size < 100:
        return None, None
    left_fit = np.polyfit(lefty, leftx, 2)
    right_fit = np.polyfit(righty, rightx, 2)
    return left_fit, right_fit


def _band_peak_centers(edges, y0, y1):
    """Return (left_peak_x, right_peak_x, center_x) for an edge band between rows [y0,y1)."""
    h, w = edges.shape
    y0 = max(0, min(h - 1, int(y0)))
    y1 = max(0, min(h, int(y1)))
    if y1 <= y0:
        return None, None, w // 2
    band = edges[y0:y1, :]
    hist = np.sum(band, axis=0)
    mid = w // 2
    left_peak = int(np.argmax(hist[:mid])) if hist[:mid].size else None
    right_peak = int(np.argmax(hist[mid:]) + mid) if hist[mid:].size else None
    if left_peak is None and right_peak is None:
        return None, None, w // 2
    if left_peak is None:
        center = right_peak - 100
    elif right_peak is None:
        center = left_peak + 100
    else:
        center = int((left_peak + right_peak) / 2)
    return left_peak, right_peak, center


def auto_roi_from_edges(
    frame,
    edge_params,
    roi_top=0.64,
    roi_bottom=1.0,
    roi_top_width=0.70,
    roi_bottom_width=1.0,
):
    """Estimate a slanted trapezoid ROI based on edge peaks in top/bottom bands.
    Returns a polygon list of (x,y) points (clockwise)."""
    h, w = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    edges = detect_edges(gray, **(edge_params or {}))
    y_top = int(h * roi_top)
    y_bottom = int(h * roi_bottom)
    # bottom band: last 15% of image
    by0 = int(h * 0.85)
    by1 = h
    _, _, center_bottom = _band_peak_centers(edges, by0, by1)
    # band around y_top
    ty0 = max(0, y_top - int(0.05 * h))
    ty1 = min(h, y_top + int(0.02 * h))
    _, _, center_top = _band_peak_centers(edges, ty0, ty1)
    shift = int(center_top - center_bottom)
    top_center_x = int((w // 2) + shift)
    bottom_center_x = w // 2

    top_half = int((w * roi_top_width) / 2)
    bottom_half = int((w * roi_bottom_width) / 2)
    tl = (max(0, top_center_x - top_half), y_top)
    tr = (min(w - 1, top_center_x + top_half), y_top)
    br = (min(w - 1, bottom_center_x + bottom_half), y_bottom)
    bl = (max(0, bottom_center_x - bottom_half), y_bottom)
    return [tl, tr, br, bl]


def fit_center_poly(pts, order=2):
    ys = pts[:, 1]
    xs = pts[:, 0]
    if len(xs) < (order + 1):
        return None
    return np.polyfit(ys, xs, order)


def draw_center_from_fit(img, fit, y_step=10, color=(0, 0, 255)):
    h = img.shape[0]
    ys = np.arange(0, h, y_step)
    xs = (fit[0] * ys**2 + fit[1] * ys + fit[2]).astype(int)
    for x, y in zip(xs, ys):
        cv2.circle(img, (int(x), int(y)), 2, color, -1)


def sample_fit_points(fit, h, y_step=10):
    """Return Nx2 int points along polynomial fit x(y) over image height."""
    ys = np.arange(0, h, y_step).astype(np.int32)
    xs = (fit[0] * ys**2 + fit[1] * ys + fit[2]).astype(np.int32)
    return np.column_stack((xs, ys))


def draw_polyline(img, pts, color, thickness=2):
    """Draw connected segments through pts."""
    if pts is None or len(pts) < 2:
        return
    for i in range(1, len(pts)):
        cv2.line(img, tuple(pts[i - 1]), tuple(pts[i]), color, thickness)


def draw_direction_arrows(img, center_pts, hop=4, thickness=2, tip=0.35):
    """
    Draw small arrows along centerline in the forward direction.
    hop controls spacing; larger hop => fewer arrows.
    """
    if center_pts is None or len(center_pts) < (hop + 1):
        return
    for i in range(0, len(center_pts) - hop, hop):
        p0 = tuple(center_pts[i])
        p1 = tuple(center_pts[i + hop])
        cv2.arrowedLine(img, p0, p1, (0, 0, 255), thickness, tipLength=tip)


def process_video(
    in_path,
    out_dir,
    roi_poly=None,
    track_width_ft=36.0,
    sample_every=15,
    limit_frames=None,
    write_video_path=None,
    video_fps=10,
    write_edges_path=None,
    edge_params=None,
    use_sliding=False,
    n_windows=12,
    margin=60,
    minpix=40,
    ema_alpha=0.4,
    auto_roi=False,
    roi_top=0.64,
    roi_bottom=1.0,
    roi_top_width=0.70,
    roi_bottom_width=1.0,
    auto_roi_track=False,
    roi_update_every=12,
    roi_ema=0.7,
    roi_pad=5,
):
    cap = cv2.VideoCapture(str(in_path))
    assert cap.isOpened(), f"Cannot open {in_path}"
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    frame_idx = 0
    cl_csv = open(Path(out_dir) / "centerline.csv", "w")
    cl_csv.write("frame,x_px,y_px\n")

    ret, frame0 = cap.read()
    assert ret, "Empty video"
    ft_per_px = homography_pixels_to_feet(frame0.shape, track_width_ft)
    # If auto ROI requested and no manual roi provided, compute once from first frame
    if auto_roi and roi_poly is None:
        roi_poly = auto_roi_from_edges(
            frame0,
            edge_params,
            roi_top=roi_top,
            roi_bottom=roi_bottom,
            roi_top_width=roi_top_width,
            roi_bottom_width=roi_bottom_width,
        )
    # restart from beginning including first frame processed
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
    prev_roi = None

    vw = None
    evw = None
    if write_video_path:
        # We'll lazily init VideoWriter on first processed frame when we know size
        write_video_path = str(write_video_path)
    if write_edges_path:
        write_edges_path = str(write_edges_path)

    prev_fit = None
    while True:
        ret, frame = cap.read()
        if not ret:
            break
        if limit_frames and frame_idx >= limit_frames:
            break
        if frame_idx % sample_every == 0:
            vis, edges, cl, _ = process_frame(
                frame, roi_poly, draw=True, ft_per_px=ft_per_px, edge_params=edge_params
            )

            # 1) Try sliding-window centerline if requested
            if use_sliding:
                cl_sw = sliding_centerline(
                    edges, n_windows=n_windows, margin=margin, minpix=minpix
                )
                if cl_sw is not None:
                    cl = cl_sw

            # 2) Always attempt lane fits (used for drawing explicit lane lines)
            lf, rf = lane_fits(edges, n_windows=n_windows, margin=margin, minpix=minpix)

            # Draw fitted left/right lane lines as solid colored curves
            h_vis = vis.shape[0]
            if lf is not None:
                left_pts = sample_fit_points(lf, h_vis, y_step=10)
                draw_polyline(
                    vis, left_pts, color=(0, 255, 0), thickness=2
                )  # left lane = green
            else:
                left_pts = None

            if rf is not None:
                right_pts = sample_fit_points(rf, h_vis, y_step=10)
                draw_polyline(
                    vis, right_pts, color=(255, 0, 255), thickness=2
                )  # right lane = magenta
            else:
                right_pts = None

            # 3) If we have both lane fits, derive a centerline from their midpoints
            if (
                left_pts is not None
                and right_pts is not None
                and len(left_pts) == len(right_pts)
            ):
                mid_pts = ((left_pts[:, 0] + right_pts[:, 0]) // 2).astype(np.int32)
                cl_from_fits = np.column_stack([mid_pts, left_pts[:, 1]]).astype(
                    np.int32
                )
                # If sliding didn't produce cl, use the fit-based midline
                if cl is None:
                    cl = cl_from_fits

            # 4) Temporal smoothing of the centerline via quadratic fit; draw red points + arrows
            if cl is not None and cl.shape[0] > 5:
                fit = fit_center_poly(cl, order=2)
                if fit is not None:
                    if prev_fit is None:
                        prev_fit = fit
                    else:
                        fit = ema_alpha * fit + (1 - ema_alpha) * prev_fit
                        prev_fit = fit

                    # redraw smoothed centerline as red dotted points
                    draw_center_from_fit(vis, fit, y_step=10, color=(0, 0, 255))

                    # and overlay forward direction arrows (“next moves”)
                    smoothed_pts = sample_fit_points(fit, h_vis, y_step=10)
                    draw_direction_arrows(
                        vis, smoothed_pts, hop=4, thickness=2, tip=0.35
                    )

            # 5) CSV logging remains the raw point samples (cl) so analysis is consistent
            if cl is not None:
                for x, y in cl:
                    cl_csv.write(f"{frame_idx},{x},{y}\n")

            # Adaptive ROI tracking from lane fits
            if auto_roi_track and (
                frame_idx % max(1, sample_every * roi_update_every) == 0
            ):
                lf, rf = lane_fits(
                    edges, n_windows=n_windows, margin=margin, minpix=minpix
                )
                if lf is not None and rf is not None:
                    y_t = int(vis.shape[0] * roi_top)
                    y_b = int(vis.shape[0] * roi_bottom)
                    # Evaluate fits
                    x_lt = int(lf[0] * y_t**2 + lf[1] * y_t + lf[2]) + roi_pad
                    x_rt = int(rf[0] * y_t**2 + rf[1] * y_t + rf[2]) - roi_pad
                    x_lb = int(lf[0] * y_b**2 + lf[1] * y_b + lf[2]) + roi_pad
                    x_rb = int(rf[0] * y_b**2 + rf[1] * y_b + rf[2]) - roi_pad
                    h, w = vis.shape[:2]
                    # clamp and validate
                    x_lt = int(np.clip(x_lt, 0, w - 1))
                    x_rt = int(np.clip(x_rt, 0, w - 1))
                    x_lb = int(np.clip(x_lb, 0, w - 1))
                    x_rb = int(np.clip(x_rb, 0, w - 1))
                    if (
                        x_rt - x_lt > 20
                        and x_rb - x_lb > 20
                        and 0 <= y_t < h
                        and 0 < y_b <= h
                    ):
                        new_roi = np.array(
                            [[x_lt, y_t], [x_rt, y_t], [x_rb, y_b], [x_lb, y_b]],
                            dtype=np.float32,
                        )
                        if prev_roi is None:
                            prev_roi = new_roi
                        else:
                            new_roi = roi_ema * new_roi + (1 - roi_ema) * prev_roi
                            prev_roi = new_roi
                        roi_poly = [(int(x), int(y)) for x, y in new_roi]
            cv2.imwrite(str(Path(out_dir) / f"frame_{frame_idx:06d}.jpg"), vis)
            if write_video_path is not None:
                if vw is None:
                    h, w = vis.shape[:2]
                    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                    vw = cv2.VideoWriter(
                        write_video_path, fourcc, float(video_fps), (w, h)
                    )
                vw.write(vis)
            if write_edges_path is not None:
                if evw is None:
                    h, w = edges.shape[:2]
                    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                    evw = cv2.VideoWriter(
                        write_edges_path, fourcc, float(video_fps), (w, h)
                    )
                # write as grayscale
                evw.write(cv2.cvtColor(edges, cv2.COLOR_GRAY2BGR))
            if cl is not None:
                for x, y in cl:
                    cl_csv.write(f"{frame_idx},{x},{y}\n")
        frame_idx += 1
    cl_csv.close()
    cap.release()
    if vw is not None:
        vw.release()
    if evw is not None:
        evw.release()


def parse_poly(poly_str, width, height):
    # "x1,y1;x2,y2;..." with percentages allowed like "0.1w,0.8h"
    pts = []
    for token in poly_str.split(";"):
        x_s, y_s = token.split(",")

        def val(s, total):
            s = s.strip()
            if s.endswith("w"):
                return float(s[:-1]) * width
            if s.endswith("h"):
                return float(s[:-1]) * height
            if s.endswith("%"):
                return float(s[:-1]) * 0.01 * total
            return float(s)

        pts.append((int(val(x_s, width)), int(val(y_s, height))))
    return pts


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument(
        "--roi", help='polygon like "0.1w,0.7h; 0.9w,0.7h; 1.0w,1.0h; 0.0w,1.0h"'
    )
    ap.add_argument("--track_width_ft", type=float, default=36.0)
    ap.add_argument("--sample_every", type=int, default=15)
    ap.add_argument("--limit_frames", type=int)
    ap.add_argument(
        "--write_video",
        help="Optional path to write annotated MP4 (e.g., annotated.mp4)",
    )
    ap.add_argument(
        "--video_fps", type=int, default=10, help="FPS for annotated video output"
    )
    ap.add_argument(
        "--write_edges", help="Optional path to write raw edges MP4 (e.g., edges.mp4)"
    )
    ap.add_argument("--edge_method", choices=["canny", "sobel"], default="canny")
    ap.add_argument("--canny_low", type=int, default=80)
    ap.add_argument("--canny_high", type=int, default=160)
    ap.add_argument("--blur_ksize", type=int, default=5)
    ap.add_argument("--dilate_iters", type=int, default=0)
    ap.add_argument(
        "--use_sliding",
        action="store_true",
        help="Use sliding-window tracker for lane edges",
    )
    ap.add_argument("--n_windows", type=int, default=12)
    ap.add_argument("--margin", type=int, default=60)
    ap.add_argument("--minpix", type=int, default=40)
    ap.add_argument(
        "--ema_alpha",
        type=float,
        default=0.4,
        help="EMA factor for temporal smoothing of centerline (0-1)",
    )
    # Auto-ROI options
    ap.add_argument(
        "--auto_roi",
        action="store_true",
        help="Auto-tilt/position ROI from first frame edges if --roi not provided",
    )
    ap.add_argument(
        "--roi_top", type=float, default=0.64, help="Top Y fraction for auto ROI (0-1)"
    )
    ap.add_argument(
        "--roi_bottom",
        type=float,
        default=1.0,
        help="Bottom Y fraction for auto ROI (0-1)",
    )
    ap.add_argument(
        "--roi_top_width",
        type=float,
        default=0.70,
        help="Top width fraction of frame width for auto ROI",
    )
    ap.add_argument(
        "--roi_bottom_width",
        type=float,
        default=1.0,
        help="Bottom width fraction of frame width for auto ROI",
    )
    # Adaptive ROI tracking options
    ap.add_argument(
        "--auto_roi_track",
        action="store_true",
        help="Adapt ROI to lane fits every N frames",
    )
    ap.add_argument("--roi_update_every", type=int, default=12)
    ap.add_argument(
        "--roi_ema", type=float, default=0.7, help="EMA for ROI updates (0-1)"
    )
    ap.add_argument(
        "--roi_pad",
        type=int,
        default=5,
        help="Pixels to shrink inside lane edges for ROI",
    )
    args = ap.parse_args()

    # Peek first frame for ROI parsing
    cap = cv2.VideoCapture(args.video)
    ret, fr = cap.read()
    cap.release()
    assert ret, "Cannot read first frame"
    roi_poly = parse_poly(args.roi, fr.shape[1], fr.shape[0]) if args.roi else None

    edge_params = dict(
        method=args.edge_method,
        canny_low=args.canny_low,
        canny_high=args.canny_high,
        blur_ksize=args.blur_ksize,
        dilate_iters=args.dilate_iters,
    )

    process_video(
        args.video,
        args.out,
        roi_poly,
        args.track_width_ft,
        args.sample_every,
        args.limit_frames,
        write_video_path=(
            Path(args.out) / Path(args.write_video) if args.write_video else None
        ),
        video_fps=args.video_fps,
        write_edges_path=(
            Path(args.out) / Path(args.write_edges) if args.write_edges else None
        ),
        edge_params=edge_params,
        use_sliding=args.use_sliding,
        n_windows=args.n_windows,
        margin=args.margin,
        minpix=args.minpix,
        ema_alpha=args.ema_alpha,
        auto_roi=args.auto_roi,
        roi_top=args.roi_top,
        roi_bottom=args.roi_bottom,
        roi_top_width=args.roi_top_width,
        roi_bottom_width=args.roi_bottom_width,
        auto_roi_track=args.auto_roi_track,
        roi_update_every=args.roi_update_every,
        roi_ema=args.roi_ema,
        roi_pad=args.roi_pad,
    )
