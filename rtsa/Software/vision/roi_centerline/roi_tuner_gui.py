#!/usr/bin/env python3
import argparse
import sys
from pathlib import Path
import cv2
import numpy as np

# Allow running directly from this folder
HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from roi_centerline import (
    detect_edges,
    sliding_centerline,
    fit_center_poly,
    draw_center_from_fit,
    lane_fits,
)


def make_trackbar(win, name, init, maxv):
    cv2.createTrackbar(name, win, int(init), int(maxv), lambda v: None)
    cv2.setTrackbarPos(name, win, int(init))


def get_trackbar(win, name):
    return cv2.getTrackbarPos(name, win)


def percent_to_px(pct, total):
    return int(np.clip(pct/100.0 * total, 0, total-1))


def build_roi_from_trackbars(win, w, h):
    # Order: TL, TR, BR, BL (each as %)
    tlx = get_trackbar(win, 'TL_x%')
    tly = get_trackbar(win, 'TL_y%')
    trx = get_trackbar(win, 'TR_x%')
    try_ = get_trackbar(win, 'TR_y%')
    brx = get_trackbar(win, 'BR_x%')
    bry = get_trackbar(win, 'BR_y%')
    blx = get_trackbar(win, 'BL_x%')
    bly = get_trackbar(win, 'BL_y%')

    pts_pct = [(tlx, tly), (trx, try_), (brx, bry), (blx, bly)]
    pts = [(percent_to_px(x, w), percent_to_px(y, h)) for (x,y) in pts_pct]
    return pts


def polygon_mask(shape, points):
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.fillPoly(mask, [np.array(points, dtype=np.int32)], 255)
    return mask


def main():
    ap = argparse.ArgumentParser(description='Interactive ROI/edge/centerline tuner')
    ap.add_argument('--video', required=True, help='Path to input video')
    ap.add_argument('--fps', type=int, default=15)
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print(f'Cannot open video: {args.video}')
        sys.exit(1)

    ret, frame = cap.read()
    if not ret:
        print('Empty video')
        sys.exit(1)
    h, w = frame.shape[:2]
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

    win = 'ROI Tuner'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, min(1280, w), min(720, h))

    # ROI trackbars (percentages)
    make_trackbar(win, 'TL_x%', 10, 100)
    make_trackbar(win, 'TL_y%', 64, 100)
    make_trackbar(win, 'TR_x%', 90, 100)
    make_trackbar(win, 'TR_y%', 64, 100)
    make_trackbar(win, 'BR_x%', 100, 100)
    make_trackbar(win, 'BR_y%', 100, 100)
    make_trackbar(win, 'BL_x%', 0, 100)
    make_trackbar(win, 'BL_y%', 100, 100)

    # Edge parameters
    # method: 0=canny, 1=sobel
    make_trackbar(win, 'method (0=c,1=s)', 1, 1)
    make_trackbar(win, 'canny_low', 40, 255)
    make_trackbar(win, 'canny_high', 120, 255)
    make_trackbar(win, 'blur_idx(0..6)', 2, 6)  # maps to [3,5,7,9,11,13,15]
    make_trackbar(win, 'dilate_iters', 1, 5)

    # Sliding window + smoothing
    make_trackbar(win, 'use_sliding (0/1)', 1, 1)
    make_trackbar(win, 'n_windows', 12, 24)
    make_trackbar(win, 'margin', 80, 200)
    make_trackbar(win, 'minpix', 40, 200)
    make_trackbar(win, 'ema_alpha(%)', 50, 100)
    make_trackbar(win, 'sample_every', 1, 5)
    make_trackbar(win, 'auto_roi_track(0/1)', 1, 1)
    make_trackbar(win, 'roi_update_every', 12, 60)
    make_trackbar(win, 'roi_ema(%)', 70, 100)
    make_trackbar(win, 'roi_top(%)', 66, 95)
    make_trackbar(win, 'roi_bottom(%)', 100, 100)
    make_trackbar(win, 'roi_pad(px)', 6, 40)

    playing = True
    frame_idx = 0
    prev_fit = None
    prev_roi = None
    blur_table = [3,5,7,9,11,13,15]

    while True:
        if playing:
            ret, frame = cap.read()
            if not ret:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                prev_fit = None
                continue
            frame_idx += 1

        show = frame.copy()
        manual_pts = build_roi_from_trackbars(win, w, h)

        method = 'canny' if get_trackbar(win, 'method (0=c,1=s)') == 0 else 'sobel'
        blur_ksize = blur_table[get_trackbar(win, 'blur_idx(0..6)')]
        canny_low = get_trackbar(win, 'canny_low')
        canny_high = max(canny_low+10, get_trackbar(win, 'canny_high'))
        dilate_iters = get_trackbar(win, 'dilate_iters')
        edge_params = dict(method=method, canny_low=canny_low, canny_high=canny_high,
                           blur_ksize=blur_ksize, dilate_iters=dilate_iters)

        # Choose ROI: manual or adaptive tracking
        pts_use = manual_pts
        if get_trackbar(win, 'auto_roi_track(0/1)') == 1 and (frame_idx % max(1, get_trackbar(win, 'roi_update_every')) == 0):
            mask_tmp = polygon_mask(frame.shape, manual_pts)
            roi_tmp = cv2.bitwise_and(frame, frame, mask=mask_tmp)
            gray_tmp = cv2.cvtColor(roi_tmp, cv2.COLOR_BGR2GRAY)
            edges_tmp = detect_edges(gray_tmp, **edge_params)
            lf, rf = lane_fits(edges_tmp,
                               n_windows=max(6, get_trackbar(win, 'n_windows')),
                               margin=max(10, get_trackbar(win, 'margin')),
                               minpix=max(10, get_trackbar(win, 'minpix')))
            if lf is not None and rf is not None:
                y_top = percent_to_px(get_trackbar(win, 'roi_top(%)'), h)
                y_bot = percent_to_px(get_trackbar(win, 'roi_bottom(%)'), h)
                pad = get_trackbar(win, 'roi_pad(px)')
                x_lt = int(lf[0]*y_top**2 + lf[1]*y_top + lf[2]) + pad
                x_rt = int(rf[0]*y_top**2 + rf[1]*y_top + rf[2]) - pad
                x_lb = int(lf[0]*y_bot**2 + lf[1]*y_bot + lf[2]) + pad
                x_rb = int(rf[0]*y_bot**2 + rf[1]*y_bot + rf[2]) - pad
                new_roi = np.array([[x_lt, y_top],[x_rt, y_top],[x_rb, y_bot],[x_lb, y_bot]], dtype=np.float32)
                new_roi[:,0] = np.clip(new_roi[:,0], 0, w-1)
                new_roi[:,1] = np.clip(new_roi[:,1], 0, h-1)
                if (new_roi[1,0]-new_roi[0,0] > 20) and (new_roi[2,0]-new_roi[3,0] > 20):
                    if prev_roi is None:
                        prev_roi = new_roi
                    else:
                        roi_ema = get_trackbar(win, 'roi_ema(%)')/100.0
                        prev_roi = roi_ema*new_roi + (1-roi_ema)*prev_roi
                    pts_use = [(int(x), int(y)) for x,y in prev_roi]

        # Draw and apply ROI
        cv2.polylines(show, [np.array(pts_use, np.int32)], True, (0,255,255), 2)
        mask = polygon_mask(frame.shape, pts_use)
        roi = cv2.bitwise_and(frame, frame, mask=mask)
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        edges = detect_edges(gray, **edge_params)

        # Blue edge overlay (strong)
        e3 = np.zeros_like(show)
        e3[:,:,0] = edges
        show = cv2.addWeighted(show, 1.0, e3, 0.6, 0)

        # Sliding-window centerline
        cl = None
        if get_trackbar(win, 'use_sliding (0/1)') == 1:
            n_windows = max(6, get_trackbar(win, 'n_windows'))
            margin = max(10, get_trackbar(win, 'margin'))
            minpix = max(10, get_trackbar(win, 'minpix'))
            cl = sliding_centerline(edges, n_windows=n_windows, margin=margin, minpix=minpix)

        # Temporal smoothing
        ema_alpha = get_trackbar(win, 'ema_alpha(%)')/100.0
        if cl is not None and cl.shape[0] > 5:
            fit = fit_center_poly(cl, order=2)
            if fit is not None:
                if prev_fit is None:
                    prev_fit = fit
                else:
                    fit = ema_alpha*fit + (1-ema_alpha)*prev_fit
                    prev_fit = fit
                draw_center_from_fit(show, fit, y_step=10, color=(0,0,255))

        # Render frame index and ROI string
        roi_str = '; '.join([f"{x/w:.2f}w,{y/h:.2f}h" for (x,y) in pts_use])
        cv2.putText(show, f"frame {frame_idx}", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,255), 2)
        cv2.putText(show, f"roi: {roi_str}", (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)
        if get_trackbar(win, 'auto_roi_track(0/1)') == 1:
            cv2.putText(show, "AUTO ROI", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,255), 2)

        cv2.imshow(win, show)
        key = cv2.waitKey(int(1000/max(1,args.fps))) & 0xFF
        if key == 27 or key == ord('q'):
            break
        elif key == ord(' '):
            playing = not playing
        elif key == ord('n'):
            playing = False
            frame_idx += 1
            ret, frame = cap.read()
            if not ret:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            prev_fit = None
        elif key == ord('p'):
            playing = False
            pos = max(0, int(cap.get(cv2.CAP_PROP_POS_FRAMES)) - 2)
            cap.set(cv2.CAP_PROP_POS_FRAMES, pos)
            prev_fit = None
        elif key == ord('c'):
            print(f"ROI polygon: {roi_str}")
        elif key == ord('r'):
            # restart
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            frame_idx = 0
            prev_fit = None

    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
