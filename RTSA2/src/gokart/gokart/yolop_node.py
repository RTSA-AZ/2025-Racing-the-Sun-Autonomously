#!/usr/bin/env python3
"""
Road + obstacle follower for the go-kart  (camera -> TensorRT YOLO26s-sem -> kart/steering_cmd)

v5: the segmentation model is YOLO26s-sem (Cityscapes, 19 classes). Every pixel gets a class,
so the node knows what is ROAD and what is a CAR, PERSON, POLE and so on.

  1. Class map        engine output -> one class id per pixel (the layout of the engine
                      output is detected at start-up and printed in the log).
  2. Road mask        pixels of the ROAD_CLASS_NAMES. Steering toward the BODY MASS of the road,
                      exactly as in v4: centroid dot per stripe, bigger stripes weigh more,
                      plus a push toward the side with more road (imbalance).
  3. Obstacle mask    pixels of the OBSTACLE_CLASS_NAMES (cars, people, bikes, poles, fences...).
                      A corridor straight ahead of the kart is checked. The more of it is
                      blocked (nearer = more weight), the harder the node steers AWAY from the
                      obstacle. A dead-center obstacle makes it pick the side with more road
                      and stay on that side for a moment (no left-right flip-flop).
                      v6: the camera loses the obstacle while steering away from it (limited
                      FOV), so the push is REMEMBERED for OBS_MEMORY_SEC (2.5 s) at the strongest
                      level seen, then faded out. While avoiding, the road term may not pull the
                      kart back toward the obstacle's side (the road behind it used to do that).
                      Corridor: top edge 15% lower, top and bottom widths +20%.
  4. Outlier gate    the follow point is tracked by an alpha-beta filter, so one bad frame
                      cannot move it.
  6. Stop sign (v6)   a 'traffic sign' blob that is mostly red is a stop sign. Once it is seen in
                      4 of 6 frames the kart drives on for SIGN_DELAY_SEC (3 s), sends 9999 for
                      SIGN_STOP_HOLD_SEC, then drives on and ignores signs for SIGN_COOLDOWN_SEC.
  5. Recovery         if the road is lost the node steers back toward where it last saw it,
                      and sends 9999 if the road is still missing after LOST_STOP_SEC.

Steering:  cmd = KP * (follow_x - 320) + K_IMBALANCE * imbalance + obstacle_push
Sign convention: positive steering = RIGHT.
"""
import glob
from collections import deque
import json
import os
import time
import traceback
import warnings

import cv2
import numpy as np
import rclpy
import serial
import tensorrt as trt
import torch
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Int32MultiArray, String

warnings.filterwarnings("ignore", category=UserWarning)

# ================================================================ MODEL / CLASSES
ENGINE_PATH = '~/ros2_ws/models/yolo26s-sem.engine'   # can be changed with  -p engine_path:=...
OUTPUT_TENSOR_NAME = ''     # '' = detect the class-map output automatically
INPUT_RGB = True            # Ultralytics models want RGB (OpenCV gives BGR)
LETTERBOX = True            # keep the picture's shape when the engine input is not square
PAD_VALUE = 114
CROP_TOP_FRAC = 0.40        # the top 40% of the picture (sky) is never decoded: saves time

# Cityscapes train ids, in the order the Ultralytics docs list them
CLASS_NAMES = ['road', 'sidewalk', 'building', 'wall', 'fence', 'pole', 'traffic light',
               'traffic sign', 'vegetation', 'terrain', 'sky', 'person', 'rider', 'car',
               'truck', 'bus', 'train', 'motorcycle', 'bicycle']
NUM_CLASSES = len(CLASS_NAMES)

ROAD_CLASS_NAMES = ('road',)        # add 'sidewalk' / 'terrain' only if the class log shows
                                    # that your asphalt is called that
OBSTACLE_CLASS_NAMES = ('wall', 'fence', 'pole', 'person', 'rider', 'car', 'truck', 'bus',
                        'train', 'motorcycle', 'bicycle', 'sidewalk', 'terrain')  # add 'sidewalk' only if your asphalt is called that


def make_lut(names, wanted):
    """Lookup table class id -> True/False, built from class NAMES (so it still works if
    the engine lists its classes in another order)."""
    lut = np.zeros(256, dtype=bool)
    for i, n in enumerate(names):
        if n in wanted:
            lut[i] = True
    return lut


def read_engine_file(path):
    """Returns (engine_bytes, metadata or None).
    An engine exported by Ultralytics starts with a small text header (4 bytes length +
    JSON with the class names). An engine built with trtexec has no header."""
    with open(path, 'rb') as f:
        n = int.from_bytes(f.read(4), 'little')
        if 0 < n < 1_000_000:
            try:
                meta = json.loads(f.read(n).decode('utf-8'))
                if isinstance(meta, dict):
                    return f.read(), meta
            except Exception:
                pass
        f.seek(0)
        return f.read(), None


def names_from_meta(meta):
    """Class names stored in an Ultralytics engine header, as a list (or None)."""
    names = (meta or {}).get('names')
    if isinstance(names, dict):
        return [names[k] for k in sorted(names, key=lambda k: int(k))]
    if isinstance(names, list):
        return list(names)
    return None


def imgmsg_to_bgr(msg):
    """sensor_msgs/Image -> BGR numpy picture (no cv_bridge needed inside the venv)."""
    ch = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4, 'mono8': 1}.get(msg.encoding)
    if ch is None:
        raise ValueError(f'unsupported image encoding {msg.encoding}')
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if msg.encoding == 'rgb8':
        return a[:, :, ::-1]
    if msg.encoding == 'bgra8':
        return a[:, :, :3]
    if msg.encoding == 'rgba8':
        return a[:, :, 2::-1]
    if msg.encoding == 'mono8':
        return np.repeat(a, 3, axis=2)
    return a


def bgr_to_imgmsg(img, header=None):
    msg = Image()
    if header is not None:
        msg.header = header
    msg.height, msg.width = int(img.shape[0]), int(img.shape[1])
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(img, dtype=np.uint8).tobytes()
    return msg


# ================================================================ GEOMETRY
FRAME_W = 640
FRAME_H = 640
CENTER_X = 320                         # straight ahead

BAND_NEAR_PX = 150                     # band edge closest to the kart (px above bottom)
BAND_FAR_PX = 350                      # band edge farthest from the kart
BAND_Y_TOP = FRAME_H - BAND_FAR_PX     # = 290
BAND_Y_BOT = FRAME_H - BAND_NEAR_PX    # = 490

NUM_STRIPES = 4
STRIPE_WEIGHTS = np.linspace(4.0, 1.0, NUM_STRIPES)   # far stripe first: far dots weigh more
MIN_DOTS = 2

# ================================================================ MASK CLEANUP
MASK_EMA_ALPHA = 0.4       # per-pixel blend; a new blob needs ~2 frames to appear / disappear
CLOSE_KERNEL = 11          # morphological close: fills small holes inside the road
MIN_COMP_AREA = 2500       # px in the band; smaller road blobs are ignored
MIN_STRIPE_PIXELS = 600    # a stripe needs this many road pixels to give a dot

# ================================================================ BODY-MASS STEERING
MASS_WEIGHTED = True
K_IMBALANCE = 170.0        # extra steering for fully one-sided road (imbalance = +-1)
IMBALANCE_DEADBAND = 0.05
IMBALANCE_ALPHA = 0.3

# ================================================================ OBSTACLE AVOIDANCE (camera)
OBS_Y_TOP = 297            # rows of the picture where obstacles are looked for
OBS_Y_BOT = 560            # (v6: top edge moved down 15% of the old height 250..560)
CORR_HALF_TOP = 72         # half width (px) of the corridor at the far end ...      (v6: 60 -> 72, +20%)
CORR_HALF_BOTTOM = 228     # ... and at the near end. TUNE: should match the kart's wheel tracks (190 -> 228, +20%)
OBS_EMA_ALPHA = 0.5        # per-pixel smoothing of the obstacle mask
OBS_ON_THREAT = 0.05       # share of the corridor that must be blocked to react
OBS_FULL_THREAT = 0.30     # share at which the push is at its maximum
OBS_CENTER_ZONE = 0.25     # obstacle within +-25% of the corridor half width = "dead center"
OBS_MIN_CMD = 60.0         # smallest push once an obstacle is in the corridor
OBS_MAX_CMD = 250.0        # strongest push
OBS_CMD_ALPHA = 0.35       # smoothing of the push between frames
OBS_COMMIT_SEC = 1.5       # keep the chosen side this long
OBS_MEMORY_SEC = 2.5       # v6: after the obstacle leaves the picture, keep pushing as if it were
                           #     still there for this long (the camera loses it while steering away)
OBS_FADE_SEC = 0.5         # ... then fade the push out over this long (no snap back)
OBS_MEMORY_GAIN = 1.0      # push while remembering = this x the strongest push seen for that obstacle
OBS_BLOCK_ROAD_PULL = True # while avoiding (live or remembered) the road term may not steer back
                           # toward the obstacle's side (the road behind the obstacle pulled the kart in)
OBS_STOP_ENABLED = False   # True = camera may request 9999 when the corridor is almost full
OBS_STOP_THREAT = 0.60
OBS_STOP_FRAMES = 3
OBS_STOP_HOLD_SEC = 0.6

# ================================================================ TRACKING FILTER
KF_ALPHA = 0.5
KF_BETA = 0.08
MAX_VEL_PX = 400.0
GATE_PX = 70.0
JUMP_CONFIRM = 4
JUMP_SPREAD_PX = 50.0
MAX_REJECT_FRAMES = 8
TRUST_MIN_DOTS = 3

# ================================================================ LOST-ROAD RECOVERY
HOLD_SEC = 0.25
LOST_STOP_SEC = 2.5
YAW_PX_PER_CMD_S = 1.7
RECOVER_MIN_CMD = 80
RECOVER_MAX_CMD = 300
REACQ_FRAMES = 2

# ================================================================ STEERING
KP = 1.25
CMD_LIMIT = 400
CMD_RATE = 700.0

# ================================================================ ARDUINO
ARDUINO_PORT_GLOB = '/dev/ttyACM*'
ARDUINO_BAUD = 115200
ARDUINO_RETRY_SEC = 2.0
ARDUINO_BOOT_SEC = 2.0

# ================================================================ LIDAR FUSION
LIDAR_TIMEOUT_SEC = 0.5
STOP_CMD = 9999
LIDAR_CLEAR, LIDAR_ADVISORY, LIDAR_OVERRIDE, LIDAR_STOP = 0, 1, 2, 3
OVERRIDE_BLEND_UP = 8.0
OVERRIDE_BLEND_DOWN = 2.5

TRACK, COAST, RECOVER, STOPPED = 'TRACK', 'COAST', 'RECOVER', 'STOP'

CLASS_LOG_SEC = 5.0        # how often the "what the model sees" line is logged

# ================================================================ STOP SIGN (v6)
# Cityscapes has ONE class 'traffic sign' for every sign, so a stop sign is recognised as
# a 'traffic sign' blob that is mostly stop-sign RED in the camera picture.
STOP_SIGN_ENABLED = True
SIGN_CLASS_NAME = 'traffic sign'
SIGN_MIN_AREA_PX = 120     # blob size in camera pixels; smaller = too far away / noise
SIGN_RED_FRAC = 0.35       # share of the blob that must be red (the white letters are not)
RED_HUE_LO = 10            # OpenCV hue 0..180: red is <= RED_HUE_LO or >= RED_HUE_HI
RED_HUE_HI = 170
RED_SAT_MIN = 90
RED_VAL_MIN = 50
SIGN_WINDOW_FRAMES = 6     # the sign must be seen in SIGN_CONFIRM_FRAMES of the last
SIGN_CONFIRM_FRAMES = 4    # SIGN_WINDOW_FRAMES frames (one bad frame cannot stop the kart)
SIGN_DELAY_SEC = 3.0       # keep driving this long after the sign is confirmed, then stop
SIGN_STOP_HOLD_SEC = 3.0   # stand still this long, then drive on (<= 0: stay stopped)
SIGN_COOLDOWN_SEC = 8.0    # after driving on, ignore stop signs this long (the same sign)

# signs hang high in the picture: decode the whole frame when looking for them
DECODE_TOP_FRAC = 0.0 if STOP_SIGN_ENABLED else CROP_TOP_FRAC


# ---------------------------------------------------------------------------------------
# pure helpers (no ROS, no GPU): easy to test
# ---------------------------------------------------------------------------------------
def plan_layout(shape):
    """
    Work out what an engine output tensor holds.
      'logits_cf'  (1, C, H, W)  one score per class      -> argmax over C
      'logits_cl'  (1, H, W, C)  channel-last scores      -> argmax over the last axis
      'ids'        (1, H, W) / (H, W) / (1, 1, H, W)       -> already one class id per pixel
    Returns (kind, channels, out_h, out_w).
    """
    s = [int(v) for v in shape]
    if s and s[0] == 1:
        s = s[1:]
    if len(s) == 2:
        return 'ids', 1, s[0], s[1]
    if len(s) == 3:
        if s[0] == 1:
            return 'ids', 1, s[1], s[2]
        if s[0] <= 128 and s[1] > s[0] and s[2] > s[0]:
            return 'logits_cf', s[0], s[1], s[2]
        if s[2] <= 128 and s[0] > s[2] and s[1] > s[2]:
            return 'logits_cl', s[2], s[0], s[1]
    raise ValueError(f'cannot interpret output shape {tuple(shape)}')


def letterbox(img, in_h, in_w):
    """Resize the camera picture into the engine input size. Returns (canvas, pad)
    where pad = (pad_top, pad_left, new_h, new_w) in engine-input pixels."""
    h, w = img.shape[:2]
    if not LETTERBOX:
        return cv2.resize(img, (in_w, in_h), interpolation=cv2.INTER_LINEAR), (0, 0, in_h, in_w)
    scale = min(in_w / w, in_h / h)
    new_w, new_h = int(round(w * scale)), int(round(h * scale))
    if (new_w, new_h) == (in_w, in_h) and (w, h) == (in_w, in_h):
        return img, (0, 0, in_h, in_w)
    resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((in_h, in_w, 3), PAD_VALUE, dtype=img.dtype)
    pt, pl = (in_h - new_h) // 2, (in_w - new_w) // 2
    canvas[pt:pt + new_h, pl:pl + new_w] = resized
    return canvas, (pt, pl, new_h, new_w)


def map_to_camera(cls_out, in_h, in_w, pad):
    """Class map in engine-output pixels -> class map in camera pixels (FRAME_H x FRAME_W)."""
    ho, wo = cls_out.shape
    pt, pl, nh, nw = pad
    y0, y1 = int(round(pt * ho / in_h)), int(round((pt + nh) * ho / in_h))
    x0, x1 = int(round(pl * wo / in_w)), int(round((pl + nw) * wo / in_w))
    crop = cls_out[y0:y1, x0:x1]
    if crop.shape != (FRAME_H, FRAME_W):
        crop = cv2.resize(crop, (FRAME_W, FRAME_H), interpolation=cv2.INTER_NEAREST)
    return crop


def logits_to_classes_np(arr, kind, crop_frac=DECODE_TOP_FRAC):
    """CPU path. arr is the full output as a numpy array. Returns uint8 (H, W), 255 = not decoded."""
    if kind == 'ids':
        cls = np.squeeze(arr)
        cls = (np.rint(cls) if cls.dtype.kind == 'f' else cls).astype(np.uint8)
        cls = cls.copy()
        cls[:int(cls.shape[0] * crop_frac)] = 255
        return cls
    if kind == 'logits_cf':
        ho = arr.shape[-2]
        row0 = int(ho * crop_frac)
        small = arr[0, :, row0:, :].argmax(0)
    else:
        ho = arr.shape[-3]
        row0 = int(ho * crop_frac)
        small = arr[0, row0:, :, :].argmax(-1)
    cls = np.full(arr.shape[-2:] if kind == 'logits_cf' else arr.shape[1:3], 255, np.uint8)
    cls[row0:] = small.astype(np.uint8)
    return cls


class RoadTracker:
    """Road following + obstacle push (no ROS, no GPU) so it can be tested offline."""

    def __init__(self):
        h = BAND_Y_BOT - BAND_Y_TOP
        self.edges = np.linspace(0, h, NUM_STRIPES + 1).astype(int)
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (CLOSE_KERNEL, CLOSE_KERNEL))
        self.ema = None
        self.imbalance = 0.0          # smoothed road imbalance, -1 (all left) .. +1 (all right)
        self.xs = np.arange(FRAME_W, dtype=np.float32)

        self.x = float(CENTER_X)      # filtered follow point
        self.v = 0.0
        self.y = float((BAND_Y_TOP + BAND_Y_BOT) / 2)
        self.initialised = False
        self.suspects = []
        self.reject_streak = 0
        self.reacq = []

        self.last_good_t = None
        self.anchor_x = float(CENTER_X)
        self.drift = 0.0
        self.cmd = 0.0
        self.state = STOPPED
        self.t0 = None

        # obstacle corridor: a trapezoid straight ahead, nearer rows count more
        oh = OBS_Y_BOT - OBS_Y_TOP
        t = np.linspace(0.0, 1.0, oh, dtype=np.float32)       # 0 = far row, 1 = near row
        half = CORR_HALF_TOP + t * (CORR_HALF_BOTTOM - CORR_HALF_TOP)
        self.corridor = np.abs(self.xs[None, :] - CENTER_X) <= half[:, None]
        self.row_w = (0.3 + 0.7 * t).astype(np.float32)
        self.corr_area_w = float((self.corridor * self.row_w[:, None]).sum())
        self.obs_ema = None
        self.obs_side = 0             # -1 steer left, +1 steer right, 0 none
        self.obs_side_t = -1e9
        self.obs_seen_t = -1e9
        self.obs_cmd = 0.0
        self.obs_peak = 0.0           # strongest push seen for the current obstacle
        self.obs_memory = False       # True while pushing from memory (obstacle not visible)
        self.obs_stop_cnt = 0
        self.obs_stop_until = 0.0

        self.dbg = {}

    # ---------------------------------------------------------------- road perception
    def _clean_mask(self, da_mask):
        band = da_mask[BAND_Y_TOP:BAND_Y_BOT, :].astype(np.float32)
        if self.ema is None:
            self.ema = band
        else:
            self.ema += MASK_EMA_ALPHA * (band - self.ema)
        binary = (self.ema >= 0.5).astype(np.uint8)
        return cv2.morphologyEx(binary, cv2.MORPH_CLOSE, self.kernel)

    def _regions(self, binary):
        n, labels, stats, cents = cv2.connectedComponentsWithStats(binary, connectivity=8)
        comps = []
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < MIN_COMP_AREA:
                continue
            l = int(stats[i, cv2.CC_STAT_LEFT])
            w = int(stats[i, cv2.CC_STAT_WIDTH])
            comps.append(dict(label=i, area=area, cx=float(cents[i][0]),
                              l=l, r=l + w - 1, w=w,
                              top=int(stats[i, cv2.CC_STAT_TOP]),
                              h=int(stats[i, cv2.CC_STAT_HEIGHT])))
        return labels, comps

    def _road_mass(self, labels, comps):
        keep = np.zeros(labels.max() + 1, dtype=bool)
        for c in comps:
            keep[c['label']] = True
        road = keep[labels]

        dots = []
        num = den = 0.0
        for i in range(NUM_STRIPES):
            rows = road[self.edges[i]:self.edges[i + 1], :]
            col = rows.sum(axis=0).astype(np.float32)
            n = float(col.sum())
            if n < MIN_STRIPE_PIXELS:
                continue
            x = float((col * self.xs).sum() / n)
            right = float(col[CENTER_X:].sum())
            left = n - right
            w_look = float(STRIPE_WEIGHTS[i])
            num += w_look * (right - left)
            den += w_look * n
            w = w_look * (n if MASS_WEIGHTED else 1.0)
            y = BAND_Y_TOP + (self.edges[i] + self.edges[i + 1]) / 2.0
            dots.append((x, y, w, int(n)))
        imbalance = num / den if den > 0 else 0.0
        return road, dots, imbalance

    # ---------------------------------------------------------------- obstacle layer
    def _obstacle_layer(self, obst_raw, imb, now):
        """Returns (threat 0..1, centroid_x, blocked_mask_in_corridor)."""
        roi = obst_raw[OBS_Y_TOP:OBS_Y_BOT, :].astype(np.float32)
        if self.obs_ema is None:
            self.obs_ema = roi.copy()
        else:
            self.obs_ema += OBS_EMA_ALPHA * (roi - self.obs_ema)
        blocked = (self.obs_ema >= 0.5) & self.corridor
        weighted = blocked.astype(np.float32) * self.row_w[:, None]
        tot = float(weighted.sum())
        threat = tot / self.corr_area_w
        centroid = float((weighted.sum(axis=0) * self.xs).sum() / tot) if tot > 0 else float(CENTER_X)

        self.obs_memory = False
        if threat >= OBS_ON_THREAT:
            if self.obs_side == 0:
                self.obs_peak = 0.0                         # a new obstacle episode starts
            self.obs_seen_t = now
            if self.obs_side == 0 or (now - self.obs_side_t) > OBS_COMMIT_SEC:
                offset = centroid - CENTER_X
                if abs(offset) > OBS_CENTER_ZONE * CORR_HALF_BOTTOM:
                    side = -1 if offset > 0 else 1          # obstacle on the right -> go left
                elif self.obs_side != 0:
                    side = self.obs_side                    # dead center again: keep the side we chose
                elif imb > 0.03:
                    side = 1                                # dead center: go where there is more road
                elif imb < -0.03:
                    side = -1
                else:
                    side = 1
                self.obs_side, self.obs_side_t = side, now
            tn = float(np.clip((threat - OBS_ON_THREAT) / (OBS_FULL_THREAT - OBS_ON_THREAT), 0, 1))
            mag = OBS_MIN_CMD + (OBS_MAX_CMD - OBS_MIN_CMD) * tn
            self.obs_peak = max(self.obs_peak, mag)
            target = self.obs_side * mag
        elif self.obs_side != 0:
            # obstacle out of the corridor / out of the picture: assume it is still there
            gone = now - self.obs_seen_t
            hold = OBS_MEMORY_GAIN * self.obs_peak
            if gone <= OBS_MEMORY_SEC:
                target = self.obs_side * hold
                self.obs_memory = True
            elif gone <= OBS_MEMORY_SEC + OBS_FADE_SEC:
                k = 1.0 - (gone - OBS_MEMORY_SEC) / OBS_FADE_SEC
                target = self.obs_side * hold * k
                self.obs_memory = True
            else:
                target = 0.0
                self.obs_side = 0                           # episode over
                self.obs_peak = 0.0
        else:
            target = 0.0
        self.obs_cmd += OBS_CMD_ALPHA * (target - self.obs_cmd)

        if OBS_STOP_ENABLED and threat >= OBS_STOP_THREAT:
            self.obs_stop_cnt += 1
        else:
            self.obs_stop_cnt = 0
        if self.obs_stop_cnt >= OBS_STOP_FRAMES:
            self.obs_stop_until = now + OBS_STOP_HOLD_SEC
        return threat, centroid, blocked

    # ---------------------------------------------------------------- tracking
    def _accept(self, z, now, trusted, reinit=False):
        if reinit or not self.initialised:
            self.x, self.v = z, 0.0
            self.initialised = True
        self.last_good_t = now
        self.reject_streak = 0
        self.suspects = []
        if trusted:
            self.anchor_x = self.x
            self.drift = 0.0

    def update(self, da_mask, now, obst_raw=None):
        """One camera frame -> camera steering command (int, or STOP_CMD).
        da_mask / obst_raw: uint8 or bool masks, FRAME_H x FRAME_W."""
        if self.t0 is None:
            self.t0 = now
        dt = 0.05 if 'now' not in self.dbg else max(1e-3, min(0.3, now - self.dbg['now']))
        if obst_raw is None:
            obst_raw = np.zeros((FRAME_H, FRAME_W), np.uint8)

        binary = self._clean_mask(da_mask)
        labels, comps = self._regions(binary)

        x_pred = self.x + self.v * dt
        road, dots, imb_raw = self._road_mass(labels, comps)
        threat, obs_cx, blocked = self._obstacle_layer(obst_raw, imb_raw, now)

        z = None
        if len(dots) >= MIN_DOTS:
            d = np.array([(p[0], p[1], p[2]) for p in dots])
            z = float(np.average(d[:, 0], weights=d[:, 2]))
            self.y = float(np.average(d[:, 1], weights=d[:, 2]))
        trusted = len(dots) >= TRUST_MIN_DOTS

        lost_for = (now - self.last_good_t) if self.last_good_t is not None else (now - self.t0)
        recovering = self.last_good_t is None or lost_for > HOLD_SEC

        # ----- measurement update
        accepted = False
        if z is not None:
            if recovering:
                if self.reacq and abs(z - np.mean(self.reacq)) > JUMP_SPREAD_PX:
                    self.reacq = []
                self.reacq.append(z)
                if len(self.reacq) >= REACQ_FRAMES:
                    self._accept(float(np.mean(self.reacq)), now, True, reinit=True)
                    self.reacq = []
                    accepted = True
            else:
                innov = z - x_pred
                if abs(innov) <= GATE_PX:
                    self.x = x_pred + KF_ALPHA * innov
                    self.v = float(np.clip(self.v + KF_BETA * innov / dt, -MAX_VEL_PX, MAX_VEL_PX))
                    self._accept(z, now, trusted)
                    accepted = True
                else:
                    if self.suspects and abs(z - np.mean(self.suspects)) > JUMP_SPREAD_PX:
                        self.suspects = []
                    self.suspects.append(z)
                    if len(self.suspects) >= JUMP_CONFIRM:
                        self._accept(float(np.mean(self.suspects)), now, trusted, reinit=True)
                        accepted = True
        if not accepted:
            self.reject_streak += 1
            if not recovering:
                self.x = float(np.clip(x_pred, 0, FRAME_W - 1))
                self.v *= 0.9
            if self.reject_streak > MAX_REJECT_FRAMES and self.last_good_t is not None:
                self.last_good_t = min(self.last_good_t, now - HOLD_SEC - 1e-3)

        # ----- steering demand by state
        lost_for = (now - self.last_good_t) if self.last_good_t is not None else (now - self.t0)
        bearing = None
        if accepted:
            imb = imb_raw if abs(imb_raw) > IMBALANCE_DEADBAND else 0.0
            self.imbalance += IMBALANCE_ALPHA * (imb - self.imbalance)
        else:
            self.imbalance *= 0.8
        road_term = KP * (self.x - CENTER_X) + K_IMBALANCE * self.imbalance
        road_clipped = False
        if OBS_BLOCK_ROAD_PULL and self.obs_side != 0 and road_term * self.obs_side < 0:
            road_term = 0.0                                 # do not steer back toward the obstacle
            road_clipped = True
        if accepted:
            self.state = TRACK
            demand = road_term + self.obs_cmd
        elif lost_for <= HOLD_SEC:
            self.state = COAST
            demand = road_term + self.obs_cmd
        elif lost_for <= LOST_STOP_SEC:
            self.state = RECOVER
            self.obs_cmd *= 0.8
            bearing = self.anchor_x - CENTER_X - YAW_PX_PER_CMD_S * self.drift
            demand = KP * bearing
            if abs(bearing) > 15.0 and abs(demand) < RECOVER_MIN_CMD:
                demand = np.sign(bearing) * RECOVER_MIN_CMD
            demand = float(np.clip(demand, -RECOVER_MAX_CMD, RECOVER_MAX_CMD))
        else:
            self.state = STOPPED
            demand = None

        if now < self.obs_stop_until:                       # camera emergency stop (off by default)
            self.state = STOPPED
            demand = None

        if demand is None:
            out = STOP_CMD
        else:
            demand = float(np.clip(demand, -CMD_LIMIT, CMD_LIMIT))
            step = CMD_RATE * dt
            self.cmd += float(np.clip(demand - self.cmd, -step, step))
            out = int(round(self.cmd))

        self.dbg = dict(now=now, state=self.state, z=z, x=self.x, y=self.y, dots=dots,
                        comps=comps, road=road, binary=binary,
                        imbalance=self.imbalance, imb_raw=imb_raw,
                        threat=threat, obs_cmd=self.obs_cmd, obs_side=self.obs_side,
                        obs_cx=obs_cx, blocked=blocked, obs_memory=self.obs_memory,
                        road_term=road_term, road_clipped=road_clipped,
                        bearing=bearing, drift=self.drift, cmd=out,
                        rejects=self.reject_streak)
        return out

    def note_applied(self, final_cmd, dt):
        """Feed back what was really sent to the wheels (after lidar fusion)."""
        if final_cmd != STOP_CMD:
            self.drift += float(final_cmd) * dt


class StopSignWatcher:
    """Stop sign -> drive SIGN_DELAY_SEC more -> stand still SIGN_STOP_HOLD_SEC -> drive on.
    No ROS, no GPU: can be tested offline."""
    IDLE, ARMED, STOPPING, COOLDOWN = 'IDLE', 'ARMED', 'STOPPING', 'COOLDOWN'

    def __init__(self):
        self.state = self.IDLE
        self.hist = deque(maxlen=SIGN_WINDOW_FRAMES)
        self.t_next = 0.0             # time of the next state change
        self.boxes = []               # red sign boxes found in the last checked frame
        self.best = (0, 0.0)          # (area, red share) of the best blob, for the log

    def detect(self, sign_mask, img):
        """True if the frame holds a big enough, red enough 'traffic sign' blob."""
        self.boxes, self.best = [], (0, 0.0)
        if not sign_mask.any():
            return False
        n, labels, stats, _ = cv2.connectedComponentsWithStats(sign_mask.astype(np.uint8), connectivity=8)
        found, hsv = False, None
        for i in range(1, n):
            x, y, w, h, area = (int(v) for v in stats[i])
            if area < SIGN_MIN_AREA_PX:
                continue
            if hsv is None:
                hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            box = hsv[y:y + h, x:x + w]
            blob = labels[y:y + h, x:x + w] == i
            hue, sat, val = box[..., 0], box[..., 1], box[..., 2]
            red = ((hue <= RED_HUE_LO) | (hue >= RED_HUE_HI)) & (sat >= RED_SAT_MIN) & (val >= RED_VAL_MIN)
            frac = float(red[blob].mean())
            if area > self.best[0]:
                self.best = (area, frac)
            if frac >= SIGN_RED_FRAC:
                found = True
                self.boxes.append((x, y, w, h))
        return found

    def update(self, sign_mask, img, now):
        """Returns True while the kart must stand still for a stop sign."""
        if self.state == self.IDLE:
            self.hist.append(self.detect(sign_mask, img))
            if sum(self.hist) >= SIGN_CONFIRM_FRAMES:
                self.state, self.t_next = self.ARMED, now + SIGN_DELAY_SEC
        if self.state == self.ARMED and now >= self.t_next:
            self.state = self.STOPPING
            self.t_next = now + SIGN_STOP_HOLD_SEC if SIGN_STOP_HOLD_SEC > 0 else float('inf')
        if self.state == self.STOPPING and now >= self.t_next:
            self.state, self.t_next = self.COOLDOWN, now + SIGN_COOLDOWN_SEC
            self.hist.clear()
        if self.state == self.COOLDOWN and now >= self.t_next:
            self.state = self.IDLE
        if self.state != self.IDLE:
            self.boxes = []
        return self.state == self.STOPPING

    def text(self, now):
        if self.state in (self.ARMED, self.STOPPING):
            left = self.t_next - now
            return f"{self.state} {left:.1f}s" if left != float('inf') else self.state
        return self.state


class YolopTrtNode(Node):
    def __init__(self):
        super().__init__('yolop_node')
        self.subscription = self.create_subscription(Image, 'camera/image_raw',
                                                     self.listener_callback, 1)
        self.publisher_ = self.create_publisher(Image, 'yolop/inference_result', 1)
        self.steer_pub = self.create_publisher(Float32, 'kart/steering_cmd', 1)
        self.debug_pub = self.create_publisher(String, 'yolop/debug', 10)
        self.frame_count = 0
        self.tracker = RoadTracker()
        self.sign = StopSignWatcher()
        self.last_sign_state = StopSignWatcher.IDLE
        self.last_frame_time = time.time()
        self.last_state = None
        self.last_class_log = 0.0

        # LiDAR
        self.lidar_mode = LIDAR_CLEAR
        self.lidar_value = 0
        self.last_lidar_time = 0.0
        self.override_w = 0.0
        self.last_override_value = 0.0
        self.lidar_sub = self.create_subscription(Int32MultiArray, '/lidar_avoid',
                                                  self.lidar_avoid_callback, 10)

        # Arduino
        self.arduino = None
        self.arduino_ready_at = 0.0
        self.arduino_next_try = 0.0
        self.maintain_arduino(time.time())

        self.load_engine()

    # ---------------------------------------------------------------- TensorRT
    def load_engine(self):
        t0 = time.time()
        logger = trt.Logger(trt.Logger.ERROR)
        self.declare_parameter('engine_path', ENGINE_PATH)
        engine_path = os.path.expanduser(self.get_parameter('engine_path').value)
        blob, meta = read_engine_file(engine_path)
        self.class_names = names_from_meta(meta) or list(CLASS_NAMES)
        self.road_lut = make_lut(self.class_names, ROAD_CLASS_NAMES)
        self.obst_lut = make_lut(self.class_names, OBSTACLE_CLASS_NAMES)
        self.sign_id = None
        if STOP_SIGN_ENABLED:
            if SIGN_CLASS_NAME in self.class_names:
                self.sign_id = self.class_names.index(SIGN_CLASS_NAME)
            else:
                self.get_logger().error(f"no class '{SIGN_CLASS_NAME}' in this engine: stop signs are off")
        self.get_logger().info(f"engine {engine_path} ({'Ultralytics' if meta else 'plain TensorRT'} file)"
                               f"  classes: {', '.join(self.class_names)}")
        if not self.road_lut.any():
            self.get_logger().error("no class called 'road' in this engine: check ROAD_CLASS_NAMES")
        self.runtime = trt.Runtime(logger)
        self.engine = self.runtime.deserialize_cuda_engine(blob)
        if self.engine is None:
            raise RuntimeError(f'TensorRT could not load {engine_path} (built on another '
                               'device or with another TensorRT version?)')
        self.trt_context = self.engine.create_execution_context()
        names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        for name in names:                                   # engines with a flexible input size
            if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                if any(int(v) <= 0 for v in self.engine.get_tensor_shape(name)):
                    self.trt_context.set_input_shape(name, (1, 3, FRAME_H, FRAME_W))
        self.inputs, self.outputs, self.np_dtypes = {}, {}, {}
        for name in names:
            mode = self.engine.get_tensor_mode(name)
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            shape = tuple(int(v) for v in self.trt_context.get_tensor_shape(name))
            if any(v <= 0 for v in shape):
                raise RuntimeError(f"tensor '{name}' has no fixed shape {shape}")
            torch_dtype = torch.from_numpy(np.empty(0, dtype=dtype)).dtype
            tensor = torch.empty(shape, dtype=torch_dtype, device='cuda')
            self.trt_context.set_tensor_address(name, tensor.data_ptr())
            self.np_dtypes[name] = dtype
            (self.inputs if mode == trt.TensorIOMode.INPUT else self.outputs)[name] = tensor
            self.get_logger().info(f"engine {'IN ' if mode == trt.TensorIOMode.INPUT else 'OUT'} "
                                   f"'{name}' shape={shape} dtype={np.dtype(dtype).name}")

        self.input_name = next(iter(self.inputs))
        in_shape = tuple(self.inputs[self.input_name].shape)
        if len(in_shape) != 4 or in_shape[1] != 3:
            raise RuntimeError(f'expected an input (1, 3, H, W), engine has {in_shape}')
        self.in_h, self.in_w = int(in_shape[2]), int(in_shape[3])
        self.in_dtype = self.np_dtypes[self.input_name]
        _, self.pad = letterbox(np.zeros((FRAME_H, FRAME_W, 3), np.uint8), self.in_h, self.in_w)

        # find the class-map output
        best = None
        for name, tensor in self.outputs.items():
            if OUTPUT_TENSOR_NAME and name != OUTPUT_TENSOR_NAME:
                continue
            try:
                plan = plan_layout(tuple(tensor.shape))
            except ValueError:
                continue
            if best is None or tensor.numel() > self.outputs[best[0]].numel():
                best = (name, plan)
        if best is None:
            raise RuntimeError('no engine output looks like a class map. Run inspect_engine.py '
                               'and set OUTPUT_TENSOR_NAME')
        self.out_name = best[0]
        self.layout, channels, self.out_h, self.out_w = best[1]
        if self.layout != 'ids' and channels != len(self.class_names):
            self.get_logger().warn(f'output has {channels} classes, expected {len(self.class_names)}: '
                                   'check CLASS_NAMES')

        # can this PyTorch run its own GPU kernels (argmax) on this Jetson?
        self.gpu_argmax = False
        if self.layout != 'ids':
            try:
                torch.argmax(torch.zeros((1, 3, 4, 4), device='cuda'), dim=1).cpu()
                self.gpu_argmax = True
            except Exception:
                self.gpu_argmax = False
        self.stream = torch.cuda.Stream()
        self.get_logger().info(
            f"input {self.in_w}x{self.in_h}  class map from '{self.out_name}' "
            f"({self.layout}, {self.out_w}x{self.out_h})  argmax on {'GPU' if self.gpu_argmax else 'CPU'}")
        self.get_logger().info(f'Engine loaded in {time.time() - t0:.1f}s, waiting for frames')

    def infer_classes(self, img):
        """BGR camera frame -> uint8 class map in camera pixels (255 = not decoded)."""
        canvas, _ = letterbox(img, self.in_h, self.in_w)
        if INPUT_RGB:
            canvas = canvas[:, :, ::-1]
        blob = np.ascontiguousarray(canvas.transpose(2, 0, 1), dtype=np.float32) / 255.0
        blob = blob.astype(self.in_dtype, copy=False)      # same dtype as the engine: plain copy
        self.inputs[self.input_name].copy_(torch.from_numpy(blob).unsqueeze(0))
        with torch.cuda.stream(self.stream):
            self.trt_context.execute_async_v3(stream_handle=self.stream.cuda_stream)
        self.stream.synchronize()

        t = self.outputs[self.out_name]
        cls = None
        if self.layout != 'ids' and self.gpu_argmax:
            try:
                if self.layout == 'logits_cf':
                    row0 = int(self.out_h * DECODE_TOP_FRAC)
                    idx = torch.argmax(t[:, :, row0:, :], dim=1)
                else:
                    row0 = int(self.out_h * DECODE_TOP_FRAC)
                    idx = torch.argmax(t[:, row0:, :, :], dim=-1)
                cls = np.full((self.out_h, self.out_w), 255, np.uint8)
                cls[row0:] = idx[0].cpu().numpy().astype(np.uint8)
            except Exception:
                self.gpu_argmax = False
                self.get_logger().warn('GPU argmax failed, using the CPU')
                cls = None
        if cls is None:
            cls = logits_to_classes_np(t.cpu().numpy(), self.layout)
        return map_to_camera(cls, self.in_h, self.in_w, self.pad)

    # ---------------------------------------------------------------- Arduino
    def maintain_arduino(self, now):
        if self.arduino is not None or now < self.arduino_next_try:
            return
        self.arduino_next_try = now + ARDUINO_RETRY_SEC
        for port in sorted(glob.glob(ARDUINO_PORT_GLOB)):
            try:
                self.arduino = serial.Serial(port, ARDUINO_BAUD, timeout=0.05, write_timeout=0.1)
                self.arduino_ready_at = now + ARDUINO_BOOT_SEC
                self.get_logger().info(f'Arduino connected on {port}')
                return
            except Exception:
                self.arduino = None

    def send_arduino(self, cmd, now):
        self.maintain_arduino(now)
        if self.arduino is None or now < self.arduino_ready_at:
            return
        try:
            self.arduino.write(f"<{cmd}>".encode('utf-8'))
        except Exception:
            try:
                self.arduino.close()
            except Exception:
                pass
            self.arduino = None
            self.get_logger().warn('Arduino lost, reconnecting...', throttle_duration_sec=2.0)

    # ---------------------------------------------------------------- LiDAR
    def lidar_avoid_callback(self, msg: Int32MultiArray):
        if len(msg.data) >= 2:
            self.lidar_mode = int(msg.data[0])
            self.lidar_value = int(msg.data[1])
            self.last_lidar_time = time.time()

    def fuse_lidar(self, cam_cmd, dt):
        if cam_cmd == STOP_CMD:
            return STOP_CMD
        fresh = (time.time() - self.last_lidar_time) <= LIDAR_TIMEOUT_SEC
        mode = self.lidar_mode if fresh else LIDAR_CLEAR
        value = self.lidar_value if fresh else 0
        if mode == LIDAR_STOP:
            return STOP_CMD
        if mode == LIDAR_OVERRIDE:
            self.last_override_value = float(value)
        target_w = 1.0 if mode == LIDAR_OVERRIDE else 0.0
        rate = OVERRIDE_BLEND_UP if target_w > self.override_w else OVERRIDE_BLEND_DOWN
        self.override_w += float(np.clip(target_w - self.override_w, -rate * dt, rate * dt))
        offset = 0.0 if mode == LIDAR_OVERRIDE else float(value)
        blended = ((1.0 - self.override_w) * (cam_cmd + offset)
                   + self.override_w * self.last_override_value)
        return int(np.clip(blended, -CMD_LIMIT, CMD_LIMIT))

    # ---------------------------------------------------------------- main loop
    def listener_callback(self, msg):
        try:
            cv_image = imgmsg_to_bgr(msg)
            img = (cv_image if cv_image.shape[:2] == (FRAME_H, FRAME_W)
                   else cv2.resize(cv_image, (FRAME_W, FRAME_H)))

            cls = self.infer_classes(img)
            road_raw = self.road_lut[cls]
            obst_raw = self.obst_lut[cls]

            now = time.time()
            dt = min(max(0.001, now - self.last_frame_time), 0.3)
            self.last_frame_time = now

            cam_cmd = self.tracker.update(road_raw.astype(np.uint8), now, obst_raw)
            final_cmd = self.fuse_lidar(cam_cmd, dt)
            if self.sign_id is not None and self.sign.update(cls == self.sign_id, img, now):
                final_cmd = STOP_CMD                                  # standing at a stop sign
            if self.sign.state != self.last_sign_state:
                a, r = self.sign.best
                self.get_logger().info(f'stop sign: {self.last_sign_state} -> {self.sign.state} '
                                       f'(biggest sign {a}px, {100 * r:.0f}% red)')
                self.last_sign_state = self.sign.state
            self.tracker.note_applied(final_cmd, dt)

            self.send_arduino(final_cmd, now)
            self.steer_pub.publish(Float32(data=float(final_cmd)))

            d = self.tracker.dbg
            z_txt = '-' if d['z'] is None else f"{d['z']:.0f}"
            line = (f"{d['state']} cmd={final_cmd} cam={cam_cmd} x={d['x']:.0f} z={z_txt} "
                    f"dots={len(d['dots'])} imb={d['imbalance']:+.2f} "
                    f"thr={d['threat']:.2f} obs={d['obs_cmd']:+.0f}{'(mem)' if d['obs_memory'] else ''} "
                    f"road={d['road_term']:+.0f}{'(clip)' if d['road_clipped'] else ''} "
                    f"rej={d['rejects']} drift={d['drift']:.0f} sign={self.sign.text(now)}")
            self.debug_pub.publish(String(data=line))
            if d['state'] != self.last_state:
                self.get_logger().info(line)
                self.last_state = d['state']

            if now - self.last_class_log > CLASS_LOG_SEC:         # what does the model see?
                self.last_class_log = now
                low = cls[FRAME_H // 2:, :].ravel()
                share = np.bincount(low, minlength=256)[:len(self.class_names)] / max(1, low.size)
                top = np.argsort(share)[::-1][:4]
                self.get_logger().info('lower half: ' + ', '.join(
                    f'{self.class_names[i]} {100 * share[i]:.0f}%' for i in top if share[i] > 0.01))

            self.frame_count += 1
            if self.frame_count == 1:
                self.get_logger().info('First frame processed')
            if self.frame_count % 1 == 0:
                self.publisher_.publish(
                    bgr_to_imgmsg(self.draw(img, road_raw, obst_raw, now), msg.header))
        except Exception:
            self.get_logger().error(traceback.format_exc(), throttle_duration_sec=2.0)

    def draw(self, img, road_raw, obst_raw, now=0.0):
        d = self.tracker.dbg
        overlay = np.zeros_like(img)
        overlay[road_raw] = (130, 100, 0)                          # road, dim cyan
        overlay[obst_raw] = (0, 0, 255)                            # obstacles, red
        band = overlay[BAND_Y_TOP:BAND_Y_BOT]
        band[d['road']] = (255, 200, 0)                            # road used for steering, cyan
        corr = overlay[OBS_Y_TOP:OBS_Y_BOT]
        corr[d['blocked']] = (0, 255, 255)                         # obstacle inside corridor, yellow
        out = cv2.addWeighted(img, 1.0, overlay, 0.4, 0)

        cv2.line(out, (0, BAND_Y_TOP), (FRAME_W, BAND_Y_TOP), (255, 255, 0), 1)
        cv2.line(out, (0, BAND_Y_BOT), (FRAME_W, BAND_Y_BOT), (255, 255, 0), 1)
        trap = np.array([[CENTER_X - CORR_HALF_TOP, OBS_Y_TOP], [CENTER_X + CORR_HALF_TOP, OBS_Y_TOP],
                         [CENTER_X + CORR_HALF_BOTTOM, OBS_Y_BOT],
                         [CENTER_X - CORR_HALF_BOTTOM, OBS_Y_BOT]], np.int32)
        cv2.polylines(out, [trap], True, (0, 165, 255), 1)         # corridor, orange
        wmax = max([p[2] for p in d['dots']], default=1.0)
        for (x, y, w, n) in d['dots']:
            cv2.circle(out, (int(x), int(y)), 4 + int(5 * w / wmax), (0, 255, 255), -1)
        bar_y = BAND_Y_BOT + 12                                    # imbalance bar (magenta)
        bx = int(CENTER_X + d['imbalance'] * (FRAME_W / 2 - 10))
        cv2.rectangle(out, (min(CENTER_X, bx), bar_y - 5), (max(CENTER_X, bx), bar_y + 5),
                      (255, 0, 255), -1)
        ob = int(CENTER_X + np.clip(d['obs_cmd'] / OBS_MAX_CMD, -1, 1) * (FRAME_W / 2 - 10))
        cv2.rectangle(out, (min(CENTER_X, ob), bar_y + 10), (max(CENTER_X, ob), bar_y + 20),
                      (0, 0, 255), -1)                             # obstacle push bar (red)

        color = {TRACK: (0, 0, 255), COAST: (0, 165, 255),
                 RECOVER: (255, 0, 255), STOPPED: (0, 0, 0)}[d['state']]
        fx = int(np.clip(d['x'], 0, FRAME_W - 1))
        cv2.circle(out, (fx, int(d['y'])), 9, color, -1)
        txt = (f"{d['state']}  cmd {d['cmd']}  imb {d['imbalance']:+.2f}  "
               f"obs {d['obs_cmd']:+.0f} (thr {d['threat']:.2f}){' MEM' if d['obs_memory'] else ''}")
        cv2.putText(out, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(out, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        for (x, y, w, h) in self.sign.boxes:                       # red signs found, white box
            cv2.rectangle(out, (x, y), (x + w, y + h), (255, 255, 255), 2)
        if self.sign.state != StopSignWatcher.IDLE:
            st = f"STOP SIGN: {self.sign.text(now)}"
            cv2.putText(out, st, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
            cv2.putText(out, st, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = YolopTrtNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()