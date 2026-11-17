#!/usr/bin/env python3
"""
YOLOPv2 road follower for the go-kart  (camera -> TensorRT -> kart/steering_cmd)

v4: steer toward the BODY MASS of the drivable area.

  1. Temporal mask    the drivable-area mask is blended over frames, so one flickery
                      frame cannot move the road.
  2. Road mass        every road region big enough to matter is used (small blobs are
                      ignored). In each stripe of the band the follow dot is the centroid
                      of ALL road pixels, and stripes with more road weigh more. A thin
                      sliver of road next to an obstacle therefore counts for little; the
                      big open area wins.
  3. Imbalance push   the share of road right of center minus the share left of center
                      (-1..+1) adds an extra push toward the side with more road.
  4. Outlier gate     the follow point is tracked by an alpha-beta filter. A measurement
                      that jumps too far from the prediction is rejected unless it repeats
                      for several frames in a row.
  5. Recovery         if the road is lost, the node remembers where the road was and how
                      much it has steered since, and steers back toward it. If the road is
                      still not back after LOST_STOP_SEC it sends 9999.

Steering:  cmd = KP * (follow_x - 320) + K_IMBALANCE * imbalance
Sign convention: positive steering = RIGHT.
"""
import glob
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
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Int32MultiArray, String

warnings.filterwarnings("ignore", category=UserWarning)

DRIVABLE_AREA_TENSOR_NAME = "677"

# ---------------------------------------------------------------- geometry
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

# ---------------------------------------------------------------- mask cleanup
MASK_EMA_ALPHA = 0.4       # per-pixel blend; a new blob needs ~2 frames to appear / disappear
CLOSE_KERNEL = 11          # morphological close: fills small holes inside the road
MIN_COMP_AREA = 2500       # px in the band; smaller road blobs are ignored
MIN_STRIPE_PIXELS = 600    # a stripe needs this many road pixels to give a dot

# ---------------------------------------------------------------- body-mass steering
MASS_WEIGHTED = True       # stripes with more road pixels weigh more (on top of STRIPE_WEIGHTS)
K_IMBALANCE = 170.0        # extra steering for fully one-sided road (imbalance = +-1)
IMBALANCE_DEADBAND = 0.05  # ignore tiny left/right differences
IMBALANCE_ALPHA = 0.3      # smoothing of the imbalance between frames

# ---------------------------------------------------------------- tracking filter
KF_ALPHA = 0.5             # position correction
KF_BETA = 0.08             # velocity correction
MAX_VEL_PX = 400.0         # px/s clamp on the follow-point velocity
GATE_PX = 70.0             # bigger jumps than this are suspicious
JUMP_CONFIRM = 4           # a jump is accepted only after this many consistent frames
JUMP_SPREAD_PX = 50.0      # "consistent" = within this of each other
MAX_REJECT_FRAMES = 8      # this many rejected frames in a row = road lost
TRUST_MIN_DOTS = 3         # a frame with this many dots is "trusted" (recovery anchor)

# ---------------------------------------------------------------- lost-road recovery
HOLD_SEC = 0.25            # first, coast on the prediction (flicker)
LOST_STOP_SEC = 2.5        # still lost after this -> 9999
YAW_PX_PER_CMD_S = 1.7     # image px the road shifts per (steering unit * second), ~3 m/s
RECOVER_MIN_CMD = 80       # recovery never steers weaker than this (unless bearing ~0)
RECOVER_MAX_CMD = 300
REACQ_FRAMES = 2           # consistent good frames needed to take the road back after a loss

# ---------------------------------------------------------------- steering
KP = 1.25                  # steering units per pixel of follow-point offset
CMD_LIMIT = 400
CMD_RATE = 700.0           # max steering change, units per second

# ---------------------------------------------------------------- Arduino
ARDUINO_PORT_GLOB = '/dev/ttyACM*'
ARDUINO_BAUD = 115200
ARDUINO_RETRY_SEC = 2.0
ARDUINO_BOOT_SEC = 2.0

# ---------------------------------------------------------------- LiDAR fusion
LIDAR_TIMEOUT_SEC = 0.5
STOP_CMD = 9999
LIDAR_CLEAR, LIDAR_ADVISORY, LIDAR_OVERRIDE, LIDAR_STOP = 0, 1, 2, 3
OVERRIDE_BLEND_UP = 8.0
OVERRIDE_BLEND_DOWN = 2.5

TRACK, COAST, RECOVER, STOPPED = 'TRACK', 'COAST', 'RECOVER', 'STOP'


class RoadTracker:
    """Pure road-following logic (no ROS, no GPU) so it can be tested offline."""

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

        self.last_good_t = None       # last accepted measurement
        self.anchor_x = float(CENTER_X)   # last TRUSTED road position
        self.drift = 0.0              # integral of applied steering since the anchor
        self.cmd = 0.0                # rate-limited camera command
        self.state = STOPPED
        self.t0 = None

        self.dbg = {}

    # ---------------------------------------------------------------- perception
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
        """
        Union of all big road regions -> one dot per stripe at the centroid of its road pixels,
        plus the left/right imbalance of the road. Returns (road_mask, dots, imbalance).
        dots = list of (x, y, weight, pixel_count)
        """
        keep = np.zeros(labels.max() + 1, dtype=bool)
        for c in comps:
            keep[c['label']] = True
        road = keep[labels]                                   # bool mask of usable road

        dots = []
        num = den = 0.0
        for i in range(NUM_STRIPES):
            rows = road[self.edges[i]:self.edges[i + 1], :]
            col = rows.sum(axis=0).astype(np.float32)        # road pixels per column
            n = float(col.sum())
            if n < MIN_STRIPE_PIXELS:
                continue
            x = float((col * self.xs).sum() / n)               # centroid of road pixels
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

    def update(self, da_mask, now):
        """One camera frame -> camera steering command (int, or STOP_CMD)."""
        if self.t0 is None:
            self.t0 = now
        dt = 0.05 if 'now' not in self.dbg else max(1e-3, min(0.3, now - self.dbg['now']))

        binary = self._clean_mask(da_mask)
        labels, comps = self._regions(binary)

        x_pred = self.x + self.v * dt
        road, dots, imb_raw = self._road_mass(labels, comps)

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
                # after a loss the estimate is stale: take the road back on agreement, not gating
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
                self.x = float(np.clip(x_pred, 0, FRAME_W - 1))   # coast
                self.v *= 0.9
            if self.reject_streak > MAX_REJECT_FRAMES and self.last_good_t is not None:
                self.last_good_t = min(self.last_good_t, now - HOLD_SEC - 1e-3)   # force recovery

        # ----- steering demand by state
        lost_for = (now - self.last_good_t) if self.last_good_t is not None else (now - self.t0)
        bearing = None
        if accepted:
            imb = imb_raw if abs(imb_raw) > IMBALANCE_DEADBAND else 0.0
            self.imbalance += IMBALANCE_ALPHA * (imb - self.imbalance)
        else:
            self.imbalance *= 0.8                                # fade the push while not seeing road
        if accepted:
            self.state = TRACK
            demand = KP * (self.x - CENTER_X) + K_IMBALANCE * self.imbalance
        elif lost_for <= HOLD_SEC:
            self.state = COAST
            demand = KP * (self.x - CENTER_X) + K_IMBALANCE * self.imbalance
        elif lost_for <= LOST_STOP_SEC:
            self.state = RECOVER
            # where the road should appear now = where it was, minus how much we have turned
            bearing = self.anchor_x - CENTER_X - YAW_PX_PER_CMD_S * self.drift
            demand = KP * bearing
            if abs(bearing) > 15.0 and abs(demand) < RECOVER_MIN_CMD:
                demand = np.sign(bearing) * RECOVER_MIN_CMD
            demand = float(np.clip(demand, -RECOVER_MAX_CMD, RECOVER_MAX_CMD))
        else:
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
                        bearing=bearing, drift=self.drift, cmd=out,
                        rejects=self.reject_streak)
        return out

    def note_applied(self, final_cmd, dt):
        """Feed back what was really sent to the wheels (after lidar fusion)."""
        if final_cmd != STOP_CMD:
            self.drift += float(final_cmd) * dt


class YolopTrtNode(Node):
    def __init__(self):
        super().__init__('yolop_node')
        self.subscription = self.create_subscription(Image, 'camera/image_raw',
                                                     self.listener_callback, 1)
        self.publisher_ = self.create_publisher(Image, 'yolop/inference_result', 1)
        self.steer_pub = self.create_publisher(Float32, 'kart/steering_cmd', 1)
        self.debug_pub = self.create_publisher(String, 'yolop/debug', 10)
        self.bridge = CvBridge()
        self.frame_count = 0
        self.tracker = RoadTracker()
        self.last_frame_time = time.time()
        self.last_state = None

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

        # TensorRT
        t0 = time.time()
        logger = trt.Logger(trt.Logger.ERROR)
        engine_path = os.path.expanduser('~/ros2_ws/models/yolopv2.engine')
        with open(engine_path, "rb") as f, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        self.trt_context = self.engine.create_execution_context()
        self.inputs, self.outputs = {}, {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            mode = self.engine.get_tensor_mode(name)
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            shape = self.engine.get_tensor_shape(name)
            torch_dtype = torch.from_numpy(np.empty(0, dtype=dtype)).dtype
            tensor = torch.empty(tuple(shape), dtype=torch_dtype, device='cuda')
            self.trt_context.set_tensor_address(name, tensor.data_ptr())
            (self.inputs if mode == trt.TensorIOMode.INPUT else self.outputs)[name] = tensor
        self.input_name = next(iter(self.inputs))
        self.stream = torch.cuda.Stream()
        self.get_logger().info(f'Engine loaded in {time.time() - t0:.1f}s, waiting for frames')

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
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            img = (cv_image if cv_image.shape[:2] == (FRAME_H, FRAME_W)
                   else cv2.resize(cv_image, (FRAME_W, FRAME_H)))

            blob = np.ascontiguousarray(img.transpose(2, 0, 1), dtype=np.float32) / 255.0
            self.inputs[self.input_name].copy_(torch.from_numpy(blob).unsqueeze(0))
            with torch.cuda.stream(self.stream):
                self.trt_context.execute_async_v3(stream_handle=self.stream.cuda_stream)
            self.stream.synchronize()

            da = self.outputs[DRIVABLE_AREA_TENSOR_NAME].cpu().numpy()
            da_mask = (da[0, 1] > da[0, 0]).astype(np.uint8)

            now = time.time()
            dt = min(max(0.001, now - self.last_frame_time), 0.3)
            self.last_frame_time = now

            cam_cmd = self.tracker.update(da_mask, now)
            final_cmd = self.fuse_lidar(cam_cmd, dt)
            self.tracker.note_applied(final_cmd, dt)

            self.send_arduino(final_cmd, now)
            self.steer_pub.publish(Float32(data=float(final_cmd)))

            d = self.tracker.dbg
            z_txt = '-' if d['z'] is None else f"{d['z']:.0f}"
            line = (f"{d['state']} cmd={final_cmd} cam={cam_cmd} x={d['x']:.0f} z={z_txt} "
                    f"dots={len(d['dots'])} imb={d['imbalance']:+.2f} "
                    f"rej={d['rejects']} drift={d['drift']:.0f}")
            self.debug_pub.publish(String(data=line))
            if d['state'] != self.last_state:
                self.get_logger().info(line)
                self.last_state = d['state']

            self.frame_count += 1
            if self.frame_count == 1:
                self.get_logger().info('First frame processed')
            if self.frame_count % 10 == 0:
                self.publisher_.publish(self.bridge.cv2_to_imgmsg(self.draw(img, da_mask), "bgr8"))
        except Exception:
            self.get_logger().error(traceback.format_exc(), throttle_duration_sec=2.0)

    def draw(self, img, da_mask):
        d = self.tracker.dbg
        overlay = np.zeros_like(img)
        overlay[da_mask == 1] = (0, 120, 0)                       # raw mask, dim green
        band = overlay[BAND_Y_TOP:BAND_Y_BOT]
        band[d['binary'] == 1] = (0, 255, 0)                      # cleaned band, bright green
        band[d['road']] = (255, 200, 0)                          # road used for steering, cyan
        out = cv2.addWeighted(img, 1.0, overlay, 0.35, 0)

        cv2.line(out, (0, BAND_Y_TOP), (FRAME_W, BAND_Y_TOP), (255, 255, 0), 1)
        cv2.line(out, (0, BAND_Y_BOT), (FRAME_W, BAND_Y_BOT), (255, 255, 0), 1)
        cv2.line(out, (CENTER_X, BAND_Y_TOP), (CENTER_X, BAND_Y_BOT), (255, 255, 255), 1)
        for c in d['comps']:
            cv2.rectangle(out, (c['l'], BAND_Y_TOP + c['top']),
                          (c['r'], BAND_Y_TOP + c['top'] + c['h']), (160, 160, 160), 1)
        wmax = max([p[2] for p in d['dots']], default=1.0)
        for (x, y, w, n) in d['dots']:
            cv2.circle(out, (int(x), int(y)), 4 + int(5 * w / wmax), (0, 255, 255), -1)
        # imbalance bar under the band: grows right/left from center
        bar_y = BAND_Y_BOT + 12
        bx = int(CENTER_X + d['imbalance'] * (FRAME_W / 2 - 10))
        cv2.rectangle(out, (min(CENTER_X, bx), bar_y - 5), (max(CENTER_X, bx), bar_y + 5),
                      (255, 0, 255), -1)

        color = {TRACK: (0, 0, 255), COAST: (0, 165, 255),
                 RECOVER: (255, 0, 255), STOPPED: (0, 0, 0)}[d['state']]
        fx = int(np.clip(d['x'], 0, FRAME_W - 1))
        cv2.circle(out, (fx, int(d['y'])), 9, color, -1)
        txt = f"{d['state']}  cmd {d['cmd']}  imb {d['imbalance']:+.2f}"
        cv2.putText(out, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(out, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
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