#!/usr/bin/env python3
"""
LiDAR obstacle avoidance for the go-kart  (RPLidar C1 -> /scan -> /lidar_avoid)

v2 - rewritten for a lidar mounted HIGH (1.6 m) and TILTED DOWN (~10 deg).

Why v1 failed on this kart:
  * A tilted beam from 1.6 m means short objects vanish as you approach them
    (a 1.0 m object is only visible beyond ~3.4 m).  Reacting per-scan is
    therefore useless up close -> v2 TRACKS obstacles and keeps steering from
    memory after they drop under the beam.
  * Anything closer than half_width made asin(hw/r) saturate at 90 deg, so one
    self-hit (mount, nose, seat) blocked the whole field of view and latched
    STOP forever -> v2 has a hard blind-zone guard and never stops on raw hits.
  * The tilted beam hits the ground at h/sin(tilt) (~9 m here, much less when
    the kart pitches up) which looks like a wall -> v2 rejects ground returns.
  * Bright sun makes the C1 spit sparse false points -> v2 requires a cluster
    to be seen in several scans at a consistent place before it is believed.

Sign convention: POSITIVE = steer RIGHT (same as steering_cmd).

Topics out:
  /lidar_avoid   Int32MultiArray [mode, value]   (used by yolop_node.py)
  /lidar_offset  Int32           9999 on STOP, else value (legacy, additive)
  /lidar_debug   String          one line of diagnostics per tick (optional)
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32, Int32MultiArray, String

STOP_CMD = 9999
CLEAR, ADVISORY, OVERRIDE, STOP = 0, 1, 2, 3
MODE_NAMES = ('CLEAR', 'ADVISORY', 'OVERRIDE', 'STOP')

DEFAULTS = dict(
    # ---------------- mounting / frame ----------------
    scan_positive_is_right=False,  # False = scan angle + is the kart's LEFT
    angle_offset_deg=180.0,        # rotation of the lidar on its mount
    lidar_height_m=1.6,            # beam height above the ground
    lidar_tilt_deg=10.0,           # downward tilt (positive = looking down)
    front_offset_m=0.2,            # lidar sits this far BEHIND the bumper
    half_width_m=0.75,             # kart half width (0.6) + margin
    kart_length_m=1.6,

    # ---------------- raw scan gating ----------------
    blind_zone_m=0.8,              # ignore everything closer than this (mount/kart/seat)
    max_range_m=8.0,
    look_deg=60.0,                 # bins kept either side of straight ahead
    window_deg=45.0,               # may only steer toward angles inside +-this

    # ---------------- sun / noise rejection ----------------
    intensity_min=0.0,             # 0 = off; sun noise is usually low intensity
    cluster_gap_m=0.5,             # Cartesian gap that splits two clusters
    min_cluster_bins=3,            # a cluster needs this many 1-deg bins (sun specks are 1-2)
    confirm_hits=3,                # consecutive scans before a track is believed
    confirm_window_s=0.8,          # ... within this time span
    ground_reject=True,
    ground_min_m=3.0,              # never call anything closer than this "ground"
    ground_arc_deg=40.0,           # a near-constant-range arc this wide is the ground
    ground_tol_frac=0.12,          # "near-constant" = within this fraction of the median

    # ---------------- tracking (the memory that beats the blind zone) ----------------
    track_match_m=0.6,             # association radius
    track_memory_s=3.0,            # keep an unseen track this long (dead reckoning)
    speed_mps=3.0,                 # assumed closing speed when it cannot be measured
    speed_min_mps=1.0,
    speed_max_mps=8.0,
    pass_behind_m=1.0,             # drop a track once it is this far behind the bumper

    # ---------------- decision distances ----------------
    avoid_m=7.0,                   # start nudging (ADVISORY)
    override_m=4.5,                # lidar takes the wheel (OVERRIDE)
    stop_m=2.0,                    # no gap this close -> STOP
    clear_lat_m=1.0,               # lateral clearance to aim for when passing
    commit_s=2.5,                  # hold a chosen side at least this long

    # ---------------- steering output ----------------
    wheelbase_m=1.5,               # MEASURE: front axle to rear axle
    deg_at_full_cmd=60.0,          # wheel angle at steering_cmd = full_cmd
    full_cmd=400.0,
    max_offset_cmd=250.0,          # ADVISORY ceiling
    max_override_cmd=400.0,        # OVERRIDE ceiling
    min_override_cmd=120.0,        # OVERRIDE floor

    # ---------------- filters ----------------
    ema_alpha=0.6,
    slew_up_per_s=900.0,
    slew_down_per_s=400.0,
    deadband_cmd=10.0,
    edge_margin_deg=4.0,
    min_gap_deg=4.0,
    side_flip_penalty_deg=12.0,
    stop_confirm_scans=3,
    stop_hold_s=0.8,

    publish_hz=10.0,
    scan_timeout_s=0.3,
    debug_topic=True,
)


class Track:
    """One believed obstacle, in kart coordinates: x = lateral (+ right), y = forward."""
    __slots__ = ('x', 'y', 'half_w', 'first_t', 'last_t', 'hits', 'seen_now', 'prev_y')

    def __init__(self, x, y, half_w, t):
        self.x, self.y, self.half_w = x, y, half_w
        self.first_t = self.last_t = t
        self.hits = 1
        self.seen_now = True
        self.prev_y = y

    def confirmed(self, p):
        return self.hits >= p['confirm_hits']


class AvoidCore:
    """Pure algorithm, no ROS.  update_scan() per scan, step() per 10 Hz tick."""

    def __init__(self, p):
        self.p = p
        self.look = int(p['look_deg'])
        self.n = 2 * self.look + 1
        self.win = int(p['window_deg'])
        deg = np.arange(self.n) - self.look          # bin -> angle, + = right
        self.sin = np.sin(np.radians(deg))
        self.cos = np.cos(np.radians(deg))
        self.deg = deg.astype(np.float64)

        self.tracks = []
        self.speed = p['speed_mps']
        self.last_scan_t = None

        self.side = 0
        self.side_until = 0.0
        self.target = 0.0
        self.has_gap = True
        self.front = math.inf
        self.mode = CLEAR
        self.stop_cnt = 0
        self.stop_until = 0.0
        self.d_ema = 0.0
        self.d_f = 0.0
        self.need_cmd = 0.0          # geometric steering demand from the blocking track
        self.stats = dict(raw=0, blind=0, ground=0, kept=0, clusters=0,
                          tracks=0, conf=0)

    # ==================================================================
    # 1. scan -> clean 1-degree bins
    # ==================================================================
    def _bins(self, ranges, intensities, angle_min, angle_inc, range_min, range_max):
        p = self.p
        r = np.asarray(ranges, dtype=np.float64)
        th = np.degrees(angle_min + np.arange(r.size) * angle_inc) + p['angle_offset_deg']
        th = (th + 180.0) % 360.0 - 180.0
        if not p['scan_positive_is_right']:
            th = -th

        r_max = p['max_range_m']
        if range_max and range_max > 0:
            r_max = min(r_max, range_max)

        finite = np.isfinite(r) & (r > 0.02)
        self.stats['raw'] = int(finite.sum())

        ok = finite & (r <= r_max)
        # hard blind zone: the mount, the nose, the seat, a cable in the beam
        blind = finite & (r < max(range_min, p['blind_zone_m']))
        self.stats['blind'] = int(blind.sum())
        ok &= ~blind

        if p['intensity_min'] > 0 and intensities is not None:
            inten = np.asarray(intensities, dtype=np.float64)
            if inten.size == r.size:
                ok &= inten >= p['intensity_min']

        idx = np.rint(th).astype(int) + self.look
        ok &= (idx >= 0) & (idx < self.n)

        bins = np.full(self.n, np.inf)
        np.minimum.at(bins, idx[ok], r[ok])
        return bins

    # ==================================================================
    # 2. ground rejection
    # ==================================================================
    def _reject_ground(self, bins):
        p = self.p
        if not p['ground_reject']:
            return bins
        tilt = math.radians(max(p['lidar_tilt_deg'], 0.1))
        # geometric: beam reaches ground level at h / sin(tilt)
        r_ground = (p['lidar_height_m'] - 0.15) / math.sin(tilt)
        killed = bins > max(r_ground, p['ground_min_m'])
        # dynamic: a wide, near-constant-range arc is the ground, not a wall
        finite = np.isfinite(bins) & (bins >= p['ground_min_m'])
        if finite.sum() >= int(p['ground_arc_deg']):
            med = float(np.median(bins[finite]))
            flat = finite & (np.abs(bins - med) <= p['ground_tol_frac'] * med)
            # longest run of flat bins
            best = run = 0
            for f in flat:
                run = run + 1 if f else 0
                best = max(best, run)
            if best >= int(p['ground_arc_deg']):
                killed |= flat
        self.stats['ground'] = int((killed & np.isfinite(bins)).sum())
        out = bins.copy()
        out[killed] = np.inf
        self.stats['kept'] = int(np.isfinite(out).sum())
        return out

    # ==================================================================
    # 3. bins -> Cartesian clusters
    # ==================================================================
    def _clusters(self, bins):
        p = self.p
        idx = np.where(np.isfinite(bins))[0]
        out = []
        if idx.size == 0:
            return out
        xs = bins[idx] * self.sin[idx]
        ys = bins[idx] * self.cos[idx]
        start = 0
        for k in range(1, idx.size + 1):
            split = (k == idx.size)
            if not split:
                d = math.hypot(xs[k] - xs[k - 1], ys[k] - ys[k - 1])
                split = (idx[k] - idx[k - 1] > 3) or (d > p['cluster_gap_m'])
            if split:
                if k - start >= p['min_cluster_bins']:
                    cx = xs[start:k]
                    cy = ys[start:k]
                    half_w = max(0.1, (cx.max() - cx.min()) / 2.0)
                    out.append((float(cx.mean()), float(cy.mean()), float(half_w)))
                start = k
        self.stats['clusters'] = len(out)
        return out

    # ==================================================================
    # 4. tracking: the memory that survives the blind zone
    # ==================================================================
    def _track(self, clusters, now):
        p = self.p
        dt = 0.1 if self.last_scan_t is None else max(1e-3, now - self.last_scan_t)
        self.last_scan_t = now

        # propagate every track toward the kart
        for t in self.tracks:
            t.prev_y = t.y
            t.y -= self.speed * dt
            t.seen_now = False

        # associate
        speeds = []
        for cx, cy, chw in clusters:
            best, bd = None, p['track_match_m']
            for t in self.tracks:
                d = math.hypot(t.x - cx, t.y - cy)
                if d < bd:
                    best, bd = t, d
            if best is None:
                self.tracks.append(Track(cx, cy, chw, now))
            else:
                if best.seen_now:
                    continue
                moved = best.prev_y - cy
                if 0.0 < moved < p['speed_max_mps'] * dt * 3:
                    speeds.append(moved / dt)
                best.x = 0.5 * best.x + 0.5 * cx
                best.y = cy
                best.half_w = max(best.half_w, chw)
                best.last_t = now
                best.hits += 1
                best.seen_now = True

        if speeds:
            m = float(np.median(speeds))
            self.speed = float(np.clip(0.7 * self.speed + 0.3 * m,
                                       p['speed_min_mps'], p['speed_max_mps']))

        # retire
        keep = []
        for t in self.tracks:
            if t.y < -(p['pass_behind_m'] + p['kart_length_m']):
                continue
            if (now - t.last_t) > p['track_memory_s']:
                continue
            if not t.confirmed(p):
                # a young track must be seen on every scan; sun specks never are
                if not t.seen_now:
                    continue
                if (now - t.first_t) > p['confirm_window_s']:
                    continue
            keep.append(t)
        self.tracks = keep
        self.stats['tracks'] = len(self.tracks)
        self.stats['conf'] = sum(1 for t in self.tracks if t.confirmed(p))

    # ==================================================================
    # 5. gap + required steering, from confirmed tracks only
    # ==================================================================
    def _decide(self, now):
        p = self.p
        hw = p['half_width_m']
        blocked = np.zeros(self.n, dtype=bool)
        front = math.inf
        blocker = None

        for t in self.tracks:
            if not t.confirmed(p):
                continue
            y = t.y - p['front_offset_m']            # clearance from the bumper
            if y <= -p['pass_behind_m']:
                continue
            reach = hw + t.half_w
            if abs(t.x) <= reach and y < front:
                front = y
                blocker = t
            if y > 0.2:
                rng = math.hypot(t.x, t.y)
                a = math.degrees(math.atan2(t.x, max(t.y, 0.05)))
                half = math.degrees(math.asin(min(0.99, reach / max(rng, reach + 0.01))))
                lo = max(0, int(math.floor(a - half)) + self.look)
                hi = min(self.n, int(math.ceil(a + half)) + self.look + 1)
                blocked[lo:hi] = True

        self.front = front
        target = self._choose_target(blocked[self.look - self.win:
                                             self.look + self.win + 1])
        self.has_gap = target is not None
        if target is not None:
            self.target = target

        # geometric steering demand: shift clear_lat sideways before reaching it
        self.need_cmd = 0.0
        if blocker is not None and self.has_gap:
            d = max(blocker.y - p['front_offset_m'], 0.5)
            need = (hw + blocker.half_w + p['clear_lat_m']) - abs(blocker.x)
            if need > 0:
                R = max(d * d / (2.0 * need), p['wheelbase_m'] * 0.8)
                delta = math.degrees(math.atan(p['wheelbase_m'] / R))
                cmd = delta / p['deg_at_full_cmd'] * p['full_cmd']
                away = -1.0 if blocker.x >= 0 else 1.0
                if target is not None and target != 0.0:
                    away = 1.0 if target > 0 else -1.0
                self.need_cmd = away * cmd

        # side commitment
        if self.need_cmd != 0.0:
            s = 1 if self.need_cmd > 0 else -1
            if self.side == 0 or now >= self.side_until:
                self.side = s
                self.side_until = now + p['commit_s']
            elif s != self.side:
                self.need_cmd = abs(self.need_cmd) * self.side   # keep committed side
        return target

    def _choose_target(self, win_blocked):
        p = self.p
        win = self.win
        free = ~win_blocked
        if not free.any():
            return None
        gaps, start = [], None
        for k in range(free.size):
            if free[k] and start is None:
                start = k
            if start is not None and (not free[k] or k == free.size - 1):
                end = k if free[k] else k - 1
                if end - start >= p['min_gap_deg']:
                    gaps.append((start - win, end - win))
                start = None
        best, bs = None, math.inf
        for lo, hi in gaps:
            m = min(p['edge_margin_deg'], (hi - lo) / 2.0)
            t = float(min(max(0.0, lo + m), hi - m))
            if t == 0.0:
                return 0.0
            score = abs(t)
            if self.side and (t > 0) != (self.side > 0):
                score += p['side_flip_penalty_deg']
            if score < bs:
                best, bs = t, score
        return best

    # ==================================================================
    def update_scan(self, ranges, intensities, angle_min, angle_inc,
                    range_min, range_max, now):
        p = self.p
        bins = self._reject_ground(self._bins(ranges, intensities, angle_min,
                                              angle_inc, range_min, range_max))
        self._track(self._clusters(bins), now)
        target = self._decide(now)
        front = self.front

        # ---- mode ----
        if front < p['override_m']:
            raw = OVERRIDE
        elif front < p['avoid_m'] or (target is not None and target != 0.0
                                      and math.isfinite(front)):
            raw = ADVISORY if math.isfinite(front) else CLEAR
        else:
            raw = CLEAR
        self.mode = raw
        if raw == CLEAR and now >= self.side_until:
            self.side = 0

        # ---- stop: only a CONFIRMED track, close, with nowhere to go ----
        stop_now = math.isfinite(front) and (
            (target is None and front < p['override_m'])   # boxed in
            or (front < p['stop_m'] and self.need_cmd == 0.0))
        self.stop_cnt = self.stop_cnt + 1 if stop_now else 0
        if self.stop_cnt >= p['stop_confirm_scans']:
            self.stop_until = now + p['stop_hold_s']

    def stop_active(self, now):
        return now < self.stop_until

    def step(self, now, dt):
        p = self.p
        if self.stop_active(now):
            return STOP, STOP_CMD

        if self.mode == CLEAR or self.need_cmd == 0.0:
            d_raw = 0.0
        elif self.mode == ADVISORY:
            d_raw = float(np.clip(self.need_cmd, -p['max_offset_cmd'], p['max_offset_cmd']))
        else:
            s = 1.0 if self.need_cmd > 0 else -1.0
            d_raw = s * min(max(abs(self.need_cmd), p['min_override_cmd']),
                            p['max_override_cmd'])

        self.d_ema += p['ema_alpha'] * (d_raw - self.d_ema)
        lim = (p['slew_up_per_s'] if abs(self.d_ema) >= abs(self.d_f)
               else p['slew_down_per_s']) * dt
        self.d_f += float(np.clip(self.d_ema - self.d_f, -lim, lim))
        d = int(round(self.d_f))
        if abs(d) < p['deadband_cmd']:
            d = 0
        return self.mode, d


class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_node')
        p = {}
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
            p[k] = self.get_parameter(k).value
        self.p = p
        self.core = AvoidCore(p)
        self.period = 1.0 / p['publish_hz']
        self.last_scan_t = 0.0
        self.last_tick_t = time.monotonic()
        self.stop_sent = False

        self.create_subscription(LaserScan, '/scan', self.scan_callback,
                                 qos_profile_sensor_data)
        self.avoid_pub = self.create_publisher(Int32MultiArray, '/lidar_avoid', 10)
        self.offset_pub = self.create_publisher(Int32, '/lidar_offset', 10)
        self.dbg_pub = (self.create_publisher(String, '/lidar_debug', 10)
                        if p['debug_topic'] else None)
        self.create_timer(self.period, self.tick)
        self.get_logger().info(
            f"lidar_obstacle_node v2: blind<{p['blind_zone_m']}m, "
            f"ground>{(p['lidar_height_m'] - 0.15) / math.sin(math.radians(p['lidar_tilt_deg'])):.1f}m, "
            f"override<{p['override_m']}m, stop<{p['stop_m']}m")

    def scan_callback(self, msg: LaserScan):
        now = time.monotonic()
        try:
            self.core.update_scan(msg.ranges, msg.intensities, msg.angle_min,
                                  msg.angle_increment, msg.range_min,
                                  msg.range_max, now)
        except Exception as e:
            self.get_logger().error(f'scan failed: {e}', throttle_duration_sec=2.0)
            return
        self.last_scan_t = now
        if self.core.stop_active(now) and not self.stop_sent:
            self.publish(STOP, STOP_CMD)
            self.stop_sent = True

    def tick(self):
        now = time.monotonic()
        dt = min(max(now - self.last_tick_t, 0.02), 0.5)
        self.last_tick_t = now
        if now - self.last_scan_t > self.p['scan_timeout_s']:
            return
        mode, value = self.core.step(now, dt)
        self.stop_sent = (mode == STOP)
        self.publish(mode, value)

        c = self.core
        s = c.stats
        line = (f'{MODE_NAMES[mode]} val={value} front='
                f'{"inf" if not math.isfinite(c.front) else f"{c.front:.2f}"}m '
                f'tgt={c.target:.0f}deg v={c.speed:.1f}m/s '
                f'trk={s["tracks"]}/{s["conf"]} clust={s["clusters"]} '
                f'raw={s["raw"]} blind={s["blind"]} grnd={s["ground"]} kept={s["kept"]}')
        if self.dbg_pub is not None:
            m = String()
            m.data = line
            self.dbg_pub.publish(m)
        if mode != CLEAR or value != 0:
            self.get_logger().info(line, throttle_duration_sec=1.0)

    def publish(self, mode, value):
        m = Int32MultiArray()
        m.data = [int(mode), int(value)]
        self.avoid_pub.publish(m)
        o = Int32()
        o.data = int(value)
        self.offset_pub.publish(o)


def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
