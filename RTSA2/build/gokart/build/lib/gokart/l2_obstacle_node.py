#!/usr/bin/env python3
"""
Unitree L2 obstacle avoidance for the go-kart  (/unilidar/cloud -> /lidar_avoid)

Self-contained (no dependency on the old RPLidar C1 node).

Pipeline, once per cloud (~12 Hz):
  1. rotate every point into the KART frame (x fwd, y left, z up, z = 0 on the road)
     using the mount calibration in config/l2_mount.yaml (from l2_calibrate.py)
  2. re-fit the road plane (removes kart pitch/roll and gentle slopes)
  3. obstacle point = ahead of the lidar, z_min_m..z_max_m above the road, within range
  4. 1-degree bins across the front (+ = RIGHT), nearest range per bin
  5. bins -> clusters (one cluster ~ one object) -> short-memory tracks
  6. free gap nearest straight ahead + steering needed to pass the closest
     blocking object with clear_lat_m of clearance
Output, 10 Hz (same interface as before, so yolop_node is unchanged):
  /lidar_avoid   Int32MultiArray [mode, value]   0 CLEAR, 1 ADVISORY, 2 OVERRIDE, 3 STOP
  /lidar_offset  Int32           9999 on STOP, else value
  /lidar_debug   String          one diagnostics line per tick
  /l2_obstacles  PointCloud2     obstacle points in frame 'base_link' (RViz)

Sign convention: POSITIVE value = steer RIGHT (same as steering_cmd).
"""
import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Int32, Int32MultiArray, String
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

STOP_CMD = 9999
CLEAR, ADVISORY, OVERRIDE, STOP = 0, 1, 2, 3
MODE_NAMES = ('CLEAR', 'ADVISORY', 'OVERRIDE', 'STOP')

DEFAULTS = dict(
    cloud_topic='/unilidar/cloud',

    # ---------------- mount calibration (config/l2_mount.yaml) ----------------
    ground_normal=[-0.6428, 0.0, 0.7660],  # world UP in lidar coords (placeholder: 40 deg tilt)
    lidar_height_m=0.50,
    yaw_trim_deg=0.0,          # rotates "forward" to the LEFT by this much

    # ---------------- 3D gating ----------------
    x_min_m=0.15,              # ignore points closer than this ahead of the lidar (mount, bumper)
    z_min_m=0.10,              # obstacle must rise this far above the road
    z_max_m=1.80,              # ignore anything higher (branches, signs)
    max_range_m=10.0,
    ground_fit=True,
    ground_fit_band_m=0.15,
    ground_fit_max_deg=8.0,
    accumulate_frames=2,       # clouds merged per decision (L2 clouds are sparse)
    min_points_per_bin=1,

    # ---------------- geometry ----------------
    look_deg=60,               # bins kept either side of straight ahead
    window_deg=45,             # may only steer toward angles inside +-this
    half_width_m=0.75,         # kart half width (0.6) + margin
    wheelbase_m=1.5,           # MEASURE: front axle to rear axle

    # ---------------- clustering / tracking ----------------
    cluster_gap_m=0.5,         # gap that splits two objects
    min_cluster_bins=2,
    confirm_hits=2,            # clouds an object must be seen in before it counts
    track_match_m=0.6,
    track_memory_s=1.0,        # keep an unseen object this long (L2 sees close, little memory needed)
    pass_behind_m=0.5,         # drop an object once it is this far behind the lidar
    speed_mps=3.0,             # closing speed guess until measured
    speed_min_mps=0.5,
    speed_max_mps=8.0,

    # ---------------- decision distances ----------------
    avoid_m=7.0,               # start nudging (ADVISORY)
    override_m=4.5,            # lidar takes the wheel (OVERRIDE)
    stop_m=2.0,                # no way past this close -> STOP
    clear_lat_m=1.0,           # sideways clearance to aim for when passing
    commit_s=2.5,              # hold a chosen side at least this long

    # ---------------- steering output ----------------
    deg_at_full_cmd=60.0,      # wheel angle at steering_cmd = full_cmd
    full_cmd=400.0,
    max_offset_cmd=250.0,      # ADVISORY ceiling
    max_override_cmd=400.0,    # OVERRIDE ceiling
    min_override_cmd=120.0,    # OVERRIDE floor

    # ---------------- output filters ----------------
    ema_alpha=0.6,
    slew_up_per_s=900.0,
    slew_down_per_s=400.0,
    deadband_cmd=10.0,
    edge_margin_deg=4.0,
    min_gap_deg=4.0,
    side_flip_penalty_deg=12.0,
    stop_confirm_frames=3,
    stop_hold_s=0.8,

    publish_hz=10.0,
    cloud_timeout_s=0.3,
    debug_topic=True,
    publish_tf=True,           # static TF base_link -> lidar_frame from the calibration (RViz)
    lidar_frame='unilidar_lidar',
)


# ======================================================================
# geometry
# ======================================================================
def build_rotation(normal, yaw_trim_deg):
    """Rows = kart axes (fwd, left, up) in lidar coords.  p_kart = R @ p_lidar."""
    z = np.asarray(normal, dtype=np.float64)
    z /= np.linalg.norm(z)
    lean = np.array([-z[0], -z[1], 0.0])     # dome leans forward -> "up" leans back
    if np.linalg.norm(lean) < 0.05:          # dome nearly vertical: use lidar +x
        lean = np.array([1.0, 0.0, 0.0])
    x = lean - lean.dot(z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    t = math.radians(yaw_trim_deg)
    x, y = math.cos(t) * x + math.sin(t) * y, -math.sin(t) * x + math.cos(t) * y
    return np.vstack([x, y, z])


def rot_to_quat(m):
    """3x3 rotation matrix -> quaternion (x, y, z, w)."""
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s)
    if m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        return (0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)
    if m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        return ((m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)
    s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
    return ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s)


class Track:
    """One object in kart coordinates: lat = sideways (+ RIGHT), fwd = ahead of the lidar."""
    __slots__ = ('lat', 'fwd', 'half_w', 'first_t', 'last_t', 'hits', 'seen_now', 'prev_fwd')

    def __init__(self, lat, fwd, half_w, t):
        self.lat, self.fwd, self.half_w = lat, fwd, half_w
        self.first_t = self.last_t = t
        self.hits = 1
        self.seen_now = True
        self.prev_fwd = fwd


# ======================================================================
# algorithm (no ROS)
# ======================================================================
class L2Avoid:
    def __init__(self, p):
        self.p = p
        self.R = build_rotation(p['ground_normal'], p['yaw_trim_deg'])
        self.look = int(p['look_deg'])
        self.n = 2 * self.look + 1
        self.win = int(p['window_deg'])
        deg = np.arange(self.n) - self.look           # bin -> angle, + = right
        self.sin = np.sin(np.radians(deg))
        self.cos = np.cos(np.radians(deg))
        self.frames = deque(maxlen=max(1, int(p['accumulate_frames'])))

        self.tracks = []
        self.speed = p['speed_mps']
        self.last_cloud_t = None
        self.side = 0
        self.side_until = 0.0
        self.target = 0.0
        self.front = math.inf
        self.need_cmd = 0.0
        self.mode = CLEAR
        self.stop_cnt = 0
        self.stop_until = 0.0
        self.d_ema = 0.0
        self.d_f = 0.0
        self.obstacle_pts = np.zeros((0, 3), dtype=np.float32)
        self.stats = dict(pts=0, road=0, obs=0, bins=0, clusters=0, tracks=0, conf=0, gfit=False)

    # ---------------- 1-2. cloud -> kart frame, road re-fit ----------------
    def _to_kart(self, P):
        p = self.p
        K = P @ self.R.T
        K[:, 2] += p['lidar_height_m']
        self.stats['gfit'] = False
        if not p['ground_fit']:
            return K
        m = ((np.abs(K[:, 2]) < p['ground_fit_band_m']) & (K[:, 0] > 0.5)
             & (K[:, 0] < 8.0) & (np.abs(K[:, 1]) < 3.0))
        if m.sum() < 150:
            return K
        A = np.c_[K[m, 0], K[m, 1], np.ones(int(m.sum()))]
        zz = K[m, 2]
        coef = np.linalg.lstsq(A, zz, rcond=None)[0]
        keep = np.abs(zz - A @ coef) < 0.05           # one outlier-rejection pass
        if keep.sum() > 100:
            coef = np.linalg.lstsq(A[keep], zz[keep], rcond=None)[0]
        a, b, c = coef
        lim = math.tan(math.radians(p['ground_fit_max_deg']))
        if abs(a) > lim or abs(b) > lim or abs(c) > 0.2:
            return K                                   # not a believable road plane
        self.stats['gfit'] = True
        K[:, 2] -= a * K[:, 0] + b * K[:, 1] + c
        return K

    # ---------------- 3-4. obstacle points -> 1-degree bins ----------------
    def _bins(self, K):
        p = self.p
        x, y, z = K[:, 0], K[:, 1], K[:, 2]
        ahead = x > p['x_min_m']
        self.stats['road'] = int((ahead & (z <= p['z_min_m'])).sum())
        m = ahead & (z > p['z_min_m']) & (z < p['z_max_m'])
        r = np.hypot(x, y)
        m &= r <= p['max_range_m']
        idx = np.rint(np.degrees(np.arctan2(-y, x))).astype(int) + self.look
        m &= (idx >= 0) & (idx < self.n)
        self.obstacle_pts = K[m].astype(np.float32)
        self.stats['obs'] = int(m.sum())

        self.frames.append((idx[m], r[m]))
        all_idx = np.concatenate([f[0] for f in self.frames])
        all_r = np.concatenate([f[1] for f in self.frames])
        bins = np.full(self.n, np.inf)
        np.minimum.at(bins, all_idx, all_r)
        if p['min_points_per_bin'] > 1:
            cnt = np.bincount(all_idx, minlength=self.n)
            bins[cnt < p['min_points_per_bin']] = np.inf
        self.stats['bins'] = int(np.isfinite(bins).sum())
        return bins

    # ---------------- 5a. bins -> clusters ----------------
    def _clusters(self, bins):
        p = self.p
        idx = np.where(np.isfinite(bins))[0]
        out = []
        if idx.size:
            lat = bins[idx] * self.sin[idx]
            fwd = bins[idx] * self.cos[idx]
            start = 0
            for k in range(1, idx.size + 1):
                split = k == idx.size
                if not split:
                    d = math.hypot(lat[k] - lat[k - 1], fwd[k] - fwd[k - 1])
                    split = (idx[k] - idx[k - 1] > 3) or (d > p['cluster_gap_m'])
                if split:
                    if k - start >= p['min_cluster_bins']:
                        cl, cf = lat[start:k], fwd[start:k]
                        out.append((float(cl.mean()), float(cf.min()),
                                    max(0.1, float(cl.max() - cl.min()) / 2.0)))
                    start = k
        self.stats['clusters'] = len(out)
        return out

    # ---------------- 5b. clusters -> tracks ----------------
    def _track(self, clusters, now):
        p = self.p
        dt = 0.083 if self.last_cloud_t is None else max(1e-3, now - self.last_cloud_t)
        self.last_cloud_t = now

        for t in self.tracks:                         # objects move toward the kart
            t.prev_fwd = t.fwd
            t.fwd -= self.speed * dt
            t.seen_now = False

        speeds = []
        for cl, cf, chw in clusters:
            best, bd = None, p['track_match_m']
            for t in self.tracks:
                d = math.hypot(t.lat - cl, t.fwd - cf)
                if d < bd and not t.seen_now:
                    best, bd = t, d
            if best is None:
                self.tracks.append(Track(cl, cf, chw, now))
                continue
            moved = best.prev_fwd - cf
            if 0.0 < moved < p['speed_max_mps'] * dt * 3:
                speeds.append(moved / dt)
            best.lat = 0.5 * best.lat + 0.5 * cl
            best.fwd = cf
            best.half_w = max(0.5 * best.half_w + 0.5 * chw, chw)
            best.last_t = now
            best.hits += 1
            best.seen_now = True

        if speeds:
            self.speed = float(np.clip(0.7 * self.speed + 0.3 * float(np.median(speeds)),
                                       p['speed_min_mps'], p['speed_max_mps']))

        self.tracks = [t for t in self.tracks
                       if t.fwd > -p['pass_behind_m']
                       and now - t.last_t <= p['track_memory_s']
                       and (t.hits >= p['confirm_hits'] or t.seen_now)]
        self.stats['tracks'] = len(self.tracks)
        self.stats['conf'] = sum(1 for t in self.tracks if t.hits >= p['confirm_hits'])

    # ---------------- 6. gap + steering demand ----------------
    def _choose_target(self, win_blocked):
        p = self.p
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
                    gaps.append((start - self.win, end - self.win))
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

    def _decide(self, now):
        p = self.p
        hw = p['half_width_m']
        blocked = np.zeros(self.n, dtype=bool)
        front, blocker = math.inf, None

        for t in self.tracks:
            if t.hits < p['confirm_hits']:
                continue
            reach = hw + t.half_w
            if abs(t.lat) <= reach and t.fwd < front:
                front, blocker = t.fwd, t
            if t.fwd > 0.2:
                rng = math.hypot(t.lat, t.fwd)
                a = math.degrees(math.atan2(t.lat, t.fwd))
                half = math.degrees(math.asin(min(0.99, reach / max(rng, reach + 0.01))))
                lo = max(0, int(math.floor(a - half)) + self.look)
                hi = min(self.n, int(math.ceil(a + half)) + self.look + 1)
                blocked[lo:hi] = True

        self.front = front
        target = self._choose_target(blocked[self.look - self.win:self.look + self.win + 1])
        if target is not None:
            self.target = target

        # steering needed to move sideways by `need` before reaching the object
        self.need_cmd = 0.0
        if blocker is not None and target is not None:
            d = max(blocker.fwd, 0.5)
            need = (hw + blocker.half_w + p['clear_lat_m']) - abs(blocker.lat)
            if need > 0:
                R = max(d * d / (2.0 * need), p['wheelbase_m'] * 0.8)
                delta = math.degrees(math.atan(p['wheelbase_m'] / R))
                cmd = delta / p['deg_at_full_cmd'] * p['full_cmd']
                away = -1.0 if blocker.lat >= 0 else 1.0
                if target != 0.0:
                    away = 1.0 if target > 0 else -1.0
                self.need_cmd = away * cmd

        # stay on the chosen side for commit_s
        if self.need_cmd != 0.0:
            s = 1 if self.need_cmd > 0 else -1
            if self.side == 0 or now >= self.side_until:
                self.side, self.side_until = s, now + p['commit_s']
            elif s != self.side:
                self.need_cmd = abs(self.need_cmd) * self.side
        return target

    # ---------------- per cloud ----------------
    def update_cloud(self, P, now):
        p = self.p
        self.stats['pts'] = int(P.shape[0])
        bins = self._bins(self._to_kart(P))
        self._track(self._clusters(bins), now)
        target = self._decide(now)
        front = self.front

        if front < p['override_m']:
            self.mode = OVERRIDE
        elif front < p['avoid_m']:
            self.mode = ADVISORY
        else:
            self.mode = CLEAR
        if self.mode == CLEAR and now >= self.side_until:
            self.side = 0

        stop_now = math.isfinite(front) and (
            (target is None and front < p['override_m'])        # boxed in
            or (front < p['stop_m'] and self.need_cmd == 0.0))  # too close, no way past
        self.stop_cnt = self.stop_cnt + 1 if stop_now else 0
        if self.stop_cnt >= p['stop_confirm_frames']:
            self.stop_until = now + p['stop_hold_s']

    def stop_active(self, now):
        return now < self.stop_until

    # ---------------- per 10 Hz tick: smoothed output ----------------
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
            d_raw = s * min(max(abs(self.need_cmd), p['min_override_cmd']), p['max_override_cmd'])

        self.d_ema += p['ema_alpha'] * (d_raw - self.d_ema)
        lim = (p['slew_up_per_s'] if abs(self.d_ema) >= abs(self.d_f)
               else p['slew_down_per_s']) * dt
        self.d_f += float(np.clip(self.d_ema - self.d_f, -lim, lim))
        d = int(round(self.d_f))
        if abs(d) < p['deadband_cmd']:
            d = 0
        return self.mode, d


# ======================================================================
# ROS node
# ======================================================================
class L2ObstacleNode(Node):
    def __init__(self):
        super().__init__('l2_obstacle_node')
        p = {}
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
            p[k] = self.get_parameter(k).value
        self.p = p
        self.core = L2Avoid(p)
        self.last_cloud_t = 0.0
        self.last_tick_t = time.monotonic()
        self.stop_sent = False

        self.create_subscription(PointCloud2, p['cloud_topic'], self.cloud_callback,
                                 qos_profile_sensor_data)
        self.avoid_pub = self.create_publisher(Int32MultiArray, '/lidar_avoid', 10)
        self.offset_pub = self.create_publisher(Int32, '/lidar_offset', 10)
        self.obs_pub = self.create_publisher(PointCloud2, '/l2_obstacles', 5)
        self.dbg_pub = (self.create_publisher(String, '/lidar_debug', 10)
                        if p['debug_topic'] else None)
        self.create_timer(1.0 / p['publish_hz'], self.tick)

        if p['publish_tf']:
            # where the lidar sits on the kart: base_link = road point under the lidar,
            # x forward, y left, z up  ->  RViz can show the raw cloud upright
            self.tf_pub = StaticTransformBroadcaster(self)
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = 'base_link'
            tf.child_frame_id = p['lidar_frame']
            tf.transform.translation.z = float(p['lidar_height_m'])
            q = rot_to_quat(self.core.R)
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = (float(v) for v in q)
            self.tf_pub.sendTransform(tf)

        tilt = math.degrees(math.acos(float(np.clip(self.core.R[2, 2], -1, 1))))
        self.get_logger().info(
            f"l2_obstacle_node: height={p['lidar_height_m']:.2f}m tilt={tilt:.1f}deg "
            f"obstacle z=[{p['z_min_m']},{p['z_max_m']}]m "
            f"avoid<{p['avoid_m']}m override<{p['override_m']}m stop<{p['stop_m']}m")

    def cloud_callback(self, msg: PointCloud2):
        now = time.monotonic()
        try:
            P = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'),
                                               skip_nans=True).astype(np.float64)
            self.core.update_cloud(P, now)
            if self.obs_pub.get_subscription_count() > 0:
                hdr = msg.header
                hdr.frame_id = 'base_link'
                self.obs_pub.publish(point_cloud2.create_cloud_xyz32(hdr, self.core.obstacle_pts))
        except Exception as e:
            self.get_logger().error(f'cloud failed: {e}', throttle_duration_sec=2.0)
            return
        self.last_cloud_t = now
        if self.core.stop_active(now) and not self.stop_sent:
            self.publish(STOP, STOP_CMD)
            self.stop_sent = True

    def tick(self):
        now = time.monotonic()
        dt = min(max(now - self.last_tick_t, 0.02), 0.5)
        self.last_tick_t = now
        if now - self.last_cloud_t > self.p['cloud_timeout_s']:
            return
        mode, value = self.core.step(now, dt)
        self.stop_sent = mode == STOP
        self.publish(mode, value)

        c, s = self.core, self.core.stats
        line = (f'{MODE_NAMES[mode]} val={value} front='
                f'{"inf" if not math.isfinite(c.front) else f"{c.front:.2f}"}m '
                f'tgt={c.target:.0f}deg v={c.speed:.1f}m/s '
                f'trk={s["tracks"]}/{s["conf"]} clust={s["clusters"]} '
                f'pts={s["pts"]} road={s["road"]} obs={s["obs"]} bins={s["bins"]} '
                f'gfit={"ok" if s["gfit"] else "no"}')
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
    node = L2ObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
