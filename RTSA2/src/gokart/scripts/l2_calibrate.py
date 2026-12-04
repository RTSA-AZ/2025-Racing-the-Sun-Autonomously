#!/usr/bin/env python3
"""
Mount calibration for the Unitree L2 on the go-kart.

Step 1 - ground: park on flat, open ground, nothing but road ~6 m ahead.
    python3 l2_calibrate.py --write
  -> measures the road plane in lidar coordinates and saves
     ground_normal + lidar_height_m into config/l2_mount.yaml.

Step 2 - direction check: put ONE cone straight ahead, ~3 m, keep people away.
    python3 l2_calibrate.py --check --write
  -> prints where the cone is in kart coordinates and saves yaw_trim_deg.

Without --write nothing is saved (dry run).  --check reads normal/height from
the yaml unless --normal/--height are given.
"""
import argparse
import math
import os
import time

DEFAULT_YAML = os.path.expanduser('~/ros2_ws/src/gokart/config/l2_mount.yaml')


def load_mount(path):
    d = dict(ground_normal=[-0.6428, 0.0, 0.7660], lidar_height_m=0.50, yaw_trim_deg=0.0)
    if os.path.exists(path):
        import yaml
        with open(path) as f:
            y = yaml.safe_load(f) or {}
        d.update(y.get('l2_obstacle_node', {}).get('ros__parameters', {}))
    return d


def save_mount(path, d):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    n = d['ground_normal']
    with open(path, 'w') as f:
        f.write('# Unitree L2 mount calibration - written by l2_calibrate.py\n'
                '# ground_normal = world UP in lidar coordinates\n'
                'l2_obstacle_node:\n'
                '  ros__parameters:\n'
                f'    ground_normal: [{float(n[0]):.4f}, {float(n[1]):.4f}, {float(n[2]):.4f}]\n'
                f'    lidar_height_m: {float(d["lidar_height_m"]):.3f}\n'
                f'    yaw_trim_deg: {float(d["yaw_trim_deg"]):.1f}\n')
    print(f'\nsaved -> {path}')

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


def build_rotation(normal, yaw_trim_deg=0.0):
    z = np.asarray(normal, dtype=np.float64)
    z /= np.linalg.norm(z)
    lean = np.array([-z[0], -z[1], 0.0])
    if np.linalg.norm(lean) < 0.05:
        lean = np.array([1.0, 0.0, 0.0])
    x = lean - lean.dot(z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    t = math.radians(yaw_trim_deg)
    x, y = math.cos(t) * x + math.sin(t) * y, -math.sin(t) * x + math.cos(t) * y
    return np.vstack([x, y, z])


def collect(topic, frames, timeout=15.0):
    node = Node('l2_calibrate')
    clouds = []

    def cb(msg):
        clouds.append(point_cloud2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float64))

    node.create_subscription(PointCloud2, topic, cb, qos_profile_sensor_data)
    t0 = time.time()
    while len(clouds) < frames and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    if not clouds:
        raise SystemExit(f'No clouds on {topic} - is the driver running?')
    print(f'collected {len(clouds)} clouds, '
          f'{np.mean([c.shape[0] for c in clouds]):.0f} points per cloud on average')
    return np.vstack(clouds)


def fit_ground(P, tilt_deg, height):
    # pre-select points that are near the road under the NOMINAL mount
    n0 = np.array([-math.sin(math.radians(tilt_deg)), 0.0, math.cos(math.radians(tilt_deg))])
    K = P @ build_rotation(n0).T
    K[:, 2] += height
    cand = P[(np.abs(K[:, 2]) < 0.35) & (np.hypot(K[:, 0], K[:, 1]) < 6.0)]
    if cand.shape[0] < 200:
        # nominal guess may be badly off (e.g. lidar yaw) - use everything within 6 m
        cand = P[np.linalg.norm(P, axis=1) < 6.0]
    print(f'{cand.shape[0]} candidate road points')

    rng = np.random.default_rng(0)
    best, best_n = None, 0
    for _ in range(400):
        a, b, c = cand[rng.choice(cand.shape[0], 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-6:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((cand - a) @ n) < 0.03
        if inl.sum() > best_n:
            best, best_n = inl, int(inl.sum())
    Q = cand[best]
    q = Q.mean(axis=0)
    n = np.linalg.svd(Q - q)[2][2]
    c = -n.dot(q)
    if c < 0:                    # orient so the lidar is ABOVE the plane
        n, c = -n, -c
    rms = float(np.sqrt(np.mean(((Q - q) @ n) ** 2)))
    return n, c, best_n / cand.shape[0], rms


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/unilidar/cloud')
    ap.add_argument('--frames', type=int, default=20)
    ap.add_argument('--tilt', type=float, default=40.0, help='nominal dome tilt from vertical')
    ap.add_argument('--nominal-height', type=float, default=0.50)
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--normal', type=float, nargs=3)
    ap.add_argument('--height', type=float)
    ap.add_argument('--yaw', type=float)
    ap.add_argument('--yaml', default=DEFAULT_YAML)
    ap.add_argument('--write', action='store_true', help='save the result into --yaml')
    a = ap.parse_args()

    mount = load_mount(a.yaml)
    if a.normal is None:
        a.normal = mount['ground_normal']
    if a.height is None:
        a.height = mount['lidar_height_m']
    if a.yaw is None:
        a.yaw = mount['yaw_trim_deg']

    rclpy.init()
    P = collect(a.topic, a.frames)

    if not a.check:
        n, h, frac, rms = fit_ground(P, a.tilt, a.nominal_height)
        tilt = math.degrees(math.acos(np.clip(n[2], -1, 1)))
        lean_az = math.degrees(math.atan2(-n[1], -n[0]))
        print('\n=== ground plane ===')
        print(f'inliers {100 * frac:.0f}%   rms {100 * rms:.1f} cm')
        print(f'lidar height above road : {h:.3f} m')
        print(f'dome tilt from vertical : {tilt:.1f} deg')
        print(f'dome leans toward lidar azimuth {lean_az:.1f} deg '
              f'(0 = lidar +x, 90 = lidar +y)')
        print('\nparameters for l2_obstacle_node:')
        print(f'  -p ground_normal:="[{n[0]:.4f}, {n[1]:.4f}, {n[2]:.4f}]" '
              f'-p lidar_height_m:={h:.3f}')
        if a.write:
            mount.update(ground_normal=[float(v) for v in n], lidar_height_m=float(h),
                         yaw_trim_deg=0.0)
            save_mount(a.yaml, mount)
        print('\nnext: one cone ~3 m straight ahead, then')
        print('  python3 l2_calibrate.py --check --write')
    else:
        K = P @ build_rotation(a.normal, a.yaw).T
        K[:, 2] += a.height
        m = (K[:, 0] > 0.3) & (K[:, 0] < 6.0) & (np.abs(K[:, 1]) < 3.0) \
            & (K[:, 2] > 0.10) & (K[:, 2] < 1.5)
        road = (K[:, 0] > 0.5) & (K[:, 0] < 6.0) & (np.abs(K[:, 2]) < 0.05)
        print(f'road points within +-5 cm of z=0: {100 * road.sum() / max(1, ((K[:, 0] > 0.5) & (K[:, 0] < 6.0)).sum()):.0f}% of points 0.5-6 m ahead')
        if m.sum() < 5:
            raise SystemExit('No object found 0.3-6 m ahead, 10-150 cm tall.')
        O = K[m]
        x, y, top = np.median(O[:, 0]), np.median(O[:, 1]), O[:, 2].max()
        ang = math.degrees(math.atan2(y, x))
        print('\n=== object ===')
        print(f'{O.shape[0]} points  ({O.shape[0] / a.frames:.1f} per cloud)')
        print(f'forward {x:.2f} m   left {y:+.2f} m   top {top:.2f} m above road')
        print(f'bearing {ang:+.1f} deg (+ = LEFT)')
        print(f'\nIf the cone is really straight ahead: yaw_trim_deg = {a.yaw + ang:.1f}')
        if a.write:
            mount.update(ground_normal=list(a.normal), lidar_height_m=a.height,
                         yaw_trim_deg=a.yaw + ang)
            save_mount(a.yaml, mount)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
