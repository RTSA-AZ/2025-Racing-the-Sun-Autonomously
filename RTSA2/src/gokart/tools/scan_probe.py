#!/usr/bin/env python3
"""Orientation + mount check. Run with the lidar driver up, kart parked in the open.
Prints, once a second: the nearest returns in KART coordinates, and the median
range across the front arc (that is the ground / sun floor)."""
import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

ANGLE_OFFSET_DEG = 180.0        # same as the node
POSITIVE_IS_RIGHT = False       # same as the node


class Probe(Node):
    def __init__(self):
        super().__init__('scan_probe')
        self.t = 0.0
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, m):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.t < 1.0:
            return
        self.t = now
        pts = []
        for i, r in enumerate(m.ranges):
            if not math.isfinite(r) or r <= 0.03:
                continue
            raw = math.degrees(m.angle_min + i * m.angle_increment)
            k = (raw + ANGLE_OFFSET_DEG + 180.0) % 360.0 - 180.0
            if not POSITIVE_IS_RIGHT:
                k = -k
            pts.append((r, raw, k))
        if not pts:
            self.get_logger().info('no returns at all')
            return
        pts.sort()
        front = [r for r, _, k in pts if abs(k) <= 45.0]
        front.sort()
        self.get_logger().info(
            'nearest: ' + ' | '.join(f'{r:.2f}m raw{raw:+.0f} KART{k:+.0f}'
                                     for r, raw, k in pts[:6]))
        if front:
            self.get_logger().info(
                f'   front arc: n={len(front)} min={front[0]:.2f} '
                f'median={front[len(front) // 2]:.2f} max={front[-1]:.2f}')


def main():
    rclpy.init()
    rclpy.spin(Probe())


if __name__ == '__main__':
    main()
