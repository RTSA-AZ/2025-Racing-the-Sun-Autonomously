import math
import os
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Float32, UInt8


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class PathFollower(Node):
    def __init__(self):
        super().__init__("path_follower")
        self.declare_parameters(
            "",
            [
                ("odom_topic", "/localization/odometry"),
                ("target_path_topic", "/mission_path"),
                ("path_csv", ""),
                ("path_frame", "map"),
                ("lookahead_m", 4.0),
                ("wheelbase_m", 1.2),
                ("max_steer_deg", 35.0),
                ("curv_mid_thresh", 0.12),
                ("curv_low_thresh", 0.06),
                ("tier_stop_on_loss", True),
                ("centerline_topic", "/cv/centerline"),
                ("centerline_gain_deg", 12.0),
                ("centerline_max_deg", 10.0),
                ("centerline_timeout_sec", 0.5),
                ("centerline_weight", 0.5),
                ("path_pub_topic", "/nav/current_path"),
            ],
        )

        self.path_pts: List[Tuple[float, float]] = []
        self.path_frame = self.get_parameter("path_frame").value
        self.cent_err = None
        self.cent_stamp = None

        self.pub_steer = self.create_publisher(Float32, "/nav/steering_deg", 10)
        self.pub_tier = self.create_publisher(UInt8, "/nav/speed_tier", 10)
        self.path_pub = self.create_publisher(Path, self.get_parameter("path_pub_topic").value, 1)

        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self.on_odom, 10
        )
        self.create_subscription(
            Path, self.get_parameter("target_path_topic").value, self.on_path, 10
        )
        self.create_subscription(
            Path, self.get_parameter("centerline_topic").value, self.on_centerline, 10
        )

        csv_path = self.get_parameter("path_csv").value
        if csv_path:
            try:
                pts = self._load_csv(csv_path)
                if pts:
                    self.path_pts = pts
                    self._publish_path()
                    self.get_logger().info(f"Loaded {len(pts)} path points from {csv_path}")
            except Exception as e:
                self.get_logger().warn(f"Failed to load path_csv {csv_path}: {e}")

    def _load_csv(self, path: str) -> List[Tuple[float, float]]:
        pts = []
        abspath = path
        if not os.path.isabs(path):
            abspath = os.path.abspath(os.path.join(os.getcwd(), path))
        with open(abspath, "r") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                parts = line.split(",")
                if len(parts) < 2:
                    continue
                try:
                    x = float(parts[0])
                    y = float(parts[1])
                    pts.append((x, y))
                except ValueError:
                    continue
        return pts

    def on_path(self, msg: Path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not pts:
            return
        self.path_pts = pts
        self.path_frame = msg.header.frame_id or self.path_frame
        self._publish_path()

    def on_centerline(self, msg: Path):
        if not msg.poses:
            return
        xs = np.array([p.pose.position.x for p in msg.poses], dtype=np.float32)
        ys = np.array([p.pose.position.y for p in msg.poses], dtype=np.float32)
        if xs.size < 3:
            return
        x_min = float(xs.min())
        x_max = float(xs.max())
        width = max(1.0, x_max - x_min)
        center = 0.5 * (x_max + x_min)
        idx = int(np.argmax(ys))
        x_bottom = float(xs[idx])
        e_norm = (x_bottom - center) / max(width * 0.5, 1.0)
        self.cent_err = float(np.clip(e_norm, -2.0, 2.0))
        self.cent_stamp = self.get_clock().now()

    def _publish_path(self):
        if not self.path_pts:
            return
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.path_frame
        for x, y in self.path_pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    def _pick_lookahead(self, pos: Tuple[float, float], lookahead: float) -> Optional[Tuple[float, float]]:
        if len(self.path_pts) < 2:
            return None
        px, py = pos
        dists = [math.hypot(px - x, py - y) for x, y in self.path_pts]
        idx = int(np.argmin(dists))
        accum = 0.0
        for i in range(idx, len(self.path_pts) - 1):
            x0, y0 = self.path_pts[i]
            x1, y1 = self.path_pts[i + 1]
            seg = math.hypot(x1 - x0, y1 - y0)
            accum += seg
            if accum >= lookahead:
                return (x1, y1)
        return self.path_pts[-1]

    def on_odom(self, msg: Odometry):
        if not self.path_pts:
            if self.get_parameter("tier_stop_on_loss").value:
                self.pub_tier.publish(UInt8(data=0))
            return

        pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        lookahead = float(self.get_parameter("lookahead_m").value)
        target = self._pick_lookahead(pos, lookahead)
        if target is None:
            self.pub_tier.publish(UInt8(data=0))
            return
        dx = target[0] - pos[0]
        dy = target[1] - pos[1]
        dist = max(1e-3, math.hypot(dx, dy))
        path_heading = math.atan2(dy, dx)
        alpha = normalize_angle(path_heading - yaw)

        wheelbase = float(self.get_parameter("wheelbase_m").value)
        steer_rad = math.atan2(2.0 * wheelbase * math.sin(alpha), dist)
        steer_deg = math.degrees(steer_rad)
        max_deg = float(self.get_parameter("max_steer_deg").value)

        # Blend in centerline correction if fresh
        if self.cent_err is not None and self.cent_stamp is not None:
            age = (self.get_clock().now() - self.cent_stamp).nanoseconds * 1e-9
            if age <= float(self.get_parameter("centerline_timeout_sec").value):
                gain = float(self.get_parameter("centerline_gain_deg").value)
                max_corr = float(self.get_parameter("centerline_max_deg").value)
                weight = float(self.get_parameter("centerline_weight").value)
                corr = np.clip(self.cent_err * gain, -max_corr, max_corr)
                steer_deg = steer_deg * (1.0 - weight) + float(corr) * weight

        steer_deg = float(np.clip(steer_deg, -max_deg, max_deg))
        self.pub_steer.publish(Float32(data=steer_deg))

        curv = abs(steer_rad) / dist
        k_mid = float(self.get_parameter("curv_mid_thresh").value)
        k_low = float(self.get_parameter("curv_low_thresh").value)
        if curv > k_mid:
            tier = 1
        elif curv > k_low:
            tier = 2
        else:
            tier = 3
        self.pub_tier.publish(UInt8(data=int(tier)))


def main():
    rclpy.init()
    node = PathFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

