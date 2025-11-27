#!/usr/bin/env python3
import os
from typing import List, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy


def load_csv_points(path: str) -> List[Tuple[float, float]]:
    pts: List[Tuple[float, float]] = []
    with open(path, "r") as f:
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


class MissionPathPublisher(Node):
    """
    Publishes a mission path as nav_msgs/Path so Pi-C's path follower has waypoints.
    - path_csv: optional CSV of x,y rows.
    - Defaults to a simple rectangle loop in the map frame if no file is provided.
    """

    def __init__(self):
        super().__init__("mission_path_publisher")
        self.declare_parameters(
            "",
            [
                ("path_topic", "/mission_path"),
                ("frame_id", "map"),
                ("path_csv", ""),
                ("publish_rate_hz", 0.5),
            ],
        )

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher_ = self.create_publisher(Path, self.get_parameter("path_topic").value, qos)
        self.path_msg = self._build_path()

        rate_hz = max(0.1, float(self.get_parameter("publish_rate_hz").value))
        self.timer = self.create_timer(1.0 / rate_hz, self._publish)
        self._publish()

    def _default_path(self) -> List[Tuple[float, float]]:
        # Simple 20 m x 10 m rectangle loop around the origin.
        return [
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, 10.0),
            (0.0, 10.0),
            (0.0, 0.0),
        ]

    def _build_path(self) -> Path:
        csv_path = str(self.get_parameter("path_csv").value)
        pts: List[Tuple[float, float]] = []
        if csv_path:
            resolved = csv_path
            if not os.path.isabs(resolved):
                resolved = os.path.abspath(csv_path)
            try:
                pts = load_csv_points(resolved)
                if pts:
                    self.get_logger().info(f"Loaded {len(pts)} waypoints from {resolved}")
                else:
                    self.get_logger().warn(f"No valid points found in {resolved}; using default loop")
            except Exception as exc:
                self.get_logger().warn(f"Failed to load path CSV {resolved}: {exc}; using default loop")
        if not pts:
            pts = self._default_path()

        path = Path()
        path.header.frame_id = str(self.get_parameter("frame_id").value)
        for x, y in pts:
            ps = PoseStamped()
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        return path

    def _publish(self):
        # Update stamp so late subscribers still see fresh timing.
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(self.path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionPathPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
