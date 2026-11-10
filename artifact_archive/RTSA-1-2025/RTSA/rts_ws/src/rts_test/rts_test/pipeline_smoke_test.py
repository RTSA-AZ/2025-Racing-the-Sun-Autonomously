#!/usr/bin/env python3
import math
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Type

import rclpy
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.task import Future
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32, UInt8


Validator = Callable[[object], Optional[str]]


@dataclass
class TopicSpec:
    topic: str
    msg_type: Type
    detail: str
    min_count: int = 1
    validator: Optional[Validator] = None


def _finite(val: float) -> bool:
    return math.isfinite(val)


def validate_odom(msg: Odometry) -> Optional[str]:
    p = msg.pose.pose.position
    o = msg.pose.pose.orientation
    if not all(_finite(v) for v in (p.x, p.y, p.z, o.x, o.y, o.z, o.w)):
        return "non-finite pose"
    if abs(o.x) + abs(o.y) + abs(o.z) + abs(o.w) < 1e-4:
        return "zero orientation"
    return None


def validate_path(msg: Path, need_points: int = 3) -> Optional[str]:
    if len(msg.poses) < need_points:
        return f"too few poses ({len(msg.poses)})"
    return None


def validate_scan(msg: LaserScan) -> Optional[str]:
    if not msg.ranges:
        return "empty ranges"
    finite_vals = [r for r in msg.ranges if math.isfinite(r)]
    if not finite_vals:
        return "no finite ranges"
    if min(finite_vals) <= 0.0:
        return "non-positive range detected"
    return None


def validate_map(msg: OccupancyGrid) -> Optional[str]:
    if msg.info.width == 0 or msg.info.height == 0:
        return "zero map size"
    if not msg.data:
        return "empty map data"
    return None


def validate_steer(msg: Float32) -> Optional[str]:
    if not math.isfinite(msg.data):
        return "non-finite steering"
    if abs(msg.data) > 90.0:
        return f"steering out of range ({msg.data:.1f})"
    return None


def validate_tier(msg: UInt8) -> Optional[str]:
    if msg.data > 5:
        return f"tier out of range ({int(msg.data)})"
    return None


def validate_image(msg: Image) -> Optional[str]:
    if msg.width == 0 or msg.height == 0:
        return "zero-dimension image"
    if not msg.data:
        return "empty image data"
    return None


class PipelineSmokeTest(Node):
    """
    Checks both topic liveliness and basic data quality.
    Usage example:
        ros2 run rts_test pipeline_smoke_test --ros-args -p mode:=pi_c -p timeout_sec:=8.0
    """

    def __init__(self):
        super().__init__("pipeline_smoke_test")
        self.declare_parameters(
            "",
            [
                ("mode", "full"),
                ("timeout_sec", 10.0),
                ("odom_topic", "/localization/odometry"),
                ("centerline_topic", "/cv/centerline"),
                ("steering_topic", "/cv/steering_deg"),
                ("mission_path_topic", "/mission_path"),
                ("scan_topic", "/scan"),
                ("map_topic", "/map"),
                ("nav_steer_topic", "/nav/steering_deg"),
                ("cmd_steer_topic", "/cmd/steering_deg"),
                ("cmd_tier_topic", "/cmd/speed_tier"),
                ("pano_topic", "/camera/pano"),
            ],
        )

        self.specs = self._build_specs()
        self.received: Dict[str, float] = {spec.topic: 0.0 for spec in self.specs}
        self.counts: Dict[str, int] = {spec.topic: 0 for spec in self.specs}
        self.issues: Dict[str, List[str]] = {spec.topic: [] for spec in self.specs}
        qos = QoSProfile(depth=5)

        for spec in self.specs:
            self.create_subscription(
                spec.msg_type,
                spec.topic,
                lambda msg, s=spec: self._on_msg(s, msg),
                qos,
            )

        timeout = float(self.get_parameter("timeout_sec").value)
        self.deadline = time.time() + timeout
        self.stop_future: Future = Future()
        self.timer = self.create_timer(0.5, self._tick)
        mode = str(self.get_parameter("mode").value)
        self.get_logger().info(
            f"Watching {len(self.specs)} topics for mode '{mode}' for up to {timeout:.1f}s"
        )

    def _build_specs(self) -> List[TopicSpec]:
        mode = str(self.get_parameter("mode").value).lower()
        odom_topic = str(self.get_parameter("odom_topic").value)
        centerline_topic = str(self.get_parameter("centerline_topic").value)
        steering_topic = str(self.get_parameter("steering_topic").value)
        mission_path_topic = str(self.get_parameter("mission_path_topic").value)
        scan_topic = str(self.get_parameter("scan_topic").value)
        map_topic = str(self.get_parameter("map_topic").value)
        nav_steer_topic = str(self.get_parameter("nav_steer_topic").value)
        cmd_steer_topic = str(self.get_parameter("cmd_steer_topic").value)
        cmd_tier_topic = str(self.get_parameter("cmd_tier_topic").value)
        pano_topic = str(self.get_parameter("pano_topic").value)

        specs: List[TopicSpec] = []

        if mode in ("pi_a", "full"):
            specs.extend(
                [
                    TopicSpec(
                        steering_topic,
                        Float32,
                        "vision steering from Pi A",
                        validator=validate_steer,
                    ),
                    TopicSpec(
                        centerline_topic,
                        Path,
                        "vision centerline path",
                        min_count=2,
                        validator=lambda m: validate_path(m, need_points=5),
                    ),
                    TopicSpec(pano_topic, Image, "pano image feed", validator=validate_image),
                    TopicSpec("/vslam/odom", Odometry, "ORB-SLAM odometry", validator=validate_odom),
                ]
            )

        if mode in ("pi_b", "full"):
            specs.extend(
                [
                    TopicSpec(scan_topic, LaserScan, "RPLIDAR scans from Pi B", validator=validate_scan),
                    TopicSpec(map_topic, OccupancyGrid, "slam_toolbox map", validator=validate_map),
                    TopicSpec("/slam_toolbox/pose", Odometry, "slam pose (via TF)", validator=validate_odom),
                ]
            )

        if mode in ("pi_c", "full"):
            specs.extend(
                [
                    TopicSpec(odom_topic, Odometry, "odometry for path follower", validator=validate_odom),
                    TopicSpec(
                        nav_steer_topic,
                        Float32,
                        "navigation steering",
                        validator=validate_steer,
                    ),
                    TopicSpec(
                        cmd_steer_topic,
                        Float32,
                        "final steering command",
                        validator=validate_steer,
                    ),
                    TopicSpec(cmd_tier_topic, UInt8, "final speed tier command", validator=validate_tier),
                    TopicSpec(
                        mission_path_topic,
                        Path,
                        "mission path for follower",
                        min_count=1,
                        validator=lambda m: validate_path(m, need_points=3),
                    ),
                ]
            )

        if mode == "custom":
            specs = [
                TopicSpec(odom_topic, Odometry, "custom odometry source", validator=validate_odom),
                TopicSpec(cmd_steer_topic, Float32, "final steering command", validator=validate_steer),
                TopicSpec(cmd_tier_topic, UInt8, "final speed tier command", validator=validate_tier),
            ]

        return specs

    def _on_msg(self, spec: TopicSpec, msg):
        now = time.time()
        self.received[spec.topic] = now
        self.counts[spec.topic] += 1
        if spec.validator:
            try:
                err = spec.validator(msg)
                if err:
                    self.issues[spec.topic].append(err)
            except Exception as exc:
                self.issues[spec.topic].append(f"validation exception: {exc}")

    def _tick(self):
        if self.stop_future.done():
            return
        now = time.time()
        all_seen = all(ts > 0.0 and self.counts[t] >= spec.min_count for t, spec in self._spec_map().items())
        expired = now >= self.deadline
        if all_seen or expired:
            self._report(done_early=all_seen)
            self.stop_future.set_result(True)

    def _spec_map(self) -> Dict[str, TopicSpec]:
        return {spec.topic: spec for spec in self.specs}

    def _report(self, done_early: bool):
        lines = []
        for spec in self.specs:
            seen = self.received.get(spec.topic, 0.0) > 0.0
            enough = self.counts.get(spec.topic, 0) >= spec.min_count
            status = "OK  " if (seen and enough and not self.issues[spec.topic]) else "MISS"
            issue_str = ""
            if not seen:
                issue_str = "no messages"
            elif not enough:
                issue_str = f"only {self.counts.get(spec.topic,0)} msg(s)"
            elif self.issues[spec.topic]:
                issue_str = "; ".join(self.issues[spec.topic][-3:])
            lines.append(f"[{status}] {spec.topic:28s} - {spec.detail} ({issue_str or 'pass'})")
        header = "Pipeline topics healthy" if done_early else "Pipeline check timed out"
        summary = "\n".join(lines)
        self.get_logger().info(f"{header}:\n{summary}")


def main(args=None):
    rclpy.init(args=args)
    node = PipelineSmokeTest()
    try:
        rclpy.spin_until_future_complete(node, node.stop_future)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
