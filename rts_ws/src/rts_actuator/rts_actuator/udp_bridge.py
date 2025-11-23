#!/usr/bin/env python3
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, UInt8


class UdpBridge(Node):
    """
    Sends steering/speed/brake commands over UDP using the controller's packet format.

    Packet layout (little endian):
        uint32 magic   -> ASCII 'AUTO'
        uint32 epoch   -> unix time (seconds)
        uint8  target_speed (0..3)
        int8   target_heading (-30 .. 30 degrees)

    Braking is handled by forcing target_speed = 0 whenever /cmd/brake > brake_threshold.
    """

    def __init__(self):
        super().__init__("udp_bridge")
        self.declare_parameters(
            "",
            [
                ("host", "192.168.137.10"),
                ("port", 5008),
                ("steer_topic", "/cmd/steering_deg"),
                ("tier_topic", "/cmd/speed_tier"),
                ("brake_topic", "/cmd/brake"),
                ("rate_hz", 20.0),
                ("brake_threshold", 0.05),
            ],
        )
        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = (self.host, self.port)
        self.magic = int.from_bytes(b"AUTO", byteorder="little")
        self.brake_threshold = float(self.get_parameter("brake_threshold").value)
        self.get_logger().info(
            f"UDP bridge sending to {self.host}:{self.port} (threshold={self.brake_threshold})"
        )

        self.steer_deg = 0.0
        self.brake = 0.0
        self.tier = 0

        self.create_subscription(Float32, self.get_parameter("steer_topic").value, self.on_steer, 10)
        self.create_subscription(UInt8, self.get_parameter("tier_topic").value, self.on_tier, 10)
        self.create_subscription(Float32, self.get_parameter("brake_topic").value, self.on_brake, 10)

        rate_hz = max(1.0, float(self.get_parameter("rate_hz").value))
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)

    def on_steer(self, msg: Float32):
        self.steer_deg = float(msg.data)

    def on_tier(self, msg: UInt8):
        self.tier = int(msg.data) & 0xFF

    def on_brake(self, msg: Float32):
        # clamp brake to 0..1
        v = float(msg.data)
        if v < 0.0:
            v = 0.0
        if v > 1.0:
            v = 1.0
        self.brake = v

    def tick(self):
        epoch = int(time.time()) & 0xFFFFFFFF
        target_speed = int(self.tier) & 0xFF
        if self.brake >= self.brake_threshold:
            target_speed = 0
        heading = int(round(self.steer_deg))
        if heading > 30:
            heading = 30
        if heading < -30:
            heading = -30
        try:
            payload = struct.pack("<IIBb", self.magic, epoch, target_speed, heading)
        except struct.error as exc:
            self.get_logger().warn(f"Failed to pack UDP payload: {exc}")
            return
        try:
            self.sock.sendto(payload, self.addr)
        except Exception as e:
            self.get_logger().warn(f"UDP send failed: {e}")


def main():
    rclpy.init()
    n = UdpBridge()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()
