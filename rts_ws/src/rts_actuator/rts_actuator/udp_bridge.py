#!/usr/bin/env python3
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, UInt8


class UdpBridge(Node):
    """
    Sends steering/speed commands over UDP using the controller's packet format.

    Packet layout (little endian):
        uint32 magic   -> ASCII 'AUTO'
        uint32 epoch   -> unix time (seconds)
        uint8  target_speed (0..3)
        int8   target_heading (-30 .. 30 degrees)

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
                ("rate_hz", 20.0),
            ],
        )
        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = (self.host, self.port)
        self.magic = int.from_bytes(b"AUTO", byteorder="little")
        self.get_logger().info(f"UDP bridge sending to {self.host}:{self.port}")

        self.steer_deg = 0.0
        self.tier = 0

        self.create_subscription(Float32, self.get_parameter("steer_topic").value, self.on_steer, 10)
        self.create_subscription(UInt8, self.get_parameter("tier_topic").value, self.on_tier, 10)

        rate_hz = max(1.0, float(self.get_parameter("rate_hz").value))
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)

    def on_steer(self, msg: Float32):
        self.steer_deg = float(msg.data)

    def on_tier(self, msg: UInt8):
        self.tier = int(msg.data) & 0xFF

    def tick(self):
        epoch = int(time.time()) & 0xFFFFFFFF
        target_speed = int(self.tier) & 0xFF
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
