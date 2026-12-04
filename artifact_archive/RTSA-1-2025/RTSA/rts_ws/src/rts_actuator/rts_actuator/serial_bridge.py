#!/usr/bin/env python3
import rclpy, serial, time
from rclpy.node import Node
from std_msgs.msg import Float32, UInt8


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        self.declare_parameters('', [
            ('port', '/dev/ttyACM0'),
            ('baud', 115200),
            ('steer_topic', '/cv/steering_deg'),
            ('tier_topic', '/vehicle/speed_tier'),
            ('rate_hz', 20.0),
        ])
        port = self.get_parameter('port').value
        baud = int(self.get_parameter('baud').value)
        try:
            self.ser = serial.Serial(port, baudrate=baud, timeout=0.1)
            self.get_logger().info(f'Opened serial {port} @ {baud}')
        except Exception as e:
            self.get_logger().error(f'Failed to open serial {port}: {e}')
            self.ser = None

        self.steer_deg = 0.0
        self.tier = 0
        self.create_subscription(Float32, self.get_parameter('steer_topic').value, self.on_steer, 10)
        self.create_subscription(UInt8,   self.get_parameter('tier_topic').value, self.on_tier, 10)
        self.timer = self.create_timer(1.0/max(1e-3, float(self.get_parameter("rate_hz").value)), self.tick)

    def on_steer(self, msg: Float32):
        self.steer_deg = float(msg.data)

    def on_tier(self, msg: UInt8):
        self.tier = int(msg.data)

    def tick(self):
        if not self.ser:
            return
        # Map steering -45..45 -> 0..180 (uint8)
        sd = self.steer_deg
        if sd < -45.0: sd = -45.0
        if sd >  45.0: sd =  45.0
        steer_byte = int(round(sd + 90.0)) & 0xFF
        speed_byte = int(self.tier) & 0xFF  # 0=stop,1=low,2=mid,3=high
        chk = (speed_byte ^ steer_byte) & 0xFF
        try:
            self.ser.write(bytes([0xAA, speed_byte, steer_byte, chk]))
        except Exception as e:
            self.get_logger().warn(f'serial write failed: {e}')


def main():
    rclpy.init()
    n = SerialBridge()
    try:
        rclpy.spin(n)
    finally:
        if getattr(n, 'ser', None):
            try:
                n.ser.close()
            except Exception:
                pass
        n.destroy_node()
        rclpy.shutdown()

