import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class GPSPathSynthPub(Node):
    def __init__(self):
        super().__init__('gps_path_synth_pub')
        self.declare_parameters('', [
            ('path_topic', '/gps_path'),
            ('frame_id', 'map'),
            ('rate', 5.0),
            ('scale', 1.0),
        ])
        self.topic = self.get_parameter('path_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.scale = float(self.get_parameter('scale').value)
        rate = float(self.get_parameter('rate').value)

        self.pub = self.create_publisher(Path, self.topic, 10)
        self.path = Path()
        self.path.header.frame_id = self.frame_id
        self.t0 = time.time()
        self.timer = self.create_timer(max(0.01, 1.0 / rate), self._tick)

    def _tick(self):
        t = time.time() - self.t0
        # Create a slowly growing polyline in pixel coordinates roughly centered
        num = 80
        self.path.poses.clear()
        for i in range(num):
            s = (i + t * 5.0) * 0.02
            x = 640.0 + 150.0 * math.sin(0.4 * s)
            y = 360.0 + 250.0 * s  # grows downward
            ps = PoseStamped()
            ps.header.frame_id = self.frame_id
            ps.pose.position.x = float(x * self.scale)
            ps.pose.position.y = float(y * self.scale)
            ps.pose.orientation.w = 1.0
            self.path.poses.append(ps)
        self.path.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.path)


def main():
    rclpy.init()
    node = GPSPathSynthPub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

