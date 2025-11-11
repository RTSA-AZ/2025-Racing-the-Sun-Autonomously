import os
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class VideoFilePub(Node):
    def __init__(self):
        super().__init__('video_file_pub')
        self.bridge = CvBridge()
        self.declare_parameters('', [
            ('path', ''),
            ('loop', True),
            ('topic', '/cam_center/image_raw'),
            ('fps', 30),
            ('resize_width', 0),   # 0 disables resize
            ('resize_height', 0),
        ])
        self.path = self.get_parameter('path').value
        self.loop = bool(self.get_parameter('loop').value)
        self.topic = self.get_parameter('topic').value
        self.fps = max(1, int(self.get_parameter('fps').value))
        self.resize_w = int(self.get_parameter('resize_width').value)
        self.resize_h = int(self.get_parameter('resize_height').value)

        if not self.path:
            self.get_logger().fatal('Parameter "path" is required')
            raise SystemExit(1)

        self.pub = self.create_publisher(Image, self.topic, 10)
        if not os.path.exists(self.path):
            self.get_logger().fatal(f'Video file not found: {self.path}')
            raise SystemExit(1)

        # Try default backend, then FFMPEG as a fallback
        self.cap = cv2.VideoCapture(self.path)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = cv2.VideoCapture(self.path, cv2.CAP_FFMPEG)
        if not self.cap.isOpened():
            self.get_logger().fatal(
                'Failed to open video with available backends. '
                'Install GStreamer/FFmpeg plugins or convert the file.'
            )
            raise SystemExit(1)

        self.timer = self.create_timer(1.0 / self.fps, self._tick)

    def _tick(self):
        ok, frame = self.cap.read()
        if not ok:
            if self.loop:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, frame = self.cap.read()
                if not ok:
                    return
            else:
                self.get_logger().info('End of video reached')
                rclpy.shutdown()
                return
        if self.resize_w > 0 and self.resize_h > 0:
            frame = cv2.resize(frame, (self.resize_w, self.resize_h))
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = VideoFilePub()
    if rclpy.ok():
        rclpy.spin(node)
    if hasattr(node, 'cap'):
        node.cap.release()
    node.destroy_node()
    rclpy.shutdown()
