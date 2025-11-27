import math
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class PanoSynthPub(Node):
    def __init__(self):
        super().__init__('pano_synth_pub')
        self.bridge = CvBridge()
        self.declare_parameters('', [
            ('pano_topic', '/camera/pano'),
            ('width', 1280),
            ('height', 720),
            ('fps', 15),
            ('animate', True),
        ])
        self.topic = self.get_parameter('pano_topic').value
        self.w = int(self.get_parameter('width').value)
        self.h = int(self.get_parameter('height').value)
        self.fps = max(1, int(self.get_parameter('fps').value))
        self.animate = bool(self.get_parameter('animate').value)

        self.pub = self.create_publisher(Image, self.topic, 10)
        self.t0 = time.time()
        self.timer = self.create_timer(1.0 / self.fps, self._tick)

    def _tick(self):
        t = time.time() - self.t0
        img = self._draw_frame(t if self.animate else 0.0)
        msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        self.pub.publish(msg)

    def _draw_frame(self, t: float) -> np.ndarray:
        h, w = self.h, self.w
        frame = np.full((h, w, 3), (30, 30, 30), dtype=np.uint8)  # dark background

        # Draw sky/ground gradient for visual richness (BGR)
        for y in range(h):
            alpha = y / max(h - 1, 1)
            # top bluish, bottom darker
            color = (int(40 + 20 * (1 - alpha)), int(40 + 20 * (1 - alpha)), int(60 + 60 * (1 - alpha)))
            frame[y, :] = np.minimum(frame[y, :] + np.array(color, dtype=np.uint8), 255)

        # Road polygon (trapezoid) covering the ROI: top_y ~0.50, bot_y ~0.98
        top_y = int(0.50 * h)
        bot_y = int(0.98 * h)
        # Lateral sway over time to exercise the pipeline
        offset = int(0.05 * w * math.sin(0.5 * t))
        top_half = int(0.60 * w)
        bot_full = int(0.95 * w)
        poly = np.array([
            [int(0.5 * w - bot_full / 2) + offset, bot_y],
            [int(0.5 * w + bot_full / 2) + offset, bot_y],
            [int(0.5 * w + top_half / 2) + offset, top_y],
            [int(0.5 * w - top_half / 2) + offset, top_y],
        ], dtype=np.int32)
        cv2.fillConvexPoly(frame, poly, (50, 50, 50))  # road dark gray

        # Lane borders (bright yellow, high S and V)
        npts = 60
        ys = np.linspace(top_y, bot_y, npts).astype(np.int32)
        # Curvature factor
        curve = 0.15 * math.sin(0.3 * t)
        left_top_x = int(0.5 * w - top_half / 2) + offset
        left_bot_x = int(0.5 * w - bot_full / 2) + offset
        right_top_x = int(0.5 * w + top_half / 2) + offset
        right_bot_x = int(0.5 * w + bot_full / 2) + offset

        left_xs = np.linspace(left_top_x, left_bot_x, npts) - curve * (ys - top_y)
        right_xs = np.linspace(right_top_x, right_bot_x, npts) - curve * (ys - top_y)
        left_pts = np.stack([left_xs.astype(np.int32), ys], axis=1)
        right_pts = np.stack([right_xs.astype(np.int32), ys], axis=1)

        # Draw lane borders
        yellow = (0, 255, 255)
        cv2.polylines(frame, [left_pts], False, yellow, 6, lineType=cv2.LINE_AA)
        cv2.polylines(frame, [right_pts], False, yellow, 6, lineType=cv2.LINE_AA)

        # Add dashed center guideline to help visually
        center_xs = ((left_xs + right_xs) / 2).astype(np.int32)
        center_pts = np.stack([center_xs, ys], axis=1)
        for i in range(0, len(center_pts) - 4, 8):
            cv2.line(frame, tuple(center_pts[i]), tuple(center_pts[i + 4]), (200, 200, 200), 2, lineType=cv2.LINE_AA)

        return frame


def main():
    rclpy.init()
    node = PanoSynthPub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

