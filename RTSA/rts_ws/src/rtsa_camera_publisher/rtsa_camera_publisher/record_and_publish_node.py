#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from picamera2 import Picamera2
import cv2
import numpy as np
import datetime
import os
import time

class RecordAndPublishNode(Node):
    def __init__(self):
        super().__init__('rtsa_camera_publisher')

        # Parameters
        self.declare_parameter('camera_name', 'camera_1')
        self.declare_parameter('fps', 30)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('record', True)

        self.camera_name = self.get_parameter('camera_name').value
        self.fps = self.get_parameter('fps').value
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.should_record = self.get_parameter('record').value

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, f'/rtsa/{self.camera_name}/image_raw', 10)
        self.status_pub = self.create_publisher(String, f'/rtsa/{self.camera_name}/status', 10)

        # Initialize camera
        self.picam = Picamera2()
        self.picam.configure(self.picam.create_preview_configuration(main={'format': 'RGB888', 'size': (self.width, self.height)}))
        self.picam.start()
        time.sleep(2)
        self.get_logger().info(f"[{self.camera_name}] Camera started ({self.width}x{self.height})")

        # Initialize video writer
        self.out = None
        if self.should_record:
            self.init_recorder()

        # Timer for publishing frames
        self.timer = self.create_timer(1.0 / self.fps, self.capture_and_publish)

    def init_recorder(self):
        today = datetime.datetime.now().strftime("%Y-%m-%d")
        timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        folder = f"/home/rtsa/OutVideos/{today}/{self.camera_name}/"
        os.makedirs(folder, exist_ok=True)
        outfile = os.path.join(folder, f"{timestamp}.mp4")

        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        self.out = cv2.VideoWriter(outfile, fourcc, self.fps, (self.width, self.height))
        self.get_logger().info(f"[{self.camera_name}] Recording to {outfile}")

    def capture_and_publish(self):
        frame = self.picam.capture_array()
        if frame is None or not frame.any():
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.camera_name
        self.publisher.publish(msg)

        if self.out is not None:
            self.out.write(frame)

        if int(time.time()) % 5 == 0:
            self.status_pub.publish(String(data=f"{self.camera_name} active"))

    def destroy_node(self):
        self.get_logger().info(f"[{self.camera_name}] Shutting down...")
        if self.out:
            self.out.release()
        self.picam.stop()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RecordAndPublishNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt, shutting down node.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
