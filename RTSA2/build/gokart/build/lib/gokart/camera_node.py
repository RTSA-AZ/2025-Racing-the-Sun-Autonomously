#!/usr/bin/env python3
"""
Camera node for the go-kart  (IMX477 CSI camera -> camera/image_raw)

The sensor runs in mode 1 (1920x1080, 60 fps). The Jetson's video hardware cuts the centre
1080x1080 square out of it and shrinks it to OUT_SIZE x OUT_SIZE, which is exactly the
picture size the segmentation engine wants, so nobody has to resize it again.

A background thread keeps reading the camera so the newest picture is always ready.
A timer publishes the newest picture PUBLISH_HZ times per second.
"""
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

OUT_SIZE = 640          # must match the engine input (640 for a 640x640 engine)
PUBLISH_HZ = 30.0
SENSOR_ID = 0
REOPEN_AFTER_SEC = 2.0  # no picture for this long -> open the camera again


def gst_pipeline():
    return (
        f"nvarguscamerasrc sensor-id={SENSOR_ID} sensor-mode=1 ! "
        "video/x-raw(memory:NVMM),width=1920,height=1080,framerate=60/1 ! "
        "nvvidconv top=0 bottom=1080 left=420 right=1500 ! "
        f"video/x-raw,width={OUT_SIZE},height={OUT_SIZE},format=BGRx ! "
        "videoconvert ! "
        "video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=1 sync=false"
    )


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.publisher_ = self.create_publisher(Image, 'camera/image_raw', 1)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.frame = None
        self.frame_id = 0
        self.sent_id = 0
        self.last_frame_time = time.time()
        self.running = True

        self.cap = None
        self.open_camera()
        if self.cap is None:
            raise RuntimeError("Camera failed to open. Run: sudo systemctl restart nvargus-daemon")

        self.thread = threading.Thread(target=self.reader, daemon=True)
        self.thread.start()
        self.timer = self.create_timer(1.0 / PUBLISH_HZ, self.timer_callback)
        self.get_logger().info(f'Camera open, publishing {OUT_SIZE}x{OUT_SIZE} at {PUBLISH_HZ:.0f} Hz')

    def open_camera(self):
        cap = cv2.VideoCapture(gst_pipeline(), cv2.CAP_GSTREAMER)
        self.cap = cap if cap.isOpened() else None
        return self.cap is not None

    def reader(self):
        """Runs in the background: always keep the newest picture."""
        while self.running:
            cap = self.cap
            ok, frame = cap.read() if cap is not None else (False, None)
            if ok and frame is not None:
                with self.lock:
                    self.frame = frame
                    self.frame_id += 1
                self.last_frame_time = time.time()
                continue
            time.sleep(0.05)
            if time.time() - self.last_frame_time > REOPEN_AFTER_SEC:
                self.get_logger().warn('No picture from the camera, opening it again...')
                if cap is not None:
                    cap.release()
                self.open_camera()
                self.last_frame_time = time.time()

    def timer_callback(self):
        with self.lock:
            if self.frame is None or self.frame_id == self.sent_id:
                return                      # nothing new since the last publish
            frame = self.frame
            self.sent_id = self.frame_id
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.publisher_.publish(msg)

    def destroy_node(self):
        self.running = False
        if hasattr(self, 'thread'):
            self.thread.join(timeout=1.0)
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
