import threading
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        
        # Queue size 1 prevents buffer bloat and eliminates latency
        self.publisher_ = self.create_publisher(Image, 'camera/image_raw', 1)
        self.bridge = CvBridge()

        # Hardware-accelerated GStreamer Pipeline negotiated for 1080p60
        gst_pipeline = (
            "nvarguscamerasrc sensor-id=0 ! "
            "video/x-raw(memory:NVMM), width=1920, height=1080, format=NV12, framerate=60/1 ! "
            "nvvidconv ! "
            "video/x-raw, width = 640, height = 640, format=BGRx !  "
            "appsink drop=true max-buffers=1 sync=false"
        )
        
        self.get_logger().info("Initializing camera at 1920x1080 @ 60 FPS...")
        self.cap = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)
        
        if not self.cap.isOpened():
            self.get_logger().error("Failed to open camera via GStreamer!")
            return

        # Dedicated capture thread
        self.running = True
        self.thread = threading.Thread(target=self.camera_loop, daemon=True)
        self.thread.start()
        self.get_logger().info("Camera thread active. Streaming 640x640 @ 60 FPS.")

    def camera_loop(self):
        while rclpy.ok() and self.running:
            ret, frame = self.cap.read()
            if not ret or frame is None:
                continue

            # Convert BGRx (4-channel) to contiguous BGR (3-channel) via OpenCV C++
            bgr_frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)

            # Package and publish
            msg = self.bridge.cv2_to_imgmsg(bgr_frame, encoding="bgr8")
            self.publisher_.publish(msg)

    def destroy_node(self):
        self.running = False
        if hasattr(self, 'thread') and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        if hasattr(self, 'cap') and self.cap.isOpened():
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
        rclpy.shutdown()

if __name__ == '__main__':
    main()