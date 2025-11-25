#!/usr/bin/env python3
import os
import types
import sys
import time
import datetime
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

# --------------------------------------------------------------------
# FORCE HEADLESS MODE FOR Pi5 (No DRM/pykms)
# --------------------------------------------------------------------
os.environ["PICAMERA2_PREVIEW"] = "null"
os.environ["LIBCAMERA_LOG_LEVELS"] = "*:ERROR"

# --------------------------------------------------------------------
# Provide fake kms/pykms (systemd-safe import for Picamera2)
# --------------------------------------------------------------------
class _FakePixelFormat:
    RGB888 = 0x1
    BGR888 = 0x2
    XRGB8888 = 0x3
    XBGR8888 = 0x4
    ARGB8888 = 0x5
    ABGR8888 = 0x6
    YUV420 = 0x7
    YVU420 = 0x8

class _FakeKmsModule(types.SimpleNamespace):
    PixelFormat = _FakePixelFormat
    def __init__(self):
        super().__init__()
        self.Connector = object
        self.Plane = object
        self.Crtc = object

sys.modules.setdefault("kms", _FakeKmsModule())
sys.modules.setdefault("pykms", _FakeKmsModule())

# --------------------------------------------------------------------
# IMPORT PICAMERA2
# --------------------------------------------------------------------
try:
    from picamera2 import Picamera2
except Exception as e:
    raise RuntimeError(f"Failed to import Picamera2: {e}")


# ====================================================================
# CAMERA NODE
# ====================================================================
class RecordAndPublishNode(Node):

    def __init__(self):
        super().__init__("rtsa_camera_publisher")
        # NOTE: launch script overrides final node name using:
        #   --ros-args -r __node:=rtsa_camera_publisher_left

        # ------------------------------------------------------------
        # Declare parameters
        # ------------------------------------------------------------
        self.declare_parameter('camera_name', 'camera_1')
        self.declare_parameter('camera_id', 0)
        self.declare_parameter('fps', 30)
        self.declare_parameter('width', 1920)
        self.declare_parameter('height', 1080)
        self.declare_parameter('record', True)

        # ------------------------------------------------------------
        # Load parameters
        # ------------------------------------------------------------
        self.camera_name = self.get_parameter('camera_name').value
        self.camera_id = self.get_parameter('camera_id').value
        self.fps = self.get_parameter('fps').value
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.should_record = self.get_parameter('record').value

        # ------------------------------------------------------------
        # Publishers
        # ------------------------------------------------------------
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, f'/rtsa/{self.camera_name}/image_raw', 10)
        self.status_pub = self.create_publisher(String, f'/rtsa/{self.camera_name}/status', 10)

        # ------------------------------------------------------------
        # NEW: Latched QoS for /record_start
        # ------------------------------------------------------------
        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL  # <-- LATCHED
        )
        self.record_start_pub = self.create_publisher(Bool, '/record_start', qos_latched)
        self.record_start_pub.publish(Bool(data=False))
        # ------------------------------------------------------------

        # ------------------------------------------------------------
        # Camera bringup
        # ------------------------------------------------------------
        try:
            cam_list = Picamera2.global_camera_info()
            if not cam_list:
                raise RuntimeError("No cameras detected at all.")

            if self.camera_id >= len(cam_list):
                raise RuntimeError(f"Requested camera_id={self.camera_id}, "
                                   f"but only {len(cam_list)} camera(s) present.")

            self.picam = Picamera2(camera_num=self.camera_id)

        except Exception as cam_err:
            raise RuntimeError(
                f"Picamera2 init failed.\n"
                f"Camera list: {cam_list}\n"
                f"Tried index: {self.camera_id}\n"
                f"Error: {cam_err}"
            )

        self.get_logger().info(
            f"[{self.camera_name}] Initializing camera ({self.width}x{self.height})..."
        )

        self.picam.configure(
            self.picam.create_preview_configuration(
                main={'format': 'RGB888', 'size': (self.width, self.height)}
            )
        )

        # small synchronization barrier
        now = time.time()
        next_boundary = now - (now % 0.1) + 0.1
        while time.time() < next_boundary:
            pass

        self.picam.start()
        time.sleep(0.5)
        self.get_logger().info(f"[{self.camera_name}] Camera started")

        # ------------------------------------------------------------
        # Recording state
        # ------------------------------------------------------------
        self.out = None
        self.recording = False
        if self.should_record:
            self.start_recording()

        # ------------------------------------------------------------
        # Timers & Services
        # ------------------------------------------------------------
        self.timer = self.create_timer(1.0 / float(self.fps), self.capture_and_publish)

        self.srv_start = self.create_service(
            Trigger,
            '/camera/start_recording',
            self.handle_start_recording
        )

        self.srv_stop = self.create_service(
            Trigger,
            '/camera/stop_recording',
            self.handle_stop_recording
        )

        self.srv_capture = self.create_service(
            Trigger,
            f'/camera_{self.camera_name}/capture_frame',
            self.handle_capture_frame
        )

        self.get_logger().info(f"[{self.camera_name}] Ready. Recording={self.recording}")


    # ====================================================================
    # RECORDING MANAGEMENT
    # ====================================================================
    def start_recording(self):
        today = datetime.datetime.now().strftime("%Y-%m-%d")
        timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

        folder = f"/home/rtsa/OutVideos/{today}/{self.camera_name}/"
        os.makedirs(folder, exist_ok=True)

        outfile = os.path.join(folder, f"{timestamp}.mp4")
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')

        self.out = cv2.VideoWriter(outfile, fourcc, float(self.fps),
                                   (self.width, self.height))

        self.recording = True
        self.get_logger().info(f"[{self.camera_name}] Recording → {outfile}")

        # Notify Pi C rosbagger
        self.record_start_pub.publish(Bool(data=True))
        self.get_logger().info(f"[{self.camera_name}] /record_start=True")


    def stop_recording(self):
        if self.recording:
            self.recording = False
            time.sleep(0.2)

            if self.out:
                self.out.release()
                self.out = None

            self.get_logger().info(f"[{self.camera_name}] Recording stopped")


    # ====================================================================
    # SINGLE FRAME CAPTURE
    # ====================================================================
    def handle_capture_frame(self, request, response):
        try:
            frame = self.picam.capture_array()
            if frame is None:
                response.success = False
                response.message = "EMPTY"
                return response

            today = datetime.datetime.now().strftime("%Y-%m-%d")
            timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f")

            folder = f"/home/rtsa/OutVideos/{today}/{self.camera_name}/single_frames/"
            os.makedirs(folder, exist_ok=True)

            out_path = os.path.join(folder, f"{timestamp}.jpg")
            cv2.imwrite(out_path, frame)

            response.success = True
            response.message = out_path
            self.get_logger().info(f"[{self.camera_name}] Saved frame → {out_path}")

        except Exception as e:
            response.success = False
            response.message = f"ERROR: {e}"

        return response


    # ====================================================================
    # MAIN CAPTURE LOOP
    # ====================================================================
    def capture_and_publish(self):
        if not rclpy.ok():
            return

        try:
            frame = self.picam.capture_array()
            if frame is None:
                return

            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.camera_name

            self.publisher.publish(msg)

            if self.recording and self.out:
                self.out.write(frame)

            if int(time.time()) % 5 == 0:
                self.status_pub.publish(String(data=f"{self.camera_name} active"))

        except Exception as e:
            self.get_logger().error(f"[{self.camera_name}] Capture error: {e}")


    # ====================================================================
    # SERVICE HANDLERS
    # ====================================================================
    def handle_start_recording(self, request, response):
        try:
            self.start_recording()
            response.success = True
            response.message = "Started recording"
        except Exception as e:
            response.success = False
            response.message = f"ERROR: {e}"
        return response

    def handle_stop_recording(self, request, response):
        try:
            self.stop_recording()
            response.success = True
            response.message = "Stopped recording"
        except Exception as e:
            response.success = False
            response.message = f"ERROR: {e}"
        return response


# ====================================================================
# MAIN
# ====================================================================
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RecordAndPublishNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Unhandled exception: {e}")
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
