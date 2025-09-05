import rclpy, cv2, numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class PanoNode(Node):
    def __init__(self):
        super().__init__("pano_node")
        self.bridge = CvBridge()
        self.declare_parameters(
            "",
            [
                ("use_v4l2", False),
                ("devices", ["/dev/video0", "/dev/video1", "/dev/video2"]),
                ("frame_width", 1280),
                ("frame_height", 720),
                ("fps", 30),
                (
                    "cam_topics",
                    ["/cam0/image_raw", "/cam1/image_raw", "/cam2/image_raw"],
                ),
                ("seam_finder", "dp_color"),
                ("pano_topic", "/camera/pano"),
                ("pano_frame", "map"),
            ],
        )
        self.pub = self.create_publisher(
            Image, self.get_parameter("pano_topic").value, 10
        )

        # OpenCV stitcher
        self.stitcher = cv2.Stitcher_create(cv2.Stitcher_PANORAMA)
        seam = self.get_parameter("seam_finder").value
        if hasattr(cv2, "detail"):
            if seam == "dp_color":
                self.stitcher.setSeamEstimator(cv2.detail.DpSeamFinder("COLOR"))
            elif seam == "dp":
                self.stitcher.setSeamEstimator(cv2.detail.DpSeamFinder("NO"))
            elif seam == "voronoi":
                self.stitcher.setSeamEstimator(cv2.detail.VoronoiSeamFinder())
        self.stitcher.setWaveCorrection(True)

        self.use_v4l2 = self.get_parameter("use_v4l2").value
        self.frames = [None, None, None]

        if self.use_v4l2:
            devs = list(self.get_parameter("devices").value)
            w = int(self.get_parameter("frame_width").value)
            h = int(self.get_parameter("frame_height").value)
            fps = int(self.get_parameter("fps").value)
            self.caps = []
            for d in devs:
                cap = cv2.VideoCapture(d, cv2.CAP_V4L2)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                cap.set(cv2.CAP_PROP_FPS, fps)
                self.caps.append(cap)
            self.timer = self.create_timer(1.0 / max(fps, 1), self._grab_and_publish)
        else:
            topics = list(self.get_parameter("cam_topics").value)
            self.create_subscription(Image, topics[0], lambda m: self._on_img(0, m), 10)
            self.create_subscription(Image, topics[1], lambda m: self._on_img(1, m), 10)
            self.create_subscription(Image, topics[2], lambda m: self._on_img(2, m), 10)
            self.timer = self.create_timer(0.033, self._try_stitch)

    def _on_img(self, idx, msg):
        self.frames[idx] = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def _grab_and_publish(self):
        imgs = []
        for cap in self.caps:
            ok, frame = cap.read()
            if not ok:
                return
            imgs.append(frame)
        self._stitch_and_publish(imgs)

    def _try_stitch(self):
        if any(f is None for f in self.frames):
            return
        self._stitch_and_publish(self.frames)

    def _stitch_and_publish(self, imgs):
        status, pano = self.stitcher.stitch(imgs)
        if status != cv2.Stitcher_OK:
            self.get_logger().throttle_info(2000, f"Stitch fail code {status}")
            return
        msg = self.bridge.cv2_to_imgmsg(pano, "bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter("pano_frame").value
        self.pub.publish(msg)


def main():
    rclpy.init()
    n = PanoNode()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()
