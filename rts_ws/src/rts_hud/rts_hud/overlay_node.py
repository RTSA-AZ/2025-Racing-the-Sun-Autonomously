import rclpy, cv2, numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from nav_msgs.msg import Path


class Overlay(Node):
    def __init__(self):
        super().__init__("overlay_node")
        self.bridge = CvBridge()
        self.declare_parameters(
            "",
            [
                ("pano_topic", "/camera/pano"),
                ("centerline_topic", "/cv/centerline"),
                ("gps_topic", "/gps_path"),
                ("out_topic", "/hud/image"),
            ],
        )
        self.pub = self.create_publisher(
            Image, self.get_parameter("out_topic").value, 10
        )
        self.img = None
        self.c_line = []
        self.g_line = []

        self.create_subscription(
            Image, self.get_parameter("pano_topic").value, self.on_img, 10
        )
        self.create_subscription(
            Path, self.get_parameter("centerline_topic").value, self.on_center, 10
        )
        self.create_subscription(
            Path, self.get_parameter("gps_topic").value, self.on_gps, 10
        )

    def on_center(self, msg: Path):
        self.c_line = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_gps(self, msg: Path):
        self.g_line = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_img(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8").copy()

        def draw_polyline(pts, bgr, thickness):
            if len(pts) >= 2:
                arr = np.int32(pts)
                cv2.polylines(frame, [arr], False, bgr, thickness)

        draw_polyline(self.c_line, (0, 255, 0), 3)
        draw_polyline(self.g_line, (255, 0, 0), 2)
        out = self.bridge.cv2_to_imgmsg(frame, "bgr8")
        out.header = msg.header
        self.pub.publish(out)


def main():
    rclpy.init()
    n = Overlay()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()
