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
                # Projection of GPS path to image
                ("projection.mode", "pixel"),  # 'pixel' | 'affine' | 'homography'
                ("projection.affine_scale", [1.0, 1.0]),
                ("projection.affine_offset", [0.0, 0.0]),
                ("projection.affine_flip_y", False),
                ("projection.homography", [1.0, 0.0, 0.0,
                                             0.0, 1.0, 0.0,
                                             0.0, 0.0, 1.0]),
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
        # Store raw GPS path (assumed in meters in 'map' unless projection.mode == 'pixel')
        self.g_line = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]

    def on_img(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8").copy()

        def draw_polyline(pts, bgr, thickness):
            if len(pts) >= 2:
                arr = np.int32(pts)
                cv2.polylines(frame, [arr], False, bgr, thickness)

        draw_polyline(self.c_line, (0, 255, 0), 3)

        # Project GPS path according to configured projection
        mode = self.get_parameter("projection.mode").value
        if mode == "pixel":
            gps_pts = self.g_line
        elif mode == "affine":
            sx, sy = self.get_parameter("projection.affine_scale").value
            ox, oy = self.get_parameter("projection.affine_offset").value
            flip_y = bool(self.get_parameter("projection.affine_flip_y").value)
            gps_pts = []
            for x, y in self.g_line:
                u = sx * x + ox
                v = (-sy if flip_y else sy) * y + oy
                gps_pts.append((u, v))
        elif mode == "homography":
            H_vals = list(self.get_parameter("projection.homography").value)
            if len(H_vals) != 9:
                H = np.eye(3)
            else:
                H = np.array(H_vals, dtype=np.float64).reshape(3, 3)
            gps_pts = []
            for x, y in self.g_line:
                vec = np.array([x, y, 1.0], dtype=np.float64)
                uvw = H @ vec
                w = uvw[2] if uvw[2] != 0.0 else 1e-6
                u = uvw[0] / w
                v = uvw[1] / w
                gps_pts.append((u, v))
        else:
            gps_pts = self.g_line

        draw_polyline(gps_pts, (255, 0, 0), 2)
        out = self.bridge.cv2_to_imgmsg(frame, "bgr8")
        out.header = msg.header
        self.pub.publish(out)


def main():
    rclpy.init()
    n = Overlay()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()
