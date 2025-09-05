import rclpy, os, math, json, time
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

R = 6378137.0


def geo_to_local(origin, lat, lon):
    lat0, lon0 = origin
    x = math.radians(lon - lon0) * math.cos(math.radians((lat + lat0) * 0.5)) * R
    y = math.radians(lat - lat0) * R
    return x, y


class GPSLogger(Node):
    def __init__(self):
        super().__init__("gps_logger")
        self.declare_parameters(
            "",
            [
                ("fix_topic", "/fix"),
                ("path_topic", "/gps_path"),
                ("export_dir", "/home/ubuntu/rts_logs"),
                ("decimate_m", 0.5),
            ],
        )
        self.pub = self.create_publisher(
            Path, self.get_parameter("path_topic").value, 10
        )
        self.create_subscription(
            NavSatFix, self.get_parameter("fix_topic").value, self.on_fix, 10
        )
        self.origin = None
        self.last_xy = None
        self.path = Path()
        self.path.header.frame_id = "map"
        self.points = []
        os.makedirs(self.get_parameter("export_dir").value, exist_ok=True)

    def on_fix(self, msg: NavSatFix):
        if msg.status.status < 0:
            return
        if self.origin is None:
            self.origin = (msg.latitude, msg.longitude)
        x, y = geo_to_local(self.origin, msg.latitude, msg.longitude)
        if self.last_xy is None or math.hypot(
            x - self.last_xy[0], y - self.last_xy[1]
        ) >= float(self.get_parameter("decimate_m").value):
            self.last_xy = (x, y)
            self.points.append([x, y])
            ps = PoseStamped()
            ps.header = msg.header
            ps.header.frame_id = "map"
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            self.path.header.stamp = msg.header.stamp
            self.path.poses.append(ps)
            self.pub.publish(self.path)

    def destroy_node(self):
        try:
            self._export()
        finally:
            super().destroy_node()

    def _export(self):
        if not self.points:
            return
        ts = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(self.get_parameter("export_dir").value, f"gps_{ts}")
        with open(base + ".csv", "w") as f:
            f.write("x_m,y_m\n")
            for x, y in self.points:
                f.write(f"{x:.3f},{y:.3f}\n")
        with open(base + ".geojson", "w") as f:
            json.dump(
                {
                    "type": "FeatureCollection",
                    "features": [
                        {
                            "type": "Feature",
                            "geometry": {
                                "type": "LineString",
                                "coordinates": [
                                    [float(x), float(y)] for x, y in self.points
                                ],
                            },
                            "properties": {"frame": "map"},
                        }
                    ],
                },
                f,
            )
        with open(base + "_origin.json", "w") as f:
            json.dump({"lat0": self.origin[0], "lon0": self.origin[1]}, f)


def main():
    rclpy.init()
    n = GPSLogger()
    try:
        rclpy.spin(n)
    finally:
        n.destroy_node()
        rclpy.shutdown()
