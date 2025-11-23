import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, UInt8


class CommandMux(Node):
    def __init__(self):
        super().__init__("command_mux")
        self.declare_parameters(
            "",
            [
                ("mode", "blend"),  # nav | vision | blend
                ("nav_timeout_sec", 0.5),
                ("vision_timeout_sec", 0.5),
                ("blend.nav_weight", 0.7),
                ("command_rate_hz", 20.0),
                ("output_steer_topic", "/cmd/steering_deg"),
                ("output_tier_topic", "/cmd/speed_tier"),
                ("output_brake_topic", "/cmd/brake"),
                ("nav_steer_topic", "/nav/steering_deg"),
                ("nav_tier_topic", "/nav/speed_tier"),
                ("nav_brake_topic", "/nav/brake"),
                ("vision_steer_topic", "/cv/steering_deg"),
                ("vision_tier_topic", "/vehicle/speed_tier"),
                ("vision_brake_topic", "/cv/brake"),
            ],
        )

        self.nav_cmd = {"steer": 0.0, "tier": 0, "brake": 0.0, "stamp": None}
        self.vision_cmd = {"steer": 0.0, "tier": 0, "brake": 0.0, "stamp": None}

        self.pub_steer = self.create_publisher(Float32, self.get_parameter("output_steer_topic").value, 10)
        self.pub_tier = self.create_publisher(UInt8, self.get_parameter("output_tier_topic").value, 10)
        self.pub_brake = self.create_publisher(Float32, self.get_parameter("output_brake_topic").value, 10)

        self.create_subscription(
            Float32, self.get_parameter("nav_steer_topic").value, self._on_nav_steer, 10
        )
        self.create_subscription(
            UInt8, self.get_parameter("nav_tier_topic").value, self._on_nav_tier, 10
        )
        self.create_subscription(
            Float32, self.get_parameter("nav_brake_topic").value, self._on_nav_brake, 10
        )
        self.create_subscription(
            Float32, self.get_parameter("vision_steer_topic").value, self._on_vis_steer, 10
        )
        self.create_subscription(
            UInt8, self.get_parameter("vision_tier_topic").value, self._on_vis_tier, 10
        )
        self.create_subscription(
            Float32, self.get_parameter("vision_brake_topic").value, self._on_vis_brake, 10
        )

        rate_hz = max(1.0, float(self.get_parameter("command_rate_hz").value))
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)

    def _on_nav_steer(self, msg: Float32):
        self.nav_cmd["steer"] = float(msg.data)
        self.nav_cmd["stamp"] = self.get_clock().now()

    def _on_nav_tier(self, msg: UInt8):
        self.nav_cmd["tier"] = int(msg.data)
        self.nav_cmd["stamp"] = self.get_clock().now()

    def _on_nav_brake(self, msg: Float32):
        self.nav_cmd["brake"] = float(msg.data)
        self.nav_cmd["stamp"] = self.get_clock().now()

    def _on_vis_steer(self, msg: Float32):
        self.vision_cmd["steer"] = float(msg.data)
        self.vision_cmd["stamp"] = self.get_clock().now()

    def _on_vis_tier(self, msg: UInt8):
        self.vision_cmd["tier"] = int(msg.data)
        self.vision_cmd["stamp"] = self.get_clock().now()

    def _on_vis_brake(self, msg: Float32):
        self.vision_cmd["brake"] = float(msg.data)
        self.vision_cmd["stamp"] = self.get_clock().now()

    def _fresh(self, stamp, timeout):
        if stamp is None:
            return False
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        return age <= timeout

    def tick(self):
        mode = str(self.get_parameter("mode").value).lower()
        nav_recent = self._fresh(self.nav_cmd["stamp"], float(self.get_parameter("nav_timeout_sec").value))
        vis_recent = self._fresh(
            self.vision_cmd["stamp"], float(self.get_parameter("vision_timeout_sec").value)
        )

        steer = 0.0
        tier = 0
        brake = 0.0
        if mode == "nav":
            if nav_recent:
                steer = self.nav_cmd["steer"]
                tier = self.nav_cmd["tier"]
                brake = self.nav_cmd["brake"]
        elif mode == "vision":
            if vis_recent:
                steer = self.vision_cmd["steer"]
                tier = self.vision_cmd["tier"]
                brake = self.vision_cmd["brake"]
        else:  # blend
            if nav_recent and vis_recent:
                w = float(self.get_parameter("blend.nav_weight").value)
                if w < 0.0:
                    w = 0.0
                if w > 1.0:
                    w = 1.0
                steer = w * self.nav_cmd["steer"] + (1.0 - w) * self.vision_cmd["steer"]
                tier = min(int(self.nav_cmd["tier"]), int(self.vision_cmd["tier"]))
                brake = w * self.nav_cmd["brake"] + (1.0 - w) * self.vision_cmd["brake"]
            elif nav_recent:
                steer = self.nav_cmd["steer"]
                tier = self.nav_cmd["tier"]
                brake = self.nav_cmd["brake"]
            elif vis_recent:
                steer = self.vision_cmd["steer"]
                tier = self.vision_cmd["tier"]
                brake = self.vision_cmd["brake"]

        self.pub_steer.publish(Float32(data=float(steer)))
        self.pub_tier.publish(UInt8(data=int(tier)))
        self.pub_brake.publish(Float32(data=float(brake)))


def main():
    rclpy.init()
    n = CommandMux()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()
