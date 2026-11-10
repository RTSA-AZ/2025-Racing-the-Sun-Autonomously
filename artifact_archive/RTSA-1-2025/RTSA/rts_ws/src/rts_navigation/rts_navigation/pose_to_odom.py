#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class PoseToOdom(Node):
    """Converts PoseStamped (e.g., /slam_toolbox/pose) into nav_msgs/Odometry."""

    def __init__(self):
        super().__init__("pose_to_odom")
        self.declare_parameters(
            "",
            [
                ("pose_topic", "/slam_toolbox/pose"),
                ("odom_topic", "/localization/odometry"),
                ("frame_id", "odom"),
                ("child_frame_id", "base_link"),
            ],
        )

        self.pub = self.create_publisher(Odometry, self.get_parameter("odom_topic").value, 10)
        self.create_subscription(
            PoseStamped,
            self.get_parameter("pose_topic").value,
            self._on_pose,
            10,
        )

    def _on_pose(self, msg: PoseStamped):
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = str(self.get_parameter("frame_id").value)
        odom.child_frame_id = str(self.get_parameter("child_frame_id").value)
        odom.pose.pose = msg.pose
        # Velocity is unknown; leave twist at zeros.
        self.pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = PoseToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
