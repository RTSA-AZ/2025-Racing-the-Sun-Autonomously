from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    actuator_share = get_package_share_directory("rts_actuator")
    loc_cfg = os.path.join(bringup_share, "params", "localization.yaml")

    return LaunchDescription(
        [
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[loc_cfg],
                remappings=[
                    ("/odometry/filtered", "/localization/odometry"),
                ],
            ),
            Node(
                package="rts_navigation",
                executable="command_mux",
                name="command_mux",
                parameters=[
                    {
                        "mode": "vision",
                        "blend.nav_weight": 0.7,
                        "output_steer_topic": "/cmd/steering_deg",
                        "output_tier_topic": "/cmd/speed_tier",
                        "output_brake_topic": "/cmd/brake",
                        "vision_steer_topic": "/cv/steering_deg",
                        "vision_tier_topic": "/vehicle/speed_tier",
                        "vision_brake_topic": "/cv/brake",
                    }
                ],
            ),
            Node(
                package="rts_actuator",
                executable="udp_bridge",
                name="udp_bridge",
                parameters=[
                    os.path.join(actuator_share, "params", "actuator.yaml"),
                    {
                        "host": "192.168.137.10",
                        "port": 5008,
                        "steer_topic": "/cmd/steering_deg",
                        "tier_topic": "/cmd/speed_tier",
                        "brake_topic": "/cmd/brake",
                        "brake_threshold": 0.05,
                    },
                ],
            ),
        ]
    )

