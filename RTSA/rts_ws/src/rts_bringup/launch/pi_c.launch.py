from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    actuator_share = get_package_share_directory("rts_actuator")

    return LaunchDescription(
        [

            # ---------------------------------------------------------
            # LIDAR-ONLY NAVIGATION: PATH FOLLOWER
            # ---------------------------------------------------------
            Node(
                package="rts_navigation",
                executable="path_follower",
                name="path_follower",
                parameters=[
                    {
                        "scan_topic": "/scan",
                        "map_frame": "map",
                        "odom_frame": "odom",
                        "base_frame": "base_link",

                        # Outputs TO command_mux:
                        "output_steer_topic": "/nav/steering_deg",
                        "output_tier_topic": "/nav/speed_tier",
                    }
                ],
                output="screen",
            ),

            # ---------------------------------------------------------
            # COMMAND MUX – USE NAV OUTPUTS
            # ---------------------------------------------------------
            Node(
                package="rts_navigation",
                executable="command_mux",
                name="command_mux",
                parameters=[
                    {
                        "mode": "nav",                    # <-- CHANGED FROM 'vision'
                        "blend.nav_weight": 1.0,          # 100% fully LiDAR navigation
                        "output_steer_topic": "/cmd/steering_deg",
                        "output_tier_topic": "/cmd/speed_tier",

                        # NAV INPUTS:
                        "nav_steer_topic": "/nav/steering_deg",
                        "nav_tier_topic": "/nav/speed_tier",
                    }
                ],
                output="screen",
            ),

            # ---------------------------------------------------------
            # UDP BRIDGE – SEND FINAL COMMANDS TO ARDUINO
            # ---------------------------------------------------------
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
                    },
                ],
                output="screen",
            ),
        ]
    )
