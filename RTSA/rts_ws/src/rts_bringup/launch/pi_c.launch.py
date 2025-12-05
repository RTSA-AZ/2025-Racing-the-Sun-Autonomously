from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    actuator_share = get_package_share_directory("rts_actuator")

    return LaunchDescription(
        [

            # ---------------------------------------------------------
            # STATIC MISSION PATH PUBLISHER  (Option C: SLAM-only path following)
            # ---------------------------------------------------------
            Node(
                package="rts_navigation",
                executable="mission_path_publisher",
                name="mission_path_publisher",
                parameters=[
                    {
                        "frame_id": "map",
                        "path_topic": "/mission_path",
                        "path_csv": os.environ.get("MISSION_PATH_CSV", ""),
                    }
                ],
                output="screen",
            ),

            # ---------------------------------------------------------
            # PATH FOLLOWER  (Uses SLAM odom + mission path)
            # ---------------------------------------------------------
            Node(
                package="rts_navigation",
                executable="path_follower",
                name="path_follower",
                parameters=[
                    {
                        # Disable camera-based centerline following
                        "centerline_topic": "/cv/centerline",
                        "centerline_weight": 0.0,

                        # Use SLAM odometry from Pi-B
                        "odom_topic": "/localization/odometry",

                        # Follow mission_path topic
                        "target_path_topic": "/mission_path",
                        "path_frame": "map",

                        # Path follower tuning
                        "lookahead_m": 1.0,
                        "max_steer_deg": 25.0,
                        "wheelbase_m": 1.0,

                        # Publish current target path
                        "path_pub_topic": "/nav/current_path",
                    }
                ],
                output="screen",
            ),

            # ---------------------------------------------------------
            # CONVERT SLAM_TOOLBOX POSE -> NAV ODOM FOR PATH FOLLOWER
            # ---------------------------------------------------------
            Node(
                package="rts_navigation",
                executable="pose_to_odom",
                name="pose_to_odom",
                parameters=[
                    {
                        "pose_topic": "/slam_toolbox/pose",
                        "odom_topic": "/localization/odometry",
                        "frame_id": "odom",
                        "child_frame_id": "base_link",
                    }
                ],
                output="screen",
            ),

            # ---------------------------------------------------------
            # COMMAND MUX – NAVIGATION MODE ONLY
            # ---------------------------------------------------------
            Node(
                package="rts_navigation",
                executable="command_mux",
                name="command_mux",
                parameters=[
                    {
                        "mode": "nav",
                        "blend.nav_weight": 1.0,
                        "output_steer_topic": "/cmd/steering_deg",
                        "output_tier_topic": "/cmd/speed_tier",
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
