from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")

    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")

    return LaunchDescription(
        [
            # -----------------------------
            # SLAM Toolbox (LiDAR-only)
            # -----------------------------
            Node(
                package="slam_toolbox",
                executable="sync_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[slam_cfg],
            ),

            # --------------------------------------------
            # LiDAR pose relative to the cart's base_link
            # --------------------------------------------
            # NOTE:
            #   This MUST publish: base_link → laser
            #
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="lidar_tf",
                arguments=[
                    "0.813",   # x
                    "0.464",   # y
                    "1.048",   # z
                    "0",       # roll
                    "-0.1152", # pitch
                    "0.0017",  # yaw
                    "base_link",
                    "laser"
                ],
            ),

            # -------------------------------------------------
            # REMOVED: robot_localization EKF
            # SLAM Toolbox already outputs: map → odom
            # -------------------------------------------------
        ]
    )
