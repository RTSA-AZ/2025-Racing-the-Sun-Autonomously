from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")
    loc_cfg = os.path.join(bringup_share, "params", "localization.yaml")

    return LaunchDescription(
        [
            # ----------------------------------------------------------
            # SLAM Toolbox (LiDAR-only)
            # ----------------------------------------------------------
            Node(
                package="slam_toolbox",
                executable="sync_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[slam_cfg],
            ),

            # ----------------------------------------------------------
            # Static LiDAR → base_link transform
            # ----------------------------------------------------------
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="lidar_tf",
                # LiDAR pose relative to base_link (meters, radians)
                arguments=["0.813", "0.464", "1.048", "0", "-0.1152", "0.0017", "base_link", "laser"],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="odom_base_tf",
                arguments=["0", "0", "0", "0", "0", "0", "odom", "base_link"],
            ),


            # ----------------------------------------------------------
            # VISUAL DATA FUSION (DISABLED)
            # ----------------------------------------------------------
            # The EKF was previously fusing visual SLAM + LiDAR.
            # We comment this out to remove all visual SLAM dependence.
            #
            # Node(
            #     package="robot_localization",
            #     executable="ekf_node",
            #     name="ekf_filter_node",
            #     output="screen",
            #     parameters=[loc_cfg],
            #     remappings=[
            #         ("/odometry/filtered", "/localization/odometry"),
            #     ],
            # ),

            # ----------------------------------------------------------
            # If you had camera TFs, camera drivers, or VSLAM nodes,
            # they would also be commented out here.
            # ----------------------------------------------------------
        ]
    )
