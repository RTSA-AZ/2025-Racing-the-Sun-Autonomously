from launch import LaunchDescription
from launch_ros.actions import Node, LifecycleNode
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")
    loc_cfg = os.path.join(bringup_share, "params", "localization.yaml")

    # ----------------------------------------------------------
    # SLAM Toolbox lifecycle node (ROS 2 Jazzy) with autostart
    # ----------------------------------------------------------
    slam_node = LifecycleNode(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        namespace='',                  # required in Jazzy
        output="screen",
        parameters=[slam_cfg],
        autostart=True,                # auto configure + activate
    )

    # ----------------------------------------------------------
    # Static LiDAR → base_link transform (meters, roll/pitch/yaw)
    # ----------------------------------------------------------
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_tf",
        arguments=[
            "0.813",    # x forward
            "0.464",    # y right
            "1.048",    # z up
            "0",        # roll
            "-0.1152",  # pitch (downward tilt)
            "0",        # yaw
            "base_link",
            "laser"
        ],
    )

    # ----------------------------------------------------------
    # Static odom → base_link transform (identity)
    # ----------------------------------------------------------
    odom_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_base_tf",
        arguments=[
            "0", "0", "0",    # x y z
            "0", "0", "0",    # roll pitch yaw
            "odom",
            "base_link"
        ],
    )

    return LaunchDescription([
        slam_node,
        lidar_tf,
        odom_base_tf,
    ])
