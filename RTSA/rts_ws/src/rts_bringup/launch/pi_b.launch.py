from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")

    slam_node = LifecycleNode(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        namespace='',
        output="screen",
        parameters=[slam_cfg],
        autostart=True,
    )

    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_tf",
        arguments=[
            "0.813", "0.464", "1.048",   # x, y, z
            "0", "-0.1152", "0",         # yaw, pitch, roll
            "base_link", "laser"         # parent -> child
        ],
        output="screen",
    )

    odom_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_base_tf",
        arguments=[
            "0", "0", "0",               # x, y, z
            "0", "0", "0",               # yaw, pitch, roll
            "odom", "base_link"          # parent -> child
        ],
        output="screen",
    )

    return LaunchDescription([
        slam_node,
        lidar_tf,
        odom_base_tf,
    ])
