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

    # ---------------------------------------------------------
    # NEW-STYLE TF arguments (required in ROS 2 Jazzy!)
    # STATIC TRANSFORMS WILL DEFINITELY RUN NOW
    # ---------------------------------------------------------
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_tf",
        arguments=[
            "--x", "0.813",
            "--y", "0.464",
            "--z", "1.048",
            "--roll", "0",
            "--pitch", "-0.1152",
            "--yaw", "0",
            "base_link",
            "laser",
        ],
        output="screen",
    )

    odom_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_base_tf",
        arguments=[
            "--x", "0",
            "--y", "0",
            "--z", "0",
            "--roll", "0",
            "--pitch", "0",
            "--yaw", "0",
            "odom",
            "base_link",
        ],
        output="screen",
    )

    return LaunchDescription([
        slam_node,
        lidar_tf,
        odom_base_tf,
    ])
