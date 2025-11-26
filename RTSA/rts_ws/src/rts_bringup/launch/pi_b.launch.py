from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import LifecycleNode, Node
from ament_index_python.packages import get_package_share_directory
import os
import math

def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")

    # -------------------------------------------
    # Correct quaternion for yaw/pitch/roll
    # Your angles: roll=0, pitch=-0.1152, yaw=0
    # Convert to quaternion:
    qx = math.sin(-0.1152/2)
    qy = 0.0
    qz = 0.0
    qw = math.cos(-0.1152/2)
    # -------------------------------------------

    # Dynamic lidar TF
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_tf",
        arguments=[
            "0.813", "0.464", "1.048",
            str(qx), str(qy), str(qz), str(qw),
            "base_link", "laser"
        ],
        output="screen"
    )

    # Dynamic odom → base_link TF
    odom_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_base_tf",
        arguments=[
            "0", "0", "0",
            "0", "0", "0", "1",
            "odom", "base_link"
        ],
        output="screen"
    )

    # Delay slam_toolbox startup so TF is available
    slam_node = TimerAction(
        period=1.0,  # <-- IMPORTANT FIX
        actions=[
            LifecycleNode(
                package="slam_toolbox",
                executable="sync_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[slam_cfg],
                autostart=True,
            )
        ]
    )

    return LaunchDescription([
        lidar_tf,
        odom_base_tf,
        slam_node,
    ])
