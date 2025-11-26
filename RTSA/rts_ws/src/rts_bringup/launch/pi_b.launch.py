from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import LifecycleNode, Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")

    # ----------------------------------------------------------
    # SLAM Toolbox lifecycle node (ROS 2 Jazzy)
    # ----------------------------------------------------------
    slam_node = LifecycleNode(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        namespace='',
        output="screen",
        parameters=[slam_cfg],
        autostart=True,  # configure + activate automatically
    )

    # ----------------------------------------------------------
    # Static transforms (DELAYED so SLAM toolbox is ACTIVE first)
    # ----------------------------------------------------------
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_tf",
        # 0.813 forward, 0.464 left, 1.048 up, pitch = -0.1152 rad
        arguments=[
            "0.813", "0.464", "1.048",
            "0", "-0.1152", "0",
            "base_link", "laser"
        ],
    )

    odom_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_base_tf",
        arguments=[
            "0", "0", "0",
            "0", "0", "0",
            "odom", "base_link"
        ],
    )

    # Delay TFs for 2 seconds to ensure SLAM is ACTIVE and listening
    delayed_tfs = TimerAction(
        period=2.0,
        actions=[lidar_tf, odom_base_tf]
    )

    return LaunchDescription([
        slam_node,
        delayed_tfs
    ])
