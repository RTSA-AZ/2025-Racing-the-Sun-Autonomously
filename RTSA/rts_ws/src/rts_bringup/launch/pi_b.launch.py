from launch import LaunchDescription
from launch_ros.actions import Node, LifecycleNode
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction
import os


def generate_launch_description():

    bringup_share = get_package_share_directory("rts_bringup")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")
    loc_cfg = os.path.join(bringup_share, "params", "localization.yaml")

    # ----------------------------------------------------------
    # SLAM Toolbox lifecycle node (Jazzy)
    # ----------------------------------------------------------
    slam_node = LifecycleNode(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_cfg],
    )

    # ----------------------------------------------------------
    # Auto-configure SLAM (WAIT 2 SEC)
    # ----------------------------------------------------------
    slam_configure = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='ros2cli',
                executable='ros2',
                arguments=['lifecycle', 'set', '/slam_toolbox', 'configure'],
                output='screen'
            )
        ]
    )

    # ----------------------------------------------------------
    # Auto-activate SLAM (WAIT 4 SEC)
    # ----------------------------------------------------------
    slam_activate = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='ros2cli',
                executable='ros2',
                arguments=['lifecycle', 'set', '/slam_toolbox', 'activate'],
                output='screen'
            )
        ]
    )

    # ----------------------------------------------------------
    # Static LiDAR → base_link transform
    # ----------------------------------------------------------
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_tf",
        arguments=["0.813", "0.464", "1.048", "0", "-0.1152", "0.0017", "base_link", "laser"],
    )

    # ----------------------------------------------------------
    # Static odom → base_link transform (identity)
    # ----------------------------------------------------------
    odom_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_base_tf",
        arguments=["0", "0", "0", "0", "0", "0", "odom", "base_link"],
    )

    # ----------------------------------------------------------
    # VISUAL DATA FUSION (Commented out as requested)
    # ----------------------------------------------------------
    # Node(
    #     package="robot_localization",
    #     executable="ekf_node",
    #     name="ekf_filter_node",
    #     output="screen",
    #     parameters=[loc_cfg],
    #     remappings=[("/odometry/filtered", "/localization/odometry")],
    # ),

    return LaunchDescription([
        slam_node,
        slam_configure,
        slam_activate,
        lidar_tf,
        odom_base_tf
    ])
