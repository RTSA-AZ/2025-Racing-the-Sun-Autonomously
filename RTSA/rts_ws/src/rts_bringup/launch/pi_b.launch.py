from launch import LaunchDescription
from launch_ros.actions import Node, LifecycleNode
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnStateTransition
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    bringup_share = get_package_share_directory("rts_bringup")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")
    loc_cfg = os.path.join(bringup_share, "params", "localization.yaml")

    # ----------------------------------------------------------
    # SLAM Toolbox (Lifecycle Node, ROS 2 Jazzy)
    # ----------------------------------------------------------
    slam_node = LifecycleNode(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_cfg],
    )

    # ----------------------------------------------------------
    # Auto-Configure and Auto-Activate SLAM Toolbox
    # ----------------------------------------------------------
    slam_activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='unconfigured',
            goal_state='inactive',
            entities=[
                Node(
                    package='ros2cli',
                    executable='ros2',
                    arguments=['lifecycle', 'set', '/slam_toolbox', 'activate'],
                    output='screen',
                )
            ],
        )
    )

    # ----------------------------------------------------------
    # Static LiDAR → base_link transform
    # ----------------------------------------------------------
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_tf",
        # LiDAR pose relative to base_link (meters, radians)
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
    # VISUAL DATA FUSION (DISABLED — kept exactly as requested)
    # ----------------------------------------------------------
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

    return LaunchDescription([
        slam_node,
        slam_activate,
        lidar_tf,
        odom_base_tf,

        # commented EKF is kept above as requested
    ])
