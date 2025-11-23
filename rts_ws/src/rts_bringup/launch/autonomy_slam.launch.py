from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bringup_share = get_package_share_directory("rts_bringup")
    stitch_share = get_package_share_directory("rts_stitcher")
    center_share = get_package_share_directory("rts_centerline")
    actuator_share = get_package_share_directory("rts_actuator")
    orb_share = get_package_share_directory("rts_orbslam3")

    roi_cfg = os.path.join(center_share, "params", "roi.yaml")
    center_cfg = os.path.join(center_share, "params", "centerline.yaml")
    slam_cfg = os.path.join(bringup_share, "params", "slam_toolbox.yaml")
    loc_cfg = os.path.join(bringup_share, "params", "localization.yaml")
    actuator_cfg = os.path.join(actuator_share, "params", "actuator.yaml")

    orb_params = os.path.join(orb_share, "params")

    return LaunchDescription(
        [
            # Cameras -> pano
            Node(
                package="rts_stitcher",
                executable="pano_node",
                name="pano",
                parameters=[
                    {
                        "use_v4l2": True,
                        # Two cameras on Pi A
                        "devices": ["/dev/video0", "/dev/video1"],
                        "frame_width": 1280,
                        "frame_height": 720,
                        "fps": 30,
                    }
                ],
            ),
            # Centerline extraction from stitched pano
            Node(
                package="rts_centerline",
                executable="centerline_node",
                name="centerline",
                parameters=[roi_cfg, center_cfg],
            ),
            # GPS logging (used as mission path for follower)
            Node(
                package="rts_orbslam3",
                executable="mono_cam_node",
                name="mono_vslam",
                parameters=[
                    {
                        "voc_file": os.path.join(orb_params, "ORBvoc.txt"),
                        "settings_file": os.path.join(orb_params, "cam0_orb.yaml"),
                        "image_topic": "/cam0/image_raw",
                        "frame_id": "odom",
                        "child_frame_id": "base_link",
                        "odom_topic": "/vslam/odom",
                        "publish_tf": True,
                        "pose_pub_hz": 20.0,
                    }
                ],
            ),
            # LiDAR SLAM for map building
            Node(
                package="slam_toolbox",
                executable="sync_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[slam_cfg],
            ),
            # EKF fusion of vslam + IMU (+ GPS via navsat)
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[loc_cfg],
                remappings=[
                    ("/odometry/filtered", "/localization/odometry"),
                ],
            ),
            # No GPS path follower when GPS is unavailable; rely on vision steering + lidar/VSLAM localization
            Node(
                package="rts_navigation",
                executable="command_mux",
                name="command_mux",
                parameters=[
                    {
                        "mode": "vision",
                        "blend.nav_weight": 0.7,
                        "output_steer_topic": "/cmd/steering_deg",
                        "output_tier_topic": "/cmd/speed_tier",
                        "output_brake_topic": "/cmd/brake",
                        "vision_steer_topic": "/cv/steering_deg",
                        "vision_tier_topic": "/vehicle/speed_tier",
                        "vision_brake_topic": "/cv/brake",
                    }
                ],
            ),
            # UDP bridge to drive microcontroller over Ethernet (listens to /cmd/*)
            Node(
                package="rts_actuator",
                executable="udp_bridge",
                name="udp_bridge",
                parameters=[
                    {
                        "host": "192.168.137.10",
                        "port": 5008,
                        "steer_topic": "/cmd/steering_deg",
                        "tier_topic": "/cmd/speed_tier",
                        "brake_topic": "/cmd/brake",
                        "brake_threshold": 0.05,
                    },
                ],
            ),
            # Static TF for lidar -> base (tunable via env vars if needed)
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="lidar_tf",
                arguments=["0", "0", "0.2", "0", "0", "0", "base_link", "laser"],
            ),
        ]
    )
