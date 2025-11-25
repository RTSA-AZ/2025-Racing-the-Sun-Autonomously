from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    center_share = get_package_share_directory("rts_centerline")
    orb_share = get_package_share_directory("rts_orbslam3")

    roi_cfg = os.path.join(center_share, "params", "roi.yaml")
    center_cfg = os.path.join(center_share, "params", "centerline.yaml")
    orb_params = os.path.join(orb_share, "params")

    return LaunchDescription([
        Node(
            package="rts_centerline",
            executable="centerline_node",
            name="centerline",
            parameters=[
                roi_cfg,
                center_cfg,
                {"pano_topic": "/rtsa/left/image_raw"},  # point straight at the left cam
            ],
        ),
        Node(
            package="rts_orbslam3",
            executable="mono_cam_node",
            name="mono_vslam",
            parameters=[
                os.path.join(orb_params, "cam0_orb.yaml"),   # ← LOAD FULL YAML FIRST
                {
                    "voc_file": os.path.join(orb_params, "ORBvoc.txt"),
                    "settings_file": os.path.join(orb_params, "cam0_orb.yaml"),
                    "image_topic": "/rtsa/left/image_raw",
                    "frame_id": "odom",
                    "child_frame_id": "base_link",
                    "odom_topic": "/vslam/odom",
                    "publish_tf": True,
                    "pose_pub_hz": 20.0,

                    # IMPORTANT: ORBExtractor params MUST be ROS2 parameters
                    "ORBextractor.nFeatures": 2000,
                    "ORBextractor.scaleFactor": 1.2,
                    "ORBextractor.nLevels": 8,
                    "ORBextractor.iniThFAST": 8,
                    "ORBextractor.minThFAST": 5,
                }
            ],
        ),

    ])
