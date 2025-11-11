from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("rts_orbslam3")
    params_dir = os.path.join(share, "params")
    repo_root = os.path.dirname(os.path.dirname(os.path.dirname(share)))
    default_video = os.path.join(repo_root, 'road_videos', 'TestDrive1.mp4')

    video_pub = Node(
        package="rts_test",
        executable="video_file_pub",
        name="video_file_pub",
        parameters=[
            {
                "path": default_video,
                "loop": True,
                "topic": "/cam_center/image_raw",
                "fps": 30,
                "resize_width": 1280,
                "resize_height": 720,
            }
        ],
    )

    mono = Node(
        package="rts_orbslam3",
        executable="mono_cam_node",
        name="center_mono",
        parameters=[
            {
                "voc_file": os.path.join(params_dir, "ORBvoc.txt"),
                "settings_file": os.path.join(params_dir, "cam0_orb.yaml"),
                "use_viewer": False,
                "use_v4l2": False,
                "image_topic": "/cam_center/image_raw",
                "save_kf_traj": "",
                "save_cam_traj": "",
            }
        ],
    )

    return LaunchDescription([video_pub, mono])

