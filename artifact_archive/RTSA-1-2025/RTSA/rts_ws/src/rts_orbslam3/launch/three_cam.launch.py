from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("rts_orbslam3")
    params_dir = os.path.join(share, "params")
    return LaunchDescription([
        Node(
            package="rts_orbslam3",
            executable="three_cam_node",
            name="three_cam",
            parameters=[
                {
                    "voc_file": os.path.join(params_dir, "ORBvoc.txt"),
                    "settings_files": [
                        os.path.join(params_dir, "cam0_orb.yaml"),
                        os.path.join(params_dir, "cam1_orb.yaml"),
                        os.path.join(params_dir, "cam2_orb.yaml"),
                    ],
                    "image_topics": [
                        "/cam0/image_raw",
                        "/cam1/image_raw",
                        "/cam2/image_raw",
                    ],
                    "use_viewer": False,
                    "save_kf_traj_dir": "",
                    "save_cam_traj_dir": "",
                }
            ],
        )
    ])

