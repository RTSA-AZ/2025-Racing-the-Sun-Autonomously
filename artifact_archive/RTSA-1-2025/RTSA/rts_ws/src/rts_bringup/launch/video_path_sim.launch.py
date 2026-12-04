from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    center_share = get_package_share_directory("rts_centerline")
    hud_share = get_package_share_directory("rts_hud")
    actuator_share = get_package_share_directory("rts_actuator")

    return LaunchDescription(
        [
            # Synthetic panorama publisher (no physical cameras needed)
            Node(
                package="rts_test",
                executable="pano_synth_pub",
                name="pano_synth",
                parameters=[{"pano_topic": "/camera/pano", "width": 1280, "height": 720, "fps": 15}],
            ),
            # Optional: synthetic GPS path publisher for HUD overlay
            Node(
                package="rts_test",
                executable="gps_path_synth_pub",
                name="gps_path_synth",
                parameters=[{"path_topic": "/gps_path", "frame_id": "map", "rate": 5.0}],
            ),
            Node(
                package="rts_centerline",
                executable="centerline_node",
                name="centerline",
                parameters=[
                    os.path.join(center_share, "params", "roi.yaml"),
                    os.path.join(center_share, "params", "centerline.yaml"),
                ],
            ),
            Node(
                package="rts_hud",
                executable="overlay_node",
                name="hud",
                parameters=[os.path.join(hud_share, "params", "hud.yaml")],
            ),
            Node(
                package="rts_actuator",
                executable="serial_bridge",
                name="serial_bridge",
                parameters=[os.path.join(actuator_share, "params", "actuator.yaml")],
            ),
        ]
    )
