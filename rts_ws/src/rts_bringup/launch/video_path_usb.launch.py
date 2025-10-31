from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    stitch_share = get_package_share_directory("rts_stitcher")
    center_share = get_package_share_directory("rts_centerline")
    gps_share = get_package_share_directory("rts_gps")
    hud_share = get_package_share_directory("rts_hud")
    actuator_share = get_package_share_directory("rts_actuator")

    return LaunchDescription(
        [
            Node(
                package="rts_stitcher",
                executable="pano_node",
                name="pano",
                parameters=[
                    {
                        "use_v4l2": True,
                        "devices": ["/dev/video0", "/dev/video1", "/dev/video2"],
                        "frame_width": 1280,
                        "frame_height": 720,
                        "fps": 30,
                        "stitch_params": os.path.join(
                            stitch_share, "params", "stitch.yaml"
                        ),
                    }
                ],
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
                package="rts_gps",
                executable="gps_logger",
                name="gps_logger",
                parameters=[os.path.join(gps_share, "params", "gps.yaml")],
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
