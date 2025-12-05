#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Defaults
    default_video = PathJoinSubstitution(
        [
            FindPackageShare("rts_orbslam3"),
            "...",  # ignored; we set a workspace default below
        ]
    )
    # Workspace-relative default video that your current node actually uses
    ws_default_video = "/home/kobybutler/rts_dev/Racing-the-Sun-Autonomously/road_videos/TestDrive1_h264.mp4"

    default_settings = PathJoinSubstitution(
        [FindPackageShare("rts_orbslam3"), "params", "EuRoC.yaml"]
    )

    default_voc = PathJoinSubstitution(
        [FindPackageShare("rts_orbslam3"), "params", "ORBvoc.txt"]
    )

    video_arg = DeclareLaunchArgument(
        "video_file_pub.path",
        default_value=ws_default_video,
        description="Absolute path to input video file",
    )

    settings_arg = DeclareLaunchArgument(
        "center_mono.settings_file",
        default_value=default_settings,
        description="Absolute path to ORB-SLAM3 camera settings YAML",
    )

    # Helpful OpenCV/WSL defaults; can be overridden in the shell
    env_backend = SetEnvironmentVariable("OPENCV_VIDEOIO_PRIORITY_GSTREAMER", "0")
    env_ffmpeg = SetEnvironmentVariable("OPENCV_VIDEOIO_PRIORITY_FFMPEG", "100")
    #env_gl_sw = SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1")
    #env_qt_off = SetEnvironmentVariable("QT_QPA_PLATFORM", "offscreen")

    video_node = Node(
        package="rts_test",
        executable="video_file_pub",
        name="video_file_pub",
        output="screen",
        parameters=[
            {
                # IMPORTANT: this must match the actual parameter name read by your publisher.
                # Most simple publishers use "path".
                "path": LaunchConfiguration("video_file_pub.path"),
                "loop": True,
                "topic": "/cam_center/image_raw",
                "fps": 30,
                "resize_width": 1280,
                "resize_height": 720,
            }
        ],
    )

    mono_node = Node(
        package="rts_orbslam3",
        executable="mono_cam_node",
        name="center_mono",
        output="screen",
        parameters=[
            {
                # This param name matches what your logs showed being used.
                "settings_file": LaunchConfiguration("center_mono.settings_file"),
                "voc_file": default_voc,
                # Disable Pangolin viewer by default; enable explicitly if you have GL support.
                "use_viewer": False
            }
        ],
    )

    return LaunchDescription(
        [
            video_arg,
            settings_arg,
            env_backend,
            env_ffmpeg,
            video_node,
            mono_node,
        ]
    )
