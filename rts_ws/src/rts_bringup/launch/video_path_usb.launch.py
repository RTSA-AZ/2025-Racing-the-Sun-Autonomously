from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='rts_stitcher', executable='pano_node', name='pano',
             parameters=[{'use_v4l2': True,
                          'devices': ['/dev/video0','/dev/video1','/dev/video2'],
                          'frame_width': 1280, 'frame_height': 720, 'fps': 30,
                          'stitch_params': '/home/ubuntu/Racing-the-Sun-Autonomously/rts_ws/src/rts_stitcher/params/stitch.yaml'}]),
        Node(package='rts_centerline', executable='centerline_node', name='centerline',
             parameters=['/home/ubuntu/Racing-the-Sun-Autonomously/rts_ws/src/rts_centerline/params/roi.yaml',
                         '/home/ubuntu/Racing-the-Sun-Autonomously/rts_ws/src/rts_centerline/params/centerline.yaml']),
        Node(package='rts_gps', executable='gps_logger', name='gps_logger',
             parameters=['/home/ubuntu/Racing-the-Sun-Autonomously/rts_ws/src/rts_gps/params/gps.yaml']),
        Node(package='rts_hud', executable='overlay_node', name='hud',
             parameters=['/home/ubuntu/Racing-the-Sun-Autonomously/rts_ws/src/rts_hud/params/hud.yaml'])
    ])
