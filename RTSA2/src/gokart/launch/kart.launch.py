"""
Starts the whole go-kart:   ros2 launch gokart kart.launch.py

  camera_node          system Python   camera/image_raw
  unitree L2 driver    system          /unilidar/cloud      (Ethernet 192.168.1.62)
  l2_obstacle_node     system Python   /lidar_avoid
  yolop_node           AI venv Python  kart/steering_cmd  (+ serial to the Arduino)

Switch parts off for testing:   ros2 launch gokart kart.launch.py lidar:=false
                                ros2 launch gokart kart.launch.py ai:=false
Old RPLidar C1 instead of L2:   ros2 launch gokart kart.launch.py lidar_model:=c1
Mount calibration file:         ~/ros2_ws/src/gokart/config/l2_mount.yaml
                                (written by scripts/l2_calibrate.py, no rebuild needed)
"""
import os

from ament_index_python.packages import (PackageNotFoundError, get_package_prefix,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

import gokart


def lidar_is(model):
    """True when lidar:=true and lidar_model:=<model>."""
    return IfCondition(PythonExpression([
        "'", LaunchConfiguration('lidar'), "' == 'true' and '",
        LaunchConfiguration('lidar_model'), "' == '", model, "'"]))


def l2_driver():
    """Unitree L2 over Ethernet/UDP (same settings as unitree_lidar_ros2/launch.py, no RViz)."""
    cond = lidar_is('l2')
    try:
        get_package_prefix('unitree_lidar_ros2')
    except PackageNotFoundError:
        return [LogInfo(condition=cond,
                        msg='unitree_lidar_ros2 NOT found - source '
                            '~/unilidar_sdk2/unitree_lidar_ros2/install/setup.bash')]
    return [Node(package='unitree_lidar_ros2', executable='unitree_lidar_ros2_node',
                 name='unitree_lidar_ros2_node', output='screen', condition=cond,
                 respawn=True, respawn_delay=2.0,
                 parameters=[{
                     'initialize_type': 2,          # 2 = UDP / Ethernet
                     'work_mode': 0,
                     'use_system_timestamp': True,
                     'range_min': 0.0,
                     'range_max': 100.0,
                     'cloud_scan_num': 18,
                     'serial_port': '/dev/ttyACM0',
                     'baudrate': 4000000,
                     'lidar_port': 6101,
                     'lidar_ip': '192.168.1.62',
                     'local_port': 6201,
                     'local_ip': '192.168.1.2',
                     'cloud_frame': 'unilidar_lidar',
                     'cloud_topic': 'unilidar/cloud',
                     'imu_frame': 'unilidar_imu',
                     'imu_topic': 'unilidar/imu',
                 }])]


def c1_driver():
    """The old RPLidar C1 driver, whichever way rplidar_ros was installed."""
    cond = lidar_is('c1')
    port = LaunchConfiguration('lidar_port')
    try:
        share = get_package_share_directory('rplidar_ros')
        prefix = get_package_prefix('rplidar_ros')
    except PackageNotFoundError:
        return [LogInfo(condition=cond,
                        msg='rplidar_ros is NOT installed: the lidar driver was not started')]

    c1_launch = os.path.join(share, 'launch', 'rplidar_c1_launch.py')
    if os.path.exists(c1_launch):
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(c1_launch),
                                         launch_arguments={'serial_port': port}.items(),
                                         condition=cond)]
    exe = 'rplidar_node'
    if not os.path.exists(os.path.join(prefix, 'lib', 'rplidar_ros', exe)):
        exe = 'rplidar_composition'
    return [Node(package='rplidar_ros', executable=exe, name='rplidar_node', output='screen',
                 condition=cond,
                 parameters=[{'serial_port': port, 'serial_baudrate': 460800,
                              'frame_id': 'laser', 'inverted': False,
                              'angle_compensate': True, 'scan_mode': 'Standard'}])]


def generate_launch_description():
    yolop_file = os.path.join(os.path.dirname(gokart.__file__), 'yolop_node.py')

    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_model', default_value='l2'),     # l2 | c1
        DeclareLaunchArgument('ai', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),   # C1 only
        DeclareLaunchArgument('l2_mount', default_value=os.path.expanduser(
            '~/ros2_ws/src/gokart/config/l2_mount.yaml')),
        DeclareLaunchArgument('venv_python',
                              default_value=os.path.expanduser('~/yolo-env/bin/python')),
        DeclareLaunchArgument('engine',
                              default_value='~/ros2_ws/models/yolo26s-sem.engine'),

        Node(package='gokart', executable='camera_node', name='camera_node', output='screen',
             respawn=True, respawn_delay=3.0,
             condition=IfCondition(LaunchConfiguration('camera'))),

        # ---------------- L2 (default) ----------------
        *l2_driver(),
        Node(package='gokart', executable='l2_obstacle_node', name='l2_obstacle_node',
             output='screen', respawn=True, respawn_delay=2.0,
             parameters=[LaunchConfiguration('l2_mount')],
             condition=lidar_is('l2')),

        # ---------------- old C1 (lidar_model:=c1) ----------------
        *c1_driver(),
        Node(package='gokart', executable='lidar_obstacle_node', name='lidar_obstacle_node',
             output='screen', respawn=True, respawn_delay=2.0,
             condition=lidar_is('c1')),

        # The AI node runs with the venv's Python (the only one that has torch + tensorrt).
        ExecuteProcess(
            cmd=[LaunchConfiguration('venv_python'), '-u', yolop_file,
                 '--ros-args', '-p', ['engine_path:=', LaunchConfiguration('engine')]],
            name='yolop_node', output='screen', respawn=True, respawn_delay=3.0,
            condition=IfCondition(LaunchConfiguration('ai'))),
    ])
