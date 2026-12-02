from glob import glob

from setuptools import find_packages, setup

package_name = 'gokart'

setup(
    name=package_name,
    version='5.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gokart',
    maintainer_email='user@example.com',
    description='Autonomous go-kart: camera, YOLO26s-sem steering, lidar avoidance',
    license='AGPL-3.0',
    entry_points={
        'console_scripts': [
            'camera_node = gokart.camera_node:main',
            'lidar_obstacle_node = gokart.lidar_obstacle_node:main',
            'l2_obstacle_node = gokart.l2_obstacle_node:main',
            # yolop_node needs the AI venv: start it with the launch file, or with
            #   ~/yolo-env/bin/python -m gokart.yolop_node
            'yolop_node = gokart.yolop_node:main',
        ],
    },
)
