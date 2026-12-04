from setuptools import setup

package_name = 'yolop_ros2'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='TODO@example.com',
    description='YOLOPv2 perception + steering for the go-kart',
    license='TODO',
    entry_points={
        'console_scripts': [
            'camera_node = yolop_ros2.camera_node:main',
            'yolop_node = yolop_ros2.yolop_node:main',
            'lidar_obstacle_node = yolop_ros2.lidar_obstacle_node:main',
        ],
    },
)
