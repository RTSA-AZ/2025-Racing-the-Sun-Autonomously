from setuptools import setup, find_packages
import os

package_name = 'rtsa_camera_publisher'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(include=[package_name]),
    data_files=[
        # ROS 2 package index resources
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # The package.xml file
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rtsa',
    maintainer_email='rtsa@ua.edu',
    description='RTSA camera node that records video and publishes frames over ROS 2.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # CLI name        = package.module:function
            'record_and_publish_node = rtsa_camera_publisher.record_and_publish_node:main',
        ],
    },
)

