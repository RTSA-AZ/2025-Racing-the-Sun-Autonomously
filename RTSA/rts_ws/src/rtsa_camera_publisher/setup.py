from setuptools import setup

package_name = 'rtsa_camera_publisher'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rtsa',
    maintainer_email='rtsa@ua.edu',
    description='RTSA Camera node for recording and publishing frames.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'record_and_publish_node = rtsa_camera_publisher.record_and_publish_node:main',
        ],
    },
)
