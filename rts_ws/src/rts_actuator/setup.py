from setuptools import find_packages, setup

package_name = 'rts_actuator'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kobybutler',
    maintainer_email='kobybutler@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = rts_actuator.serial_bridge:main',
            'udp_bridge = rts_actuator.udp_bridge:main',
        ],
    },
)
