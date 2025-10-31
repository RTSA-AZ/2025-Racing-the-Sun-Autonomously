from setuptools import setup

package_name = 'rts_actuator'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/params', ['params/actuator.yaml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='RTS',
    maintainer_email='rts@example.com',
    description='Serial actuator bridge for RTS cart',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'serial_bridge = rts_actuator.serial_bridge:main',
        ],
    },
)

