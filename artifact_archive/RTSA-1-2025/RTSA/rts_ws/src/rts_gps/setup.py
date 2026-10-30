from setuptools import setup

package_name = 'rts_gps'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
      ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
      ('share/' + package_name, ['package.xml']),
      ('share/' + package_name + '/params', ['params/gps.yaml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    entry_points={'console_scripts': ['gps_logger = rts_gps.gps_logger:main']},
)

