from setuptools import setup

package_name = 'rts_centerline'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
      ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
      ('share/' + package_name, ['package.xml']),
      ('share/' + package_name + '/params', ['params/roi.yaml','params/centerline.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['centerline_node = rts_centerline.centerline_node:main']},
)

