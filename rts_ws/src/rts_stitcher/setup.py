from setuptools import setup

package_name = 'rts_stitcher'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/params', ['params/stitch.yaml', 'params/cameras.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RTS Team',
    maintainer_email='team@ua',
    description='Three-camera panorama stitcher',
    entry_points={'console_scripts': ['pano_node = rts_stitcher.pano_node:main']},
)
