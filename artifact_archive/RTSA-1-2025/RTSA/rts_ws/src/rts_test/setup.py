from setuptools import setup

package_name = 'rts_test'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RTS Team',
    maintainer_email='kobybutler@arizona.edu',
    description='Test utilities (synthetic pano and path publishers) for RTS',
    entry_points={
        'console_scripts': [
            'pano_synth_pub = rts_test.pano_synth_pub:main',
            'gps_path_synth_pub = rts_test.gps_path_synth_pub:main',
            'video_file_pub = rts_test.video_file_pub:main',
            'pipeline_smoke_test = rts_test.pipeline_smoke_test:main',
        ],
    },
)
