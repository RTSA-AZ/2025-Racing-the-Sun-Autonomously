# rts_ws/src/rts_bringup/setup.py
from setuptools import setup
from glob import glob

package_name = "rts_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],  # the Python pkg dir: rts_bringup/
    data_files=[
        # register in the ament index (required so `ros2 pkg list` can find it)
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        # install package.xml
        ("share/" + package_name, ["package.xml"]),
        # install launch files
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/params", glob("params/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RTS Team",
    maintainer_email="team@ua",
    description="Launch files for RTS video path stack",
    license="MIT",
)
