from setuptools import setup

package_name = "rts_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="RTS",
    maintainer_email="rts@example.com",
    description="Navigation path follower and command mux for RTS autonomy",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "path_follower = rts_navigation.path_follower:main",
            "command_mux = rts_navigation.command_mux:main",
            "mission_path_publisher = rts_navigation.mission_path_publisher:main",
            "pose_to_odom = rts_navigation.pose_to_odom:main",
        ],
    },
)
