from glob import glob
import os

from setuptools import setup


package_name = "sense_slam"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, "semantic"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml") + glob("config/*.xml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "navigation_guard = sense_slam.navigation_guard:main",
            "visual_odom_gate = sense_slam.visual_odom_gate:main",
            "replay_static_tf = sense_slam.replay_static_tf:main",
            "saved_semantic_markers = semantic.saved_markers:main",
            "semantic_map = semantic.semantic_launcher:main",
            "semantic_map_export = semantic.semantic_launcher:export",
        ],
    },
    zip_safe=True,
    maintainer="SENSE project",
    maintainer_email="robot@example.com",
    description="RGB-D, wheel odometry and IMU fusion with RTAB-Map for SENSE.",
    license="MIT",
)
