from glob import glob
from setuptools import setup

setup(
    name="lekiwi_ros2_bridge",
    version="0.1.0",
    packages=["lekiwi_ros2_bridge"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/lekiwi_ros2_bridge"]),
        ("share/lekiwi_ros2_bridge", ["package.xml"]),
        ("share/lekiwi_ros2_bridge/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "pyzmq"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="xiao",
    maintainer_email="xiao@example.com",
    license="Apache-2.0",
    description="LeKiwi JSON/JPEG bridge for ROS2 Humble",
    entry_points={
        "console_scripts": [
            "bridge = lekiwi_ros2_bridge.bridge_node:main",
            "mock_host = lekiwi_ros2_bridge.mock_host:main",
        ]
    },
)
