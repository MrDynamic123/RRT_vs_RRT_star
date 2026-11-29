from setuptools import setup

setup(
    name="rrt_navigation",
    version="0.1.0",
    packages=["rrt_navigation"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rrt_navigation"]),
        ("share/rrt_navigation", ["package.xml"]),
        ("share/rrt_navigation/config", ["config/controller.yaml"]),
        ("share/rrt_navigation/launch", ["launch/navigation.launch.py"]),
    ],
    entry_points={
        "console_scripts": [
            "waypoint_follower = rrt_navigation.waypoint_follower:main",
        ]
    },
)
