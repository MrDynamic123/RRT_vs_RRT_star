"""Launch the custom rover and explicitly directed ROS bridges."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo = Path(get_package_share_directory("rrt_gazebo"))
    description = Path(get_package_share_directory("rrt_description"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world", default_value=str(gazebo / "worlds/empty_test.sdf")
            ),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(description / "models")),
            ExecuteProcess(
                cmd=["gz", "sim", "-r", LaunchConfiguration("world")], output="screen"
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                parameters=[{"config_file": str(gazebo / "config/bridge.yaml")}],
                output="screen",
            ),
        ]
    )
