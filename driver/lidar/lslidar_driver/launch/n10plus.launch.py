"""Start only the N10Plus UART driver; chassis and TF remain independently owned."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("lslidar_driver")) / "config/lslidar_x10.yaml"
    return LaunchDescription(
        [
            DeclareLaunchArgument("serial_port", default_value="/dev/wheeltec_lidar"),
            DeclareLaunchArgument("params_file", default_value=str(config)),
            Node(
                package="lslidar_driver",
                executable="lslidar_driver_node",
                name="lslidar_driver_node",
                namespace="x10",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"serial_port": LaunchConfiguration("serial_port")},
                ],
                output="screen",
            ),
        ]
    )
