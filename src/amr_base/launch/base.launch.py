import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory("amr_base"), "config", "base.yaml")
    params = LaunchConfiguration("params")
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=default_params,
                              description="Path to the amr_base parameter file"),
        Node(
            package="amr_base",
            executable="base_node",
            name="amr_base",
            output="screen",
            parameters=[params],
        ),
    ])
