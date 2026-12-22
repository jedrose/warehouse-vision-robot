"""Everything the robot needs to drive and see:

  robot model (robot_state_publisher) + amr_base (drive board) + RPLIDAR + Foxglove bridge

  ros2 launch amr_bringup bringup.launch.py
  ros2 launch amr_bringup bringup.launch.py pico_port:=/dev/amr_pico lidar_port:=/dev/rplidar
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pico_port = LaunchConfiguration("pico_port")
    lidar_port = LaunchConfiguration("lidar_port")
    here = FindPackageShare("amr_bringup")

    return LaunchDescription([
        DeclareLaunchArgument("pico_port", default_value="/dev/ttyACM0",
                              description="Pico 2 USB serial (or /dev/amr_pico with the udev rule)"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/ttyUSB0",
                              description="RPLIDAR USB serial (or /dev/rplidar with the udev rule)"),
        DeclareLaunchArgument("lidar", default_value="true", description="Start the RPLIDAR"),
        DeclareLaunchArgument("lidar_launch", default_value="rplidar.launch.py",
                              description="Launch file inside rplidar_ros to use"),
        DeclareLaunchArgument("foxglove", default_value="true",
                              description="Start foxglove_bridge on port 8765 for viewing from the laptop"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([here, "launch", "description.launch.py"]))),

        Node(
            package="amr_base",
            executable="base_node",
            name="amr_base",
            output="screen",
            parameters=[
                PathJoinSubstitution([FindPackageShare("amr_base"), "config", "base.yaml"]),
                {"port": pico_port, "base_frame": "base_footprint"},
            ],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("rplidar_ros"), "launch", LaunchConfiguration("lidar_launch")])),
            launch_arguments={"serial_port": lidar_port, "frame_id": "laser"}.items(),
            condition=IfCondition(LaunchConfiguration("lidar")),
        ),

        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("foxglove_bridge"), "launch", "foxglove_bridge_launch.xml"])),
            condition=IfCondition(LaunchConfiguration("foxglove")),
        ),
    ])
