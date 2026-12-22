"""Robot model only: robot_state_publisher with the URDF.

fake_joints:=true adds joint_state_publisher so the wheel TFs exist without amr_base
(handy for checking the model in Foxglove before the drive board is running).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution([FindPackageShare("amr_bringup"), "urdf", "amr.urdf.xacro"])
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("fake_joints", default_value="false",
                              description="Publish zero wheel angles (use when amr_base isn't running)"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            condition=IfCondition(LaunchConfiguration("fake_joints")),
        ),
    ])
