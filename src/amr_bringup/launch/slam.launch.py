"""Build a map: bringup + slam_toolbox (online async mapping).

  ros2 launch amr_bringup slam.launch.py
  (second terminal) ros2 service call /amr_base/arm std_srvs/srv/Trigger
  (third terminal)  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  when done:        ros2 run nav2_map_server map_saver_cli -f ~/maps/warehouse
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = FindPackageShare("amr_bringup")
    passthrough = ["pico_port", "lidar_port", "lidar_launch", "foxglove"]
    defaults = {"pico_port": "/dev/ttyACM0", "lidar_port": "/dev/ttyUSB0",
                "lidar_launch": "rplidar.launch.py", "foxglove": "true"}
    args = [DeclareLaunchArgument(k, default_value=defaults[k]) for k in passthrough]
    args.append(DeclareLaunchArgument(
        "slam_params", default_value=PathJoinSubstitution([here, "config", "slam_toolbox.yaml"]),
        description="slam_toolbox parameter file"))

    return LaunchDescription(args + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([here, "launch", "bringup.launch.py"])),
            launch_arguments={k: LaunchConfiguration(k) for k in passthrough}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"])),
            launch_arguments={"slam_params_file": LaunchConfiguration("slam_params"),
                              "use_sim_time": "false"}.items(),
        ),
    ])
