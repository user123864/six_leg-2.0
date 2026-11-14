"""Explicit headless MuJoCo entry; dry-run/vcan defaults stay in bringup."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("publish_base_truth", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("hexapod_bringup"), "launch", "control.launch.py"])),
            launch_arguments={
                "hardware_plugin": "hexapod_sim/MujocoSystemHardware",
                "hardware_dry_run": "true",
                "publish_base_truth": LaunchConfiguration("publish_base_truth"),
                "use_sim_time": "false",
            }.items(),
        )
    ])
