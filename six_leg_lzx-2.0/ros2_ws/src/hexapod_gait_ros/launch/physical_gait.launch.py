"""Configure the physical system inactive and start the velocity adapter."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("motor_config"),
        DeclareLaunchArgument("left_can_interface"),
        DeclareLaunchArgument("right_can_interface"),
        DeclareLaunchArgument("gains_file"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("hexapod_bringup"), "launch", "control.launch.py"])),
            launch_arguments={
                "hardware_dry_run": "false",
                "hardware_can_mode": "physical",
                "hardware_motor_config": LaunchConfiguration("motor_config"),
                "hardware_left_can_interface": LaunchConfiguration("left_can_interface"),
                "hardware_right_can_interface": LaunchConfiguration("right_can_interface"),
            }.items()),
        Node(package="hexapod_gait_ros", executable="gait_node", output="screen",
             on_exit=Shutdown(reason="Physical gait node exited"),
             parameters=[{"use_sim_time": False, "physical": True,
                          "gains_file": LaunchConfiguration("gains_file")}]),
    ])
