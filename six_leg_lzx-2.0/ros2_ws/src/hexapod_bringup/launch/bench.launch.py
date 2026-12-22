"""Supported joint-space bench work; no gait, IMU or synthetic odometry."""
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
        DeclareLaunchArgument("joint", default_value="lf_coxa_joint"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("hexapod_bringup"), "launch", "control.launch.py"])),
            launch_arguments={
                "hardware_dry_run": "false", "hardware_can_mode": "physical",
                "physical_control_mode": "bench",
                "hardware_motor_config": LaunchConfiguration("motor_config"),
                "hardware_left_can_interface": LaunchConfiguration("left_can_interface"),
                "hardware_right_can_interface": LaunchConfiguration("right_can_interface"),
            }.items()),
        Node(package="hexapod_bringup", executable="bench_node.py", output="screen",
             on_exit=Shutdown(reason="Bench node exited"),
             parameters=[{"motor_config": LaunchConfiguration("motor_config"),
                          "joint": LaunchConfiguration("joint")}]),
    ])
