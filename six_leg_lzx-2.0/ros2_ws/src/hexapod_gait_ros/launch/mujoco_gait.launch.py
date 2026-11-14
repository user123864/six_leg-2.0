"""Simulation-only cmd_vel gait. No IMU, estimator, WBC or physical CAN."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("joint_states_topic", default_value="/joint_states"),
        DeclareLaunchArgument("base_state_topic", default_value="/hexapod_sim/base_state"),
        DeclareLaunchArgument("enable_test_faults", default_value="false"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("hexapod_sim"), "launch", "mujoco.launch.py"])),
            launch_arguments={"publish_base_truth": "true"}.items()),
        Node(package="hexapod_gait_ros", executable="gait_node", output="screen",
             parameters=[{"use_sim_time": False, "enable_test_faults": ParameterValue(
                 LaunchConfiguration("enable_test_faults"), value_type=bool)}],
             remappings=[("/joint_states", LaunchConfiguration("joint_states_topic")),
                         ("/hexapod_sim/base_state", LaunchConfiguration("base_state_topic"))]),
    ])
