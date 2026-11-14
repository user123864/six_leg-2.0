from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    hardware_dry_run = LaunchConfiguration("hardware_dry_run")
    hardware_motor_config = LaunchConfiguration("hardware_motor_config")
    hardware_left_can_interface = LaunchConfiguration("hardware_left_can_interface")
    hardware_right_can_interface = LaunchConfiguration("hardware_right_can_interface")

    description_file = PathJoinSubstitution(
        [FindPackageShare("hexapod_description"), "urdf", "hexapod.urdf.xacro"]
    )
    controllers_file = PathJoinSubstitution(
        [FindPackageShare("hexapod_bringup"), "config", "controllers.yaml"]
    )

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                description_file,
                " hardware_dry_run:=",
                hardware_dry_run,
                " hardware_motor_config:=",
                hardware_motor_config,
                " hardware_left_can_interface:=",
                hardware_left_can_interface,
                " hardware_right_can_interface:=",
                hardware_right_can_interface,
            ]
        ),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
        ],
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            controllers_file,
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
        ],
        remappings=[("~/robot_description", "/robot_description")],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    motor_command_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "motor_command_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the ROS simulation clock.",
            ),
            DeclareLaunchArgument(
                "hardware_dry_run",
                default_value="true",
                description=(
                    "Use direct state loopback. False is currently restricted to vcan."
                ),
            ),
            DeclareLaunchArgument(
                "hardware_motor_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("hexapod_can"), "config", "motors.yaml"]
                ),
                description="Validated 18-motor CAN mapping.",
            ),
            DeclareLaunchArgument(
                "hardware_left_can_interface",
                default_value="vcan0",
                description="Left virtual CAN interface; physical CAN is blocked.",
            ),
            DeclareLaunchArgument(
                "hardware_right_can_interface",
                default_value="vcan1",
                description="Right virtual CAN interface; physical CAN is blocked.",
            ),
            robot_state_publisher,
            controller_manager,
            joint_state_broadcaster_spawner,
            motor_command_controller_spawner,
        ]
    )
