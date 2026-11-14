from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    hardware_dry_run = LaunchConfiguration("hardware_dry_run")
    hardware_plugin = LaunchConfiguration("hardware_plugin")
    publish_base_truth = LaunchConfiguration("publish_base_truth")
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
                " hardware_plugin:=",
                hardware_plugin,
                " publish_base_truth:=",
                publish_base_truth,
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

    # One spawner reuses its service clients and initializes controllers in order.
    controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "motor_command_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "15",
        ],
        output="screen",
    )

    def controllers_finished(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg="Controller initialization failed"),
                    EmitEvent(event=Shutdown(reason="Controller initialization failed"))]
        return [LogInfo(msg="HEXAPOD_CONTROLLERS_READY")]

    controller_startup_handler = RegisterEventHandler(
        OnProcessExit(target_action=controllers_spawner, on_exit=controllers_finished)
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the ROS simulation clock.",
            ),
            DeclareLaunchArgument(
                "publish_base_truth", default_value="false",
                description="Publish simulator-only base truth when supported by the selected plugin.",
            ),
            DeclareLaunchArgument(
                "hardware_plugin",
                default_value="hexapod_hardware/HexapodSystemHardware",
                description="ros2_control plugin; use hexapod_sim/mujoco.launch.py for MuJoCo.",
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
            controller_startup_handler,
            controllers_spawner,
        ]
    )
