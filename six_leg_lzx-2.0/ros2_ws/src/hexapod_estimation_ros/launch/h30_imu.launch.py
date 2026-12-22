"""Bring up the H30 IMU vendor driver and the hexapod_estimation ROS adapter.

One frame name and one topic name are shared by both nodes so that the
ImuInterface frame check can never disagree with the SDK publisher.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    baud_rate = LaunchConfiguration("baud_rate")
    frame_id = LaunchConfiguration("frame_id")
    imu_topic = LaunchConfiguration("imu_topic")
    use_orientation = LaunchConfiguration("use_orientation")

    config = PathJoinSubstitution(
        [FindPackageShare("hexapod_estimation_ros"), "config", "h30_imu.yaml"]
    )

    # Later entries in the parameters list override earlier ones, so these
    # launch arguments win over the YAML defaults.
    sdk_node = Node(
        package="yesense_std_ros2",
        executable="yesense_node_publisher",
        name="yesense_pub",
        output="screen",
        parameters=[
            config,
            {
                "serial_port": serial_port,
                "baud_rate": ParameterValue(baud_rate, value_type=int),
                "frame_id": frame_id,
                "imu_topic_ros": imu_topic,
                "utc_to_all_headers": False,
            },
        ],
    )

    bridge_node = Node(
        package="hexapod_estimation_ros",
        executable="h30_imu_bridge",
        name="h30_imu_bridge",
        output="screen",
        parameters=[
            config,
            {
                "sensor_frame": frame_id,
                "imu_topic": imu_topic,
                "use_orientation": ParameterValue(use_orientation, value_type=bool),
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "serial_port",
                default_value="/dev/wheeltec_IMU",
                description="udev alias bound to the CH9102/CP2102 USB-UART chip",
            ),
            DeclareLaunchArgument(
                "baud_rate",
                default_value="460800",
                description="H30 factory default; must match the module configuration",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="imu_sensor",
                description="Shared frame name for the SDK publisher and ImuConfig",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/imu/data_raw",
                description="Shared sensor_msgs/msg/Imu topic",
            ),
            DeclareLaunchArgument(
                "use_orientation",
                default_value="false",
                description="Enable only when the module really outputs a unit quaternion",
            ),
            sdk_node,
            bridge_node,
        ]
    )
