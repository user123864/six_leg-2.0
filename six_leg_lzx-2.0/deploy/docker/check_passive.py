"""Read ROS feedback and controller configuration; creates no command publisher."""
import argparse
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import rclpy
from controller_manager_msgs.srv import ListControllers
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from check_dryrun import call, NAMES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = {'passed': False, 'command_publisher_created': False}
    rclpy.init()
    node = rclpy.create_node('hexapod_passive_check')
    try:
        client = node.create_client(GetParameters, '/robot_state_publisher/get_parameters')
        request = GetParameters.Request()
        request.names = ['robot_description']
        root = ET.fromstring(call(node, client, request).values[0].string_value)
        hardware = root.find('./ros2_control/hardware')
        mode = hardware.findtext("param[@name='can_mode']", '').strip()
        assert mode in ('raw_observe', 'read_only'), 'Passive backend required'
        assert hardware.findtext("param[@name='dry_run']", '').strip() == 'false'
        assert hardware.findtext('plugin', '').strip() == 'hexapod_hardware/HexapodSystemHardware'
        result['mode'] = mode
        topic = '/hexapod/motor_states' if mode == 'raw_observe' else '/joint_states'
        result['topic'] = topic
        result['units'] = 'motor rad, rad/s, N*m' if mode == 'raw_observe' else 'URDF rad, rad/s, N*m'
        client = node.create_client(ListControllers, '/controller_manager/list_controllers')
        controllers = {c.name: c.state for c in call(node, client, ListControllers.Request()).controller}
        assert controllers == {'joint_state_broadcaster': 'active'}, controllers
        result['controllers'] = controllers
        samples = []
        node.create_subscription(JointState, topic, samples.append, qos_profile_sensor_data)
        deadline = time.monotonic() + 6
        good = 0
        latest = None
        maximum_stamp_age = 0.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            for message in samples:
                if set(message.name) != set(NAMES) or len(message.name) != 18:
                    continue
                if not all(len(array) == 18 and all(math.isfinite(x) for x in array)
                           for array in (message.position, message.velocity, message.effort)):
                    continue
                age = node.get_clock().now().nanoseconds * 1e-9 - (
                    message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)
                if not -0.01 <= age <= 0.2:
                    continue
                maximum_stamp_age = max(maximum_stamp_age, age)
                good += 1
                latest = message
            samples.clear()
        assert good >= 20, 'Insufficient fresh complete 18-motor feedback: ' + str(good)
        result['complete_frames'] = good
        result['maximum_ros_stamp_age_sec'] = maximum_stamp_age
        result['latest'] = {name: {'position': latest.position[i], 'velocity': latest.velocity[i],
                                    'effort': latest.effort[i]} for i, name in enumerate(latest.name)}
        result['passed'] = True
    except Exception as error:
        result['error'] = str(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
