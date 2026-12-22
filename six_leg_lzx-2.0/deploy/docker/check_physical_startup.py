"""Check inactive startup and failed activation on isolated virtual CAN only."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SetHardwareComponentState
from lifecycle_msgs.msg import State
from rcl_interfaces.srv import GetParameters
import rclpy
import yaml

from check_dryrun import call


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--host-vcan', action='store_true',
                        help='Nano kernel fallback: create only can90/can91 of type vcan in ROS domain 199')
    args = parser.parse_args()
    if not Path('/.dockerenv').exists():
        raise SystemExit('Requires Docker')
    if args.host_vcan:
        if os.environ.get('ROS_DOMAIN_ID') != '199' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise SystemExit('Virtual CAN fallback requires ROS_DOMAIN_ID=199 and ROS_LOCALHOST_ONLY=1')
        interfaces = ('can90', 'can91')
    elif any(name != 'lo' for _, name in socket.if_nameindex()):
        raise SystemExit('Requires a fresh Docker --network none container with NET_ADMIN')
    else:
        interfaces = ('can0', 'can1')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result = {'passed': False, 'virtual_can_only': True, 'synthetic_calibration': True}
    sockets = []
    created = []
    process = None
    node = None
    rclpy.init()
    try:
        for interface in interfaces:
            if interface in {name for _, name in socket.if_nameindex()}:
                raise RuntimeError('Refusing to adopt an existing interface: ' + interface)
            subprocess.check_call(['ip', 'link', 'add', interface, 'type', 'vcan'])
            created.append(interface)
            subprocess.check_call(['ip', 'link', 'set', interface, 'up'])
            info = json.loads(subprocess.check_output(['ip', '-j', '-d', 'link', 'show', interface]))
            assert info[0]['linkinfo']['info_kind'] == 'vcan'
            monitor = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            monitor.bind((interface,))
            monitor.setblocking(False)
            sockets.append(monitor)

        def drain():
            frames = []
            for bus, monitor in enumerate(sockets):
                while True:
                    try:
                        raw = monitor.recv(16)
                    except BlockingIOError:
                        break
                    can_id, size, payload = struct.unpack('=IB3x8s', raw)
                    frames.append({'bus': bus, 'id': can_id, 'data': payload[:size].hex()})
            return frames

        config_path = Path(get_package_share_directory('hexapod_can')) / 'config/motors.yaml'
        config = yaml.safe_load(config_path.read_text())
        config['buses']['left']['interface'] = interfaces[0]
        config['buses']['right']['interface'] = interfaces[1]
        tools = Path(get_package_prefix('hexapod_can')) / 'lib/hexapod_can'
        subprocess.check_call([str(tools / 'socket_can_vcan_test'), *interfaces])
        subprocess.check_call([str(tools / 'dual_can_motor_manager_vcan_test'), str(config_path), *interfaces])
        result['socketcan_and_dual_bus_tools_passed'] = True
        drain()  # Separate the transport tool traffic from the startup measurement.
        # Test data stays in this network namespace and is never installed on the robot.
        for motor in config['motors']:
            motor['calibration'] = {'direction': 1, 'motor_zero_rad': 0.0,
                                    'velocity_limit_rad_s': 1.0, 'effort_limit_nm': 1.0}
            motor['feedback_status_encoding'] = 'status_nibble'
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory) / 'virtual-only-motors.yaml'
            fixture.write_text(yaml.safe_dump(config))
            with open(str(args.output.parent / 'startup.log'), 'w') as log:
                process = subprocess.Popen(['ros2', 'launch', 'hexapod_bringup', 'control.launch.py',
                    'hardware_dry_run:=false', 'hardware_can_mode:=physical',
                    'hardware_motor_config:=' + str(fixture), 'hardware_left_can_interface:=' + interfaces[0],
                    'hardware_right_can_interface:=' + interfaces[1]], stdout=log, stderr=subprocess.STDOUT)
                node = rclpy.create_node('physical_startup_check')
                hardware = node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
                controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')
                state = call(node, hardware, ListHardwareComponents.Request()).component
                assert len(state) == 1 and state[0].state.id == State.PRIMARY_STATE_INACTIVE
                result['initial_state'] = state[0].state.label
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline:
                    found = {c.name: c.state for c in call(node, controllers, ListControllers.Request()).controller}
                    if found == {'joint_state_broadcaster': 'active'}:
                        break
                    time.sleep(0.1)
                else:
                    raise AssertionError('Unexpected startup controllers: ' + str(found))
                time.sleep(0.2)
                assert not drain(), 'Inactive startup must transmit no CAN frames'
                result['inactive_startup_can_frames'] = 0
                subprocess.run(['ros2', 'run', 'controller_manager', 'spawner',
                    'motor_command_controller', '--inactive', '--controller-manager', '/controller_manager'],
                    check=True, timeout=40)
                parameters = node.create_client(GetParameters, '/motor_command_controller/get_parameters')
                parameter_request = GetParameters.Request()
                parameter_request.names = ['physical_interlock', 'command_timeout_sec']
                values = call(node, parameters, parameter_request).values
                assert values[0].bool_value and abs(values[1].double_value - 0.1) < 1e-9
                assert not drain(), 'Loading an inactive controller must transmit no CAN frames'
                result['physical_interlock_configuration_verified'] = True
                activation = node.create_client(SetHardwareComponentState,
                    '/controller_manager/set_hardware_component_state')
                request = SetHardwareComponentState.Request()
                request.name = 'HexapodSystem'
                request.target_state.id = State.PRIMARY_STATE_ACTIVE
                def local_echo():
                    # Locally synthesized frames must not count as real firmware acknowledgement.
                    for motor in config['motors']:
                        bus = motor['bus'] == 'right'
                        payload = bytes([motor['command_id'] & 15, 0x7f, 0xff, 0x7f, 0xf7, 0xff, 0, 0])
                        sockets[bus].send(struct.pack('=IB3x8s', motor['feedback_id'], 8, payload))
                echo_timer = node.create_timer(0.01, local_echo)
                response = call(node, activation, request)
                node.destroy_timer(echo_timer)
                assert not response.ok, 'No firmware response must prevent activation'
                result['local_echo_cannot_confirm_firmware_state'] = True
                time.sleep(0.2)
                frames = drain()
                expected = {(motor['bus'] == 'right', motor['command_id']) for motor in config['motors']}
                assert {(f['bus'], f['id']) for f in frames} == expected, frames
                assert all(f['data'] == 'fffffffffffffffd' for f in frames), \
                    'Failed confirmation must not send enable or drive packets'
                result['failed_activation_frames'] = frames
                result['activation_rejected_without_feedback'] = True
                result['passed'] = True
    except Exception as error:
        result['error'] = str(error)
        raise
    finally:
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for monitor in sockets:
            monitor.close()
        for interface in reversed(created):
            subprocess.run(['ip', 'link', 'delete', interface], check=False)
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    main()
