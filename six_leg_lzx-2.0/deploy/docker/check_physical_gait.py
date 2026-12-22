"""Exercise the physical gait adapter with synthetic ROS inputs in network isolation.

Run inside Docker with --network none. This never loads the CAN hardware plugin.
"""
import argparse
import json
import math
from pathlib import Path
import signal
import socket
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from hexapod_interfaces.msg import GaitStatus, MotorCommandArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

NAMES = [leg + '_' + joint + '_joint' for leg in ('lf', 'lm', 'lr', 'rf', 'rm', 'rr')
         for joint in ('coxa', 'femur', 'tibia')]


def check_case(kind, description, log_dir, gains_file=None):
    node = rclpy.create_node('synthetic_gait_' + kind)
    commands, statuses = [], []
    node.create_subscription(MotorCommandArray, '/motor_command_controller/commands', commands.append, 100)
    node.create_subscription(GaitStatus, '/hexapod_gait/status', statuses.append,
                             QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    robot = node.create_publisher(String, '/robot_description',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    joints = node.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
    odom = node.create_publisher(Odometry, '/odometry/filtered', qos_profile_sensor_data)
    estop = node.create_publisher(Bool, '/hexapod/estop', 1)
    velocity = node.create_publisher(Twist, '/cmd_vel', 10)
    log = open(str(log_dir / (kind + '.log')), 'w')
    executable = Path(get_package_prefix('hexapod_gait_ros')) / 'lib/hexapod_gait_ros/gait_node'
    arguments = [str(executable), '--ros-args', '-p', 'physical:=true']
    if gains_file is not None:
        arguments += ['-p', 'gains_file:=' + str(gains_file)]
    process = subprocess.Popen(arguments,
                               stdout=log, stderr=subprocess.STDOUT)
    last_joint_stamp = None

    def spin(seconds, feed=False, speed=0.0, trigger=False):
        nonlocal last_joint_stamp
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise AssertionError('Gait node exited; inspect ' + kind + '.log')
            stamp = node.get_clock().now().to_msg()
            v = Twist()
            v.linear.x = speed
            velocity.publish(v)
            if feed:
                j = JointState()
                if not (trigger and kind == 'duplicate_joints') or last_joint_stamp is None:
                    last_joint_stamp = stamp
                j.header.stamp = last_joint_stamp
                j.name = NAMES
                # Existing model IK regression pose; all-zero joints can be
                # singular or at the reach boundary when the feet start moving.
                j.position = [0.0, -0.35, 0.8] * 6
                j.velocity = [0.0] * 18
                j.effort = [0.0] * 18
                joints.publish(j)
                if not (trigger and kind == 'odometry_timeout'):
                    o = Odometry()
                    o.header.stamp = stamp
                    o.header.frame_id = 'odom'
                    o.child_frame_id = 'base_link'
                    o.pose.pose.position.z = 0.25
                    o.pose.pose.orientation.w = 1.0
                    odom.publish(o)
                if not (trigger and kind == 'estop_timeout'):
                    estop.publish(Bool(data=trigger and kind == 'estop'))
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.001)
            time.sleep(0.003)

    try:
        deadline = time.monotonic() + 15
        while robot.get_subscription_count() < 1:
            if time.monotonic() > deadline:
                raise AssertionError('Gait adapter discovery timeout')
            spin(0.02)
        robot.publish(String(data=description))
        spin(0.4, speed=0.002)
        assert not commands, 'Missing feedback must inhibit all motor commands'
        spin(0.45, feed=True)
        assert any(s.state == GaitStatus.STANDING and s.command_published for s in statuses), \
            'Fresh inputs must permit standing'
        assert commands, 'Standing did not produce commands'
        for message in commands:
            assert [c.joint_name for c in message.commands] == NAMES
            assert all(math.isfinite(getattr(c, field)) for c in message.commands
                       for field in ('position', 'velocity', 'effort', 'kp', 'kd'))
        spin(0.25, feed=True, speed=0.002)
        assert any(s.state in (GaitStatus.TRANSITIONING, GaitStatus.WALKING) for s in statuses), \
            'cmd_vel must enter a gait transition'
        spin(0.25, feed=True, trigger=True)
        faults = [s.reason for s in statuses if s.state == GaitStatus.FAULTED]
        expected = {'estop': 'emergency_stop', 'odometry_timeout': 'base_state_timeout',
                    'estop_timeout': 'estop_feedback_timeout',
                    'duplicate_joints': 'joint_feedback_timeout'}[kind]
        assert expected in faults, 'Expected {}, received {}'.format(expected, faults)
        # A fault produces a zero-gain stop frame and cannot resume on fresh inputs.
        assert all(c.kp == 0 and c.kd == 0 and c.effort == 0 for c in commands[-1].commands)
        count = len(commands)
        spin(0.2, feed=True, speed=0.002)
        assert len(commands) == count, 'Fault must latch until process restart'
        return {'case': kind, 'passed': True, 'command_frames': count, 'fault': expected}
    finally:
        process.send_signal(signal.SIGINT) if process.poll() is None else None
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        log.close()
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--gains-file', type=Path, help='Validate an imported gain profile with synthetic inputs')
    args = parser.parse_args()
    if any(name != 'lo' for _, name in socket.if_nameindex()):
        raise SystemExit('Synthetic input tests require Docker --network none (loopback only)')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    description = subprocess.check_output(['xacro',
        get_package_share_directory('hexapod_description') + '/urdf/hexapod.urdf.xacro',
        'hardware_dry_run:=false', 'hardware_can_mode:=physical'], text=True)
    result = {'passed': False, 'synthetic_inputs': True, 'can_hardware_loaded': False, 'cases': []}
    rclpy.init()
    try:
        for kind in ('estop', 'odometry_timeout', 'estop_timeout', 'duplicate_joints'):
            result['cases'].append(check_case(kind, description, args.output.parent, args.gains_file))
        result['passed'] = True
    except Exception as error:
        result['error'] = str(error)
        raise
    finally:
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        rclpy.shutdown()


if __name__ == '__main__':
    main()
