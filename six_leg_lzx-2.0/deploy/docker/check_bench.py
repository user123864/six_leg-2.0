"""Synthetic no-IMU bench acceptance; run only in Docker --network none."""
import argparse
import json
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from hexapod_interfaces.msg import MotorCommandArray
import xacro
import yaml

NAMES = [f"{l}_{j}_joint" for l in ("lf", "lm", "lr", "rf", "rm", "rr")
         for j in ("coxa", "femur", "tibia")]


def case(kind, folder):
    node = rclpy.create_node("bench_acceptance_" + kind)
    commands, statuses = [], []
    node.create_subscription(MotorCommandArray, "/motor_command_controller/commands", commands.append, 100)
    node.create_subscription(String, "/hexapod_bench/status", lambda m: statuses.append(json.loads(m.data)),
        QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    robot = node.create_publisher(String, "/robot_description", QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    joints = node.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
    estop = node.create_publisher(Bool, "/hexapod/estop", 1)
    target = node.create_publisher(JointState, "/hexapod_bench/targets", 1)
    arm = node.create_client(SetBool, "/hexapod_bench/arm")
    profile = {"profile": {"coordinate_alignment_confirmed": kind != "uncalibrated"}, "motors": [
        {"joint": n, "calibration": {"direction": 1, "motor_zero_rad": 0.,
            "velocity_limit_rad_s": .1, "effort_limit_nm": .5},
         "operating_limits": {"position_min_rad": -1., "position_max_rad": 1., "kp_max": 5., "kd_max": .2}}
        for n in NAMES]}
    profile_path = folder / (kind + ".yaml")
    profile_path.write_text(yaml.safe_dump(profile))
    description = xacro.process_file(str(Path(get_package_share_directory("hexapod_description")) /
        "urdf/hexapod.urdf.xacro"), mappings={"hardware_motor_config": "synthetic-unused.yaml"}).toxml()
    executable = Path(get_package_prefix("hexapod_bringup")) / "lib/hexapod_bringup/bench_node.py"
    log = (folder / (kind + ".log")).open("w")
    process = subprocess.Popen([str(executable), "--ros-args", "-p", "motor_config:=" + str(profile_path)],
                               stdout=log, stderr=subprocess.STDOUT)
    frozen_stamp = None

    def spin(seconds, trigger=False):
        nonlocal frozen_stamp
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if process.poll() is not None:
                raise AssertionError("Bench node exited: " + kind)
            if not (trigger and kind == "joint_loss"):
                message = JointState()
                stamp = node.get_clock().now().to_msg()
                if not (trigger and kind == "duplicate_stamp") or frozen_stamp is None:
                    frozen_stamp = stamp
                message.header.stamp = frozen_stamp
                message.name = NAMES
                message.position = message.velocity = message.effort = [0.] * 18
                joints.publish(message)
            if not (trigger and kind == "estop_loss"):
                estop.publish(Bool(data=trigger and kind == "estop"))
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=.002)

    def request_arm():
        request = SetBool.Request()
        request.data = True
        future = arm.call_async(request)
        until = time.monotonic() + 4
        while not future.done() and time.monotonic() < until:
            spin(.02)
        assert future.done(), "arm response timeout"
        return future.result()

    try:
        until = time.monotonic() + 15
        while robot.get_subscription_count() == 0 or not arm.service_is_ready():
            assert time.monotonic() < until, "discovery timeout"
            spin(.02)
        robot.publish(String(data=description))
        spin(.4)
        assert not any(c.kp or c.kd or c.effort for m in commands for c in m.commands), \
            "No drive output before explicit arm; fault paths may publish a zero-gain stop"
        if kind == "uncalibrated":
            assert not request_arm().success
            assert statuses[-1]["reason"].startswith("configuration:")
            return {"passed": True, "uncalibrated_rejected": True}
        until = time.monotonic() + 5
        while not statuses or not statuses[-1]["ready"]:
            assert time.monotonic() < until, "bench readiness timeout"
            spin(.02)
        assert not node.get_publishers_info_by_topic("/odometry/filtered")
        assert request_arm().success
        spin(.12)
        message = JointState()
        message.header.stamp = node.get_clock().now().to_msg()
        message.name = [NAMES[0]]
        message.position = [.02 if kind != "target_limit" else .1]
        target.publish(message)
        spin(3.2 if kind == "nominal" else .4, trigger=kind != "nominal")
        assert any(any(c.kp > 0 for c in m.commands) for m in commands)
        for message in commands:
            assert [c.joint_name for c in message.commands] == NAMES
            assert all(c.kp == c.kd == c.effort == 0 for c in message.commands[1:])
            assert abs(message.commands[0].position) <= .035
        spin(.15)
        expected = {"nominal": "session_complete", "estop": "emergency_stop",
                    "target_limit": "target:", "joint_loss": "feedback_estop_or_command_source_lost",
                    "duplicate_stamp": "feedback_estop_or_command_source_lost",
                    "estop_loss": "feedback_estop_or_command_source_lost"}[kind]
        assert statuses[-1]["reason"].startswith(expected), statuses[-1]
        assert all(c.kp == c.kd == c.effort == 0 for c in commands[-1].commands)
        assert not request_arm().success, "Fault must latch"
        return {"passed": True, "reason": statuses[-1]["reason"], "frames": len(commands),
                "odometry_published": False}
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=6)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        log.close()
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not Path("/.dockerenv").exists() or any(name != "lo" for _, name in socket.if_nameindex()):
        raise SystemExit("Requires isolated Docker --network none; synthetic inputs must not reach hardware")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result = {"passed": False, "synthetic_inputs": True, "hardware_loaded": False}
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            result["cases"] = {}
            for kind in ("nominal", "estop", "joint_loss", "estop_loss", "duplicate_stamp", "target_limit", "uncalibrated"):
                try:
                    result["cases"][kind] = case(kind, folder)
                finally:
                    for log in folder.glob("*.log"):
                        (args.output.parent / log.name).write_bytes(log.read_bytes())
            result["passed"] = True
    finally:
        rclpy.shutdown()
        args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
