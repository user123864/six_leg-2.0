"""Verify actual C++ controller interlocks on dry-run hardware in isolation."""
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
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from hexapod_interfaces.msg import MotorCommand, MotorCommandArray
import xacro
import yaml

NAMES = [f"{l}_{j}_joint" for l in ("lf", "lm", "lr", "rf", "rm", "rr")
         for j in ("coxa", "femur", "tibia")]


def case(mode, folder):
    node = rclpy.create_node("controller_acceptance_" + mode)
    actual = []
    node.create_subscription(JointState, "/joint_states", actual.append, qos_profile_sensor_data)
    commands = node.create_publisher(MotorCommandArray, "/motor_command_controller/commands", 1)
    estop = node.create_publisher(Bool, "/hexapod/estop", 1)
    root = Path(get_package_share_directory("hexapod_description"))
    description = xacro.process_file(str(root / "urdf/hexapod.urdf.xacro"), mappings={
        "hardware_motor_config": "synthetic-unused.yaml"}).toxml()
    assert '<param name="dry_run">true</param>' in description
    config = yaml.safe_load((Path(get_package_share_directory("hexapod_bringup")) /
                             "config/controllers.yaml").read_text())
    config["controller_manager"]["ros__parameters"].update(robot_description=description, update_rate=200)
    config["motor_command_controller"]["ros__parameters"].update(
        physical_interlock=True, physical_control_mode=mode)
    path = folder / (mode + ".yaml")
    path.write_text(yaml.safe_dump(config))
    log = (folder / (mode + "-controller.log")).open("w")
    prefix = Path(get_package_prefix("controller_manager")) / "lib/controller_manager"
    manager = subprocess.Popen([str(prefix / "ros2_control_node"), "--ros-args", "--params-file", str(path)],
                               stdout=log, stderr=subprocess.STDOUT)
    spawner = subprocess.Popen([str(prefix / "spawner"), "joint_state_broadcaster", "motor_command_controller",
        "--controller-manager-timeout", "30", "--service-call-timeout", "15"], stdout=log, stderr=subprocess.STDOUT)

    def spin(seconds, send_command=True, send_estop=True, stopped=False):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            assert manager.poll() is None, "controller manager exited"
            if send_command:
                message = MotorCommandArray()
                message.header.stamp = node.get_clock().now().to_msg()
                message.commands = [MotorCommand(joint_name=name, position=.01, velocity=0.,
                    effort=0., kp=1., kd=.1) for name in NAMES]
                commands.publish(message)
            if send_estop:
                estop.publish(Bool(data=stopped))
            rclpy.spin_once(node, timeout_sec=.01)

    def at(value):
        assert actual, "No actual dry-run joint feedback"
        assert len(actual[-1].position) == 18
        assert all(abs(v - value) < 1e-8 for v in actual[-1].position), list(actual[-1].position)

    try:
        until = time.monotonic() + 45
        while spawner.poll() is None:
            assert time.monotonic() < until, "controller startup timeout"
            spin(.03)
        assert spawner.returncode == 0, "spawner failed"
        spin(.6)
        assert not node.get_publishers_info_by_topic("/odometry/filtered")
        if mode == "locomotion":
            at(0.)
            return {"passed": True, "missing_odometry_still_blocks": True}
        at(.01)
        spin(.3, send_estop=False)
        at(0.)
        spin(.2)
        at(.01)
        spin(.3, send_command=False)
        at(0.)
        spin(.2)
        at(.01)
        spin(.08, stopped=True)
        spin(.2)
        at(0.)
        return {"passed": True, "no_odometry_required": True, "estop_loss_stops": True,
                "command_loss_stops": True, "estop_latches": True, "hardware_dry_run": True}
    finally:
        for process in (spawner, manager):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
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
        raise SystemExit("Requires Docker --network none")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result = {"passed": False, "cases": {}}
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            for mode in ("bench", "locomotion"):
                try:
                    result["cases"][mode] = case(mode, folder)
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
