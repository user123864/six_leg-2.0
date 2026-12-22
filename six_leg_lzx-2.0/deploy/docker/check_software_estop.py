"""End-to-end software-stop checks against the C++ controller, without CAN access."""
import argparse
import json
from pathlib import Path
import signal
import socket
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from hexapod_interfaces.msg import MotorCommand, MotorCommandArray
import xacro
import yaml

NAMES = [f"{leg}_{joint}_joint" for leg in ("lf", "lm", "lr", "rf", "rm", "rr")
         for joint in ("coxa", "femur", "tibia")]


def run(folder):
    node = rclpy.create_node("software_estop_acceptance")
    actual, states = [], []
    node.create_subscription(JointState, "/joint_states", actual.append, qos_profile_sensor_data)
    node.create_subscription(Bool, "/hexapod/estop", lambda m: states.append(m.data), 20)
    commands = node.create_publisher(MotorCommandArray, "/motor_command_controller/commands", 1)
    clients = {name: node.create_client(Trigger, "/hexapod_software_estop/" + name)
               for name in ("stop", "reset", "status")}
    processes, logs = [], []
    manager = None
    source_path = Path(get_package_prefix("hexapod_bringup")) / "lib/hexapod_bringup/software_estop_node.py"
    prefix = Path(get_package_prefix("controller_manager")) / "lib/controller_manager"
    root = Path(get_package_share_directory("hexapod_description"))
    description = xacro.process_file(str(root / "urdf/hexapod.urdf.xacro"), mappings={
        "hardware_motor_config": "unused-synthetic.yaml"}).toxml()
    assert '<param name="dry_run">true</param>' in description
    config = yaml.safe_load((Path(get_package_share_directory("hexapod_bringup")) /
                             "config/controllers.yaml").read_text())
    config["controller_manager"]["ros__parameters"].update(robot_description=description, update_rate=200)
    config["motor_command_controller"]["ros__parameters"].update(
        physical_interlock=True, physical_control_mode="bench")
    path = folder / "controller.yaml"
    path.write_text(yaml.safe_dump(config))

    def spawn(name, command):
        log = (folder / (name + ".log")).open("w")
        logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        processes.append(process)
        return process

    def end(process, signum=signal.SIGINT):
        if process.poll() is None:
            process.send_signal(signum)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            if manager is not None:
                assert manager.poll() is None, "controller manager exited"
            message = MotorCommandArray()
            message.header.stamp = node.get_clock().now().to_msg()
            message.commands = [MotorCommand(joint_name=name, position=.01, velocity=0.,
                effort=0., kp=1., kd=.1) for name in NAMES]
            if commands is not None:
                commands.publish(message)
            rclpy.spin_once(node, timeout_sec=.01)

    def call(name, success=True):
        assert clients[name].wait_for_service(timeout_sec=8), "missing " + name
        future = clients[name].call_async(Trigger.Request())
        until = time.monotonic() + 5
        while not future.done():
            assert time.monotonic() < until, "service timeout " + name
            spin(.01)
        response = future.result()
        assert response.success is success, response.message
        return json.loads(response.message)

    def at(value):
        assert actual and len(actual[-1].position) == 18, "missing joint feedback"
        assert all(abs(v - value) < 1e-8 for v in actual[-1].position), list(actual[-1].position)

    def reset():
        nonlocal commands
        # Old publishers must exit and buffered commands must expire first.
        assert call("reset", success=False)["estop"] is True
        node.destroy_publisher(commands)
        commands = None
        spin(1.)
        assert call("reset")["estop"] is False
        commands = node.create_publisher(MotorCommandArray, "/motor_command_controller/commands", 1)

    def start_manager(name):
        nonlocal manager
        if manager is not None:
            end(manager)
            manager = None
            spin(.4)
        manager = spawn(name, [str(prefix / "ros2_control_node"), "--ros-args", "--params-file", str(path)])
        spawner = spawn(name + "-spawner", [str(prefix / "spawner"), "joint_state_broadcaster",
            "motor_command_controller", "--controller-manager-timeout", "30", "--service-call-timeout", "15"])
        deadline = time.monotonic() + 45
        while spawner.poll() is None:
            assert time.monotonic() < deadline, "controller startup timeout"
            spin(.03)
        assert spawner.returncode == 0, "spawner failed"
        spin(.5)

    try:
        source = spawn("source-1", [str(source_path)])
        spin(2.)
        assert call("status")["estop"] is True
        assert states and all(states), "source must start stopped"
        start_manager("startup-controller")
        at(0.)
        reset()
        spin(.3)
        at(0.)  # Existing controller latch must survive release.

        start_manager("stop-controller")
        at(.01)
        state = call("stop")
        assert state["estop"] is True and state["motor_disable_confirmed"] is None
        spin(.2)
        at(0.)
        reset()
        spin(.3)
        at(0.)

        start_manager("loss-controller")
        at(.01)
        end(source, signal.SIGKILL)  # No graceful final stop message: verify freshness timeout.
        spin(.35)
        at(0.)
        states.clear()
        source = spawn("source-2", [str(source_path)])
        spin(2.)
        assert call("status")["estop"] is True
        assert states and all(states), "restart must not restore released permission"
        reset()
        spin(.3)
        at(0.)

        conflict = node.create_publisher(Bool, "/hexapod/estop", 1)
        spin(2.)
        assert call("status")["estop"] is True
        assert call("reset", success=False)["estop"] is True
        node.destroy_publisher(conflict)
        spin(2.)
        assert call("status")["estop"] is True
        call("stop")  # Finish latched.
        return {"passed": True, "hardware_dry_run": True, "can_frames_transmitted": 0,
                "startup_latched": True, "stop_clears_controller_outputs": True,
                "reset_does_not_resume": True, "source_loss_stops": True,
                "source_restart_latched": True, "multiple_sources_reject_reset": True,
                "active_motion_session_rejects_reset": True,
                "motor_disable_confirmed": None}
    finally:
        for process in reversed(processes):
            end(process)
        for log in logs:
            log.close()
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not Path("/.dockerenv").exists() or any(name != "lo" for _, name in socket.if_nameindex()):
        raise SystemExit("Requires Docker --network none")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result = {"passed": False}
    rclpy.init()
    try:
        result = run(args.output.parent)
    finally:
        rclpy.shutdown()
        args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
