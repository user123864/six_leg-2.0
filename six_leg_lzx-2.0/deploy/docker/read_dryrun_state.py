"""Read one state sample from the running dry-run ROS container."""
import json
import math
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml


def main():
    result = dict(backend="dry_run", container_state="running", ready=False,
                  controllers={}, joints=[], error=None)
    rclpy.init()
    node = rclpy.create_node(f"hexapod_dryrun_snapshot_{os.getpid()}")
    state = None

    def receive(message):
        nonlocal state
        state = message

    node.create_subscription(JointState, "/joint_states", receive, qos_profile_sensor_data)
    try:
        client = node.create_client(ListControllers, "/controller_manager/list_controllers")
        if not client.wait_for_service(timeout_sec=2):
            raise RuntimeError("Controller manager is unavailable")
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done():
            raise RuntimeError("Controller status request timed out")
        result["controllers"] = {item.name: item.state for item in future.result().controller}
        if any(result["controllers"].get(name) != "active" for name in
               ("joint_state_broadcaster", "motor_command_controller")):
            raise RuntimeError("The two dry-run controllers are not both active")

        deadline = time.monotonic() + 2
        while state is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if state is None:
            raise RuntimeError("No joint state received")
        config = Path(get_package_share_directory("hexapod_description")) / "config/joint_order.yaml"
        names = yaml.safe_load(config.read_text(encoding="utf-8"))["joint_order"]
        arrays = (state.position, state.velocity, state.effort)
        if (len(names) != 18 or len(set(names)) != 18 or len(state.name) != 18
                or set(state.name) != set(names) or any(len(array) != 18 for array in arrays)
                or not all(math.isfinite(x) for array in arrays for x in array)):
            raise RuntimeError("Joint state does not match the 18-joint model")
        values = dict(zip(state.name, zip(*arrays)))
        result["joints"] = [dict(name=name, position_rad=values[name][0],
                                 velocity_rad_s=values[name][1], effort_nm=values[name][2])
                            for name in names]
        result["ready"] = True
    except Exception as error:
        result["error"] = str(error)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
