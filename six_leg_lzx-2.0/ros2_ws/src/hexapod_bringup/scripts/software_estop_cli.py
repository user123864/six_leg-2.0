#!/usr/bin/env python3
"""Bounded request/ack client. Stop ACK means latched, not firmware confirmation."""
import argparse
import json

import rclpy
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("stop", "reset", "status", "require-released"))
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("hexapod_estop_client")
    try:
        operation = "status" if args.operation == "require-released" else args.operation
        client = node.create_client(Trigger, "/hexapod_software_estop/" + operation)
        if not client.wait_for_service(timeout_sec=3.):
            raise RuntimeError("Software stop service unavailable; motor state is unknown")
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
        if not future.done() or future.result() is None:
            raise RuntimeError("No stop service acknowledgement; motor state is unknown")
        response = future.result()
        state = json.loads(response.message)
        print(json.dumps(state))
        if not response.success:
            return 1
        if args.operation == "require-released" and state.get("estop") is not False:
            return 1
        return 0
    except (RuntimeError, ValueError) as error:
        print(json.dumps({"error": str(error), "motor_disable_confirmed": None}))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
