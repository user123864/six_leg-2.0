#!/usr/bin/env python3
"""Single software stop authority; the existing hardware layer owns CAN disables."""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from software_estop_core import SoftwareStopLatch, single_motor_allows_reset


class SoftwareEstop(Node):
    def __init__(self):
        super().__init__("hexapod_software_estop")
        self.latch = SoftwareStopLatch()
        self.last_motion_source = time.monotonic()
        self.motor_seen = False
        self.motor_status = None
        self.motor_status_at = 0.
        self.create_subscription(String, "/hexapod/single_motor/status", self.motor_state, 1)
        self.output = self.create_publisher(Bool, "/hexapod/estop", 1)
        self.status = self.create_publisher(String, "/hexapod/estop_status", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for name, callback in (("stop", self.stop), ("reset", self.reset), ("status", self.inspect)):
            self.create_service(Trigger, "~/" + name, callback)
        self.create_timer(.02, self.tick)
        self.publish()

    def exclusive(self):
        # The node's own publisher must be discovered too; fail closed while unknown.
        return self.count_publishers("/hexapod/estop") == 1

    def motor_state(self, message):
        self.motor_seen = True
        self.motor_status_at = time.monotonic()
        try:
            self.motor_status = json.loads(message.data)
        except ValueError:
            self.motor_status = None

    def publish(self):
        self.output.publish(Bool(data=self.latch.stopped))
        self.status.publish(String(data=json.dumps(self.latch.snapshot())))

    def tick(self):
        if self.count_publishers("/motor_command_controller/commands"):
            self.last_motion_source = time.monotonic()
        if not self.exclusive():
            self.latch.stop("multiple_or_unknown_estop_sources")
        self.publish()

    def stop(self, request, response):
        self.latch.stop()
        self.publish()
        response.success = True
        response.message = json.dumps(self.latch.snapshot())
        return response

    def reset(self, request, response):
        # Require the previous motion producer to exit and its 0.1 s command
        # buffer to expire. A quick stop/reset must not revive buffered targets.
        quiet = self.count_publishers("/motor_command_controller/commands") == 0 and \
            time.monotonic() - self.last_motion_source >= .2 and \
            single_motor_allows_reset(self.motor_seen, self.motor_status,
                                      time.monotonic() - self.motor_status_at)
        response.success = self.latch.reset(self.exclusive(), quiet)
        self.publish()
        response.message = json.dumps(self.latch.snapshot())
        return response

    def inspect(self, request, response):
        if not self.exclusive():
            self.latch.stop("multiple_or_unknown_estop_sources")
            self.publish()
        response.success = True
        response.message = json.dumps(self.latch.snapshot())
        return response


def main():
    rclpy.init()
    node = SoftwareEstop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.latch.stop("source_shutdown")
        if rclpy.ok():
            node.publish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
