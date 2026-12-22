#!/usr/bin/env python3
"""Explicitly armed three-second bench sessions with real feedback and e-stop."""
import json
import math
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from hexapod_interfaces.msg import MotorCommand, MotorCommandArray
import yaml

from bench_core import BenchSession, NAMES


class BenchNode(Node):
    def __init__(self):
        super().__init__("hexapod_bench")
        path = self.declare_parameter("motor_config", "").value
        joint = self.declare_parameter("joint", "lf_coxa_joint").value
        self.selected = self.declare_parameter("joints", [joint]).value
        with open(path) as stream:
            self.profile = yaml.safe_load(stream)
        self.core = None
        self.failure = None
        self.joints = None
        self.joint_received = self.estop_received = self.last_tick = 0.
        self.joint_stamp = 0
        self.command = self.create_publisher(MotorCommandArray, "/motor_command_controller/commands", 1)
        self.status = self.create_publisher(String, "~/status", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/robot_description", self.description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, "/joint_states", self.feedback, qos_profile_sensor_data)
        self.create_subscription(Bool, "/hexapod/estop", self.estop, 1)
        self.create_subscription(JointState, "~/targets", self.target, 1)
        self.create_service(SetBool, "~/arm", self.arm)
        self.create_timer(.005, self.tick)
        self.create_timer(.1, self.report)

    def description(self, message):
        if self.core or self.failure:
            return
        try:
            self.core = BenchSession(self.profile, ET.fromstring(message.data), self.selected)
        except (ValueError, KeyError, TypeError, AttributeError, ET.ParseError) as error:
            self.fail("configuration: " + str(error))

    def fresh_stamp(self, message):
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        return stamp if stamp > 0 and 0 <= age <= .1 else 0

    def feedback(self, message):
        stamp = self.fresh_stamp(message)
        if not stamp or stamp <= self.joint_stamp:
            return
        if len(message.name) != 18 or set(message.name) != set(NAMES) or \
                any(len(v) != 18 for v in (message.position, message.velocity, message.effort)) or \
                not all(math.isfinite(v) for row in (message.position, message.velocity, message.effort) for v in row):
            self.fail("invalid_joint_feedback")
            return
        self.joints = tuple(dict(zip(message.name, row)) for row in
                            (message.position, message.velocity, message.effort))
        self.joint_stamp = stamp
        self.joint_received = time.monotonic()

    def estop(self, message):
        if message.data:
            self.fail("emergency_stop")
        else:
            self.estop_received = time.monotonic()

    def ready(self):
        now = time.monotonic()
        return self.core is not None and not self.failure and self.joints is not None and \
            0 <= now - self.joint_received <= .1 and 0 <= now - self.estop_received <= .1 and \
            self.fresh_stamp_value() and self.command.get_subscription_count() == 1 and \
            self.count_publishers("/motor_command_controller/commands") == 1

    def fresh_stamp_value(self):
        return 0 <= (self.get_clock().now().nanoseconds - self.joint_stamp) * 1e-9 <= .1

    def arm(self, request, response):
        try:
            if not request.data:
                self.fail("operator_stop")
            elif not self.ready():
                raise ValueError("Requires confirmed calibration, fresh joints/e-stop, and one command source/consumer")
            else:
                self.core.arm(*self.joints[:2])
                self.last_tick = time.monotonic()
            response.success = True
            response.message = "armed_three_seconds" if request.data else "stop_requested_check_firmware"
        except ValueError as error:
            response.success = False
            response.message = str(error)
        return response

    def target(self, message):
        try:
            if not self.core or not self.fresh_stamp(message) or len(set(message.name)) != len(message.name) or \
                    len(message.name) != len(message.position) or message.velocity or message.effort:
                raise ValueError("Invalid or stale target")
            self.core.set_target(dict(zip(message.name, message.position)))
        except ValueError as error:
            self.fail("target: " + str(error))

    def publish(self, rows):
        message = MotorCommandArray()
        message.header.stamp = self.get_clock().now().to_msg()
        for name, position, velocity, effort, kp, kd in rows:
            message.commands.append(MotorCommand(joint_name=name, position=position,
                velocity=velocity, effort=effort, kp=kp, kd=kd))
        self.command.publish(message)

    def fail(self, reason):
        if self.failure:
            return
        self.failure = reason
        if self.core:
            self.core.stop(reason)
        if self.joints and rclpy.ok():
            self.publish([(name, self.joints[0][name], 0., 0., 0., 0.) for name in NAMES])
        self.get_logger().error(reason + "; restart and recheck required; motor disable must be confirmed by hardware")

    def tick(self):
        if not self.core or not self.core.armed or self.failure:
            return
        if not self.ready():
            self.fail("feedback_estop_or_command_source_lost")
            return
        now = time.monotonic()
        try:
            rows = self.core.step(now - self.last_tick, *self.joints)
            self.last_tick = now
            if rows is None:
                self.fail("session_complete")
            else:
                self.publish(rows)
        except ValueError as error:
            self.fail(str(error))

    def report(self):
        self.status.publish(String(data=json.dumps({"mode": "bench_no_imu", "ready": bool(self.ready()),
            "armed": bool(self.core and self.core.armed), "reason": self.failure,
            "joints": list(self.selected), "session_limit_sec": 3.0})))


def main():
    rclpy.init()
    node = BenchNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.fail("shutdown")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
