#!/usr/bin/env python3
"""Observe actual simulator trajectories; relay real state for loss injection."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from hexapod_interfaces.msg import SimBaseState, GaitStatus, MotorCommandArray
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters

NAMES = [f"{leg}_{joint}_joint" for leg in ("lf", "lm", "lr", "rf", "rm", "rr")
         for joint in ("coxa", "femur", "tibia")]


def require(value, message):
    if not value:
        raise AssertionError(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("nominal", "velocity_loss", "joint_loss", "base_loss", "ik_failure"), required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    result = {"case": args.case, "status": "failed"}
    node = None
    records, commands, statuses = [], [], []
    base = joints = command = status = None
    forward_joints = forward_base = True
    phase = "startup"
    origin = time.monotonic()
    description = []
    try:
        rclpy.init()
        node = rclpy.create_node("gait_acceptance")
        joint_relay = node.create_publisher(JointState, "/gait_test/joints", qos_profile_sensor_data)
        base_relay = node.create_publisher(SimBaseState, "/gait_test/base", qos_profile_sensor_data)
        velocity_pub = node.create_publisher(Twist, "/cmd_vel", 10)
        node.create_subscription(String, "/robot_description", description.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        def joint_callback(message):
            nonlocal joints
            require(len(message.name) == len(set(message.name)) == 18 and set(message.name) == set(NAMES),
                    "Actual joint feedback names differ from canonical order")
            index = [message.name.index(name) for name in NAMES]
            joints = {"q": [message.position[i] for i in index],
                      "dq": [message.velocity[i] for i in index],
                      "torque": [message.effort[i] for i in index],
                      "stamp_ns": message.header.stamp.sec*10**9+message.header.stamp.nanosec}
            if forward_joints:
                joint_relay.publish(message)

        def base_callback(message):
            nonlocal base
            require(message.header.frame_id == "world" and message.child_frame_id == "base_link", "Invalid base frame contract")
            base = message
            if forward_base:
                base_relay.publish(message)
            if joints is None:
                return
            p, q = message.pose.position, message.pose.orientation
            v, w = message.twist.linear, message.twist.angular
            item = {"wall": time.monotonic()-origin, "phase": phase,
                    "sim": message.simulation_time,
                    "base_stamp_ns": message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                    "base_position": [p.x,p.y,p.z], "base_xyzw": [q.x,q.y,q.z,q.w],
                    "linear_base": [v.x,v.y,v.z], "angular_base": [w.x,w.y,w.z], **joints}
            if command is not None:
                item["desired_q"] = command["q"]
            if status is not None:
                item.update(activation=status.activation, state=status.state,
                            contacts=list(status.planned_contact), reason=status.reason,
                            status_sim=status.simulation_time)
            records.append(item)

        def status_callback(message):
            nonlocal status
            status = message
            statuses.append({"wall": time.monotonic()-origin, "sim": message.simulation_time,
                "state": message.state, "activation": message.activation,
                "contacts": list(message.planned_contact), "reason": message.reason,
                "command_published": message.command_published,
                "maximum_ik_error": message.maximum_ik_error})

        def command_callback(message):
            nonlocal command
            require(len(message.commands) == 18 and {c.joint_name for c in message.commands} == set(NAMES),
                    "Gait output must name all 18 joints exactly once")
            by_name = {c.joint_name: c for c in message.commands}
            command = {"wall": time.monotonic()-origin, "phase": phase}
            for field, key in (("position","q"),("velocity","dq"),("effort","feedforward"),("kp","kp"),("kd","kd")):
                command[key] = [getattr(by_name[n],field) for n in NAMES]
                require(all(math.isfinite(x) for x in command[key]), "Non-finite motor command")
            commands.append(command)

        node.create_subscription(JointState, "/joint_states", joint_callback, qos_profile_sensor_data)
        node.create_subscription(SimBaseState, "/hexapod_sim/base_state", base_callback, qos_profile_sensor_data)
        node.create_subscription(GaitStatus, "/hexapod_gait/status", status_callback,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(MotorCommandArray, "/motor_command_controller/commands", command_callback, 10)

        def wait(predicate, seconds, label):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                if predicate():
                    return
                rclpy.spin_once(node, timeout_sec=.001)
            require(predicate(), "Timed out: " + label)

        wait(lambda: base is not None and joints is not None and status is not None and
             status.state == GaitStatus.STANDING and status.command_published and base.simulation_time > .02,
             25, "initial stand with real feedback")

        def run(label, duration, velocity=None):
            nonlocal phase
            phase = label
            start = base.simulation_time
            deadline = time.monotonic()+max(10, duration*3)
            next_publish = 0
            while base.simulation_time-start < duration:
                require(time.monotonic() < deadline, "Simulation failed to advance")
                require(status.state != GaitStatus.FAULTED, "Unexpected gait fault: " + status.reason)
                now = time.monotonic()
                if velocity is not None and now >= next_publish:
                    message = Twist(); message.linear.x = velocity
                    velocity_pub.publish(message); next_publish = now+.04
                rclpy.spin_once(node, timeout_sec=.001)

        run("stand", 1.0, 0.0)
        standing = [r for r in records if r["phase"] == "stand"]
        require(standing, "Missing standing trajectory")
        if args.case in ("nominal", "velocity_loss"):
            x0 = base.pose.position.x
            run("walk", 6.0, .008)
            stop_wall = time.monotonic()-origin
            stop_sim = base.simulation_time
            run("stop", 5.0, 0.0 if args.case == "nominal" else None)
            require(status.state == GaitStatus.STANDING and status.activation == 0, "Smooth stop did not return to stand")
            walking = [r for r in records if r["phase"] == "walk"]
            progress = walking[-1]["base_position"][0]-x0
            require(progress > .005, "No actual MuJoCo forward progress")
            groups = []
            for s in statuses:
                if s["activation"] < .8:
                    continue
                c = s["contacts"]
                even_swing = all(not c[i] for i in (0,2,4)) and all(c[i] for i in (1,3,5))
                odd_swing = all(c[i] for i in (0,2,4)) and all(not c[i] for i in (1,3,5))
                g = "LF/LR/RM" if even_swing else "LM/RF/RR" if odd_swing else None
                if g and (not groups or g != groups[-1]):
                    groups.append(g)
            require(len(groups) >= 4 and len(set(groups)) == 2, "Tripod groups did not alternate")
            stopped = [r for r in records if r["phase"] == "stop" and r["sim"] > base.simulation_time-.5]
            drift = stopped[-1]["base_position"][0]-stopped[0]["base_position"][0]
            require(abs(drift) < .002, "Body did not settle after smooth stop")
            transition = [s for s in statuses if s["wall"] > stop_wall and s["activation"] > 0]
            require(transition and any(s["state"] == GaitStatus.TRANSITIONING for s in transition), "No stop transition observed")
            jump = max(abs(b["activation"]-a["activation"]) for a,b in zip(transition,transition[1:]))
            require(jump < .05, "Gait activation stopped discontinuously")
            require(all(s["state"] != GaitStatus.FAULTED for s in statuses), "Nominal motion faulted")
            if args.case == "velocity_loss":
                require(any(s["reason"] == "cmd_vel_timeout_smooth_stop" for s in transition), "Velocity watchdog was not observed")
            result.update(forward_progress_m=progress, tripod_swing_sequence=groups,
                          final_half_second_drift_m=drift, stop_activation_max_jump=jump,
                          stop_at_simulation_time=stop_sim, stop_at_wall=stop_wall)
        else:
            run("driven", .5, 0.0)
            require(max(abs(t) for t in joints["torque"]) > .01, "Need nonzero actual torque before fault")
            phase = "fault"
            injected = time.monotonic()-origin
            if args.case == "joint_loss":
                forward_joints = False
            elif args.case == "base_loss":
                forward_base = False
            else:
                client = node.create_client(SetParameters, "/hexapod_gait/set_parameters")
                require(client.wait_for_service(timeout_sec=5), "Missing test parameter service")
                request = SetParameters.Request(parameters=[Parameter(name="test_ik_offset_x",
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=2.0))])
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                require(future.done() and all(x.successful for x in future.result().results), "IK fault injection rejected")
            expected = {"joint_loss":"joint_feedback_timeout", "base_loss":"base_state_timeout", "ik_failure":"ik_failure"}[args.case]
            wait(lambda: status.state == GaitStatus.FAULTED, 2, "latched fault")
            require(status.reason.startswith(expected), "Wrong fault reason: " + status.reason)
            fault_seen = time.monotonic()-origin
            wait(lambda: max(abs(t) for t in joints["torque"]) <= 1e-9, .5, "actual zero actuator torque")
            zero_seen = time.monotonic()-origin
            deadline = time.monotonic()+.25
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.001)
            require(max(abs(t) for t in joints["torque"]) <= 1e-9, "Actuator torque resumed after fault")
            require(not any(c["wall"] > fault_seen+.03 for c in commands), "Old motor commands were republished after fault")
            require(status.state == GaitStatus.FAULTED, "Fault auto-recovered")
            result.update(fault=status.reason, injected_at_wall=injected,
                          fault_observed_at_wall=fault_seen, zero_torque_at_wall=zero_seen,
                          last_motor_command_at_wall=commands[-1]["wall"],
                          final_max_abs_actual_torque=max(abs(t) for t in joints["torque"]))
        healthy = [r for r in records if r["phase"] not in ("startup","fault") and "desired_q" in r]
        height = min(r["base_position"][2] for r in healthy)
        tilt = max(math.acos(max(-1,min(1,1-2*(r["base_xyzw"][0]**2+r["base_xyzw"][1]**2)))) for r in healthy)
        error = max(abs(q-d) for r in healthy for q,d in zip(r["q"],r["desired_q"]))
        torque = max(abs(t) for r in records for t in r["torque"])
        require(height >= .06 and tilt <= .45, "Body height/tilt failed")
        require(error < .25 and torque <= 7+1e-8, "Tracking/torque limit failed")
        result.update(status="passed", minimum_body_height_m=height, maximum_tilt_rad=tilt,
                      maximum_joint_tracking_error_rad=error, maximum_actual_torque_nm=torque,
                      samples=len(records))
        print(json.dumps(result, indent=2), flush=True)
    except (Exception, KeyboardInterrupt) as error:
        result["error"] = type(error).__name__+": "+str(error)
        raise
    finally:
        (args.output_dir/"result.json").write_text(json.dumps(result,indent=2)+"\n")
        for name, data in (("trajectory.jsonl",records),("commands.jsonl",commands),("status.jsonl",statuses)):
            with (args.output_dir/name).open("w") as stream:
                for item in data:
                    stream.write(json.dumps(item)+"\n")
        if description:
            (args.output_dir/"robot.urdf").write_text(description[-1].data)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
