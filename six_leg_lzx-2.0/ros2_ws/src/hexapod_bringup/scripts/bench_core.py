"""Bounded joint-space bench session; no IMU, base pose or gait inputs."""
import math

NAMES = [f"{leg}_{joint}_joint" for leg in ("lf", "lm", "lr", "rf", "rm", "rr")
         for joint in ("coxa", "femur", "tibia")]


class BenchSession:
    def __init__(self, profile, model, selected):
        if not selected or len(selected) > 3 or len(set(selected)) != len(selected):
            raise ValueError("Select one to three unique joints on one leg")
        if any(name not in NAMES for name in selected) or len({s[:2] for s in selected}) != 1:
            raise ValueError("Bench mode permits only one leg at a time")
        if profile.get("profile", {}).get("coordinate_alignment_confirmed") is not True:
            raise ValueError("Physical coordinate alignment must be explicitly confirmed")
        motors = {m["joint"]: m for m in profile["motors"]}
        if set(motors) != set(NAMES) or len(profile["motors"]) != 18:
            raise ValueError("Requires all 18 calibrated motors")
        self.limits = {}
        for name in NAMES:
            motor = motors[name]
            c = motor.get("calibration")
            if not c or c["direction"] not in (-1, 1):
                raise ValueError(f"Missing calibration: {name}")
            values = [c[key] for key in ("motor_zero_rad", "velocity_limit_rad_s", "effort_limit_nm")]
            if not all(math.isfinite(v) for v in values) or min(values[1:]) <= 0:
                raise ValueError(f"Invalid calibrated limits: {name}")
            operation = motor["operating_limits"]
            travel = sorted((v - c["motor_zero_rad"]) / c["direction"] for v in
                            (operation["position_min_rad"], operation["position_max_rad"]))
            limit = model.find(f"./joint[@name='{name}']/limit")
            lower, upper = max(travel[0], float(limit.get("lower"))), min(travel[1], float(limit.get("upper")))
            kp = min(5.0, operation["kp_max"])
            kd = min(0.2, operation["kd_max"])
            velocity = min(0.05, c["velocity_limit_rad_s"])
            effort = min(0.5, c["effort_limit_nm"])
            if not all(math.isfinite(v) for v in (lower, upper, kp, kd, velocity, effort)) or \
                    lower >= upper or kp <= 0 or kd < 0:
                raise ValueError(f"Invalid bench limits: {name}")
            self.limits[name] = (lower, upper, kp, kd, velocity, effort)
        self.selected = set(selected)
        self.armed = False
        self.fault = None
        self.elapsed = 0.0
        self.start = self.position = self.target = None

    def arm(self, positions, velocities):
        if self.armed or self.fault:
            raise ValueError("Session already used; restart and recheck before rearming")
        for name in NAMES:
            lo, hi, *_ = self.limits[name]
            if not math.isfinite(positions[name]) or not lo <= positions[name] <= hi or \
                    not math.isfinite(velocities[name]) or abs(velocities[name]) > 0.2:
                raise ValueError(f"Joint is moving or outside calibrated travel: {name}")
        self.start = dict(positions)
        self.position = dict(positions)
        self.target = dict(positions)
        self.armed = True

    def set_target(self, targets):
        if not self.armed or not targets or not set(targets) <= self.selected:
            raise ValueError("Target requires armed selected joints")
        for name, value in targets.items():
            lo, hi, *_ = self.limits[name]
            if not math.isfinite(value) or not lo <= value <= hi or \
                    abs(value - self.start[name]) > math.radians(2):
                raise ValueError(f"Target exceeds calibrated travel or +/-2 degree envelope: {name}")
        self.target.update(targets)

    def stop(self, reason):
        self.armed = False
        self.fault = reason

    def step(self, dt, positions, velocities, efforts):
        if not self.armed:
            raise ValueError("Session not armed")
        if not 0 < dt <= 0.1:
            raise ValueError("Bench scheduling gap")
        self.elapsed += dt
        if self.elapsed >= 3.0:
            self.stop("session_complete")
            return None
        commands = []
        for name in NAMES:
            lo, hi, kp, kd, speed, torque = self.limits[name]
            if not all(math.isfinite(v) for v in (positions[name], velocities[name], efforts[name])) or \
                    not lo <= positions[name] <= hi or abs(efforts[name]) > torque:
                raise ValueError(f"Invalid feedback or bench effort limit: {name}")
            if name not in self.selected:
                commands.append((name, positions[name], 0., 0., 0., 0.))
                continue
            difference = self.target[name] - self.position[name]
            advance = max(-speed * dt, min(speed * dt, difference))
            self.position[name] += advance
            if abs(kp * (self.position[name] - positions[name]) - kd * velocities[name]) > torque:
                raise ValueError(f"Predicted bench torque exceeds limit: {name}")
            commands.append((name, self.position[name], 0., 0., kp, kd))
        return commands
