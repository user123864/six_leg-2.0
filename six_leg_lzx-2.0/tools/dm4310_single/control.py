"""Quintic reference, feedforward and monitor limits; no duplicated host PD."""
from dataclasses import dataclass, fields
from collections import deque
import json
import math


@dataclass(frozen=True)
class Config:
    motor_id: int = 1
    feedback_id: int = 6
    hz: float = 200.0
    kp: float = 12.0
    kd: float = 1.0
    inertia: float = 0.00172567  # Candidate output-side inertia, not identified.
    viscous: float = 0.0268747
    coulomb: float = 0.14
    asymmetric: float = 0.04
    friction_velocity: float = 0.003
    gravity_amplitude: float = 0.0
    gravity_phase: float = 0.0
    load_torque: float = 0.0
    feedforward_limit: float = 0.2
    estimated_torque_limit: float = 0.4
    velocity_limit: float = 0.02
    acceleration_limit: float = 0.03
    jerk_limit: float = 0.1
    travel_limit: float = 0.06
    actual_velocity_limit: float = 0.2
    temperature_limit: float = 50.0
    position_tolerance: float = 0.005
    velocity_tolerance: float = 0.02
    settle_time: float = 0.5
    hold_time: float = 0.5
    settle_timeout: float = 5.0
    feedback_timeout: float = 0.25
    scheduling_timeout: float = 0.05
    integral_gain: float = 0.0  # Optional output-side Nm/(rad*s); disabled in historical profiles.
    integral_limit: float = 0.16
    integral_rate_limit: float = 0.01
    integral_velocity_limit: float = 0.05
    integral_deadband: float = 0.002
    integral_feedback_gap_limit: float = 0.02
    settle_window: float = 0.0  # 0 uses historical raw velocity; >0 uses position span/window.

    def validate(self):
        for f in fields(self):
            v = getattr(self, f.name)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValueError(f"{f.name} must be a finite number")
        if type(self.motor_id) is not int or not 1 <= self.motor_id <= 15:
            raise ValueError("motor_id must be 1..15 (feedback nibble)")
        if type(self.feedback_id) is not int or not 1 <= self.feedback_id < 0x7FF:
            raise ValueError("feedback_id must be 1..0x7FE")
        signed = {"gravity_amplitude", "gravity_phase", "load_torque"}
        nonnegative = {"kp", "kd", "inertia", "viscous", "coulomb", "asymmetric",
                       "integral_gain", "integral_deadband", "settle_window"}
        for f in fields(self):
            v = getattr(self, f.name)
            if f.name not in signed and (v < 0 if f.name in nonnegative else v <= 0):
                raise ValueError(f"invalid {f.name}")
        if not (50 <= self.hz <= 500 and self.kp <= 500 and self.kd <= 5):
            raise ValueError("hz must be 50..500; kp <= 500, kd <= 5")
        if not (self.feedforward_limit <= self.estimated_torque_limit <= 10
                and self.velocity_limit <= self.actual_velocity_limit <= 30
                and self.travel_limit < 12.5 and self.temperature_limit <= 100
                and self.position_tolerance < self.travel_limit
                and 1 / self.hz < self.scheduling_timeout < 0.1):
            raise ValueError("inconsistent safety/protocol limits")
        if (self.settle_window >= self.settle_timeout
                or (self.integral_gain and (
                    self.integral_deadband > self.position_tolerance
                    or self.integral_velocity_limit > self.actual_velocity_limit
                    or self.integral_limit > self.feedforward_limit
                    or not 1 / self.hz <= self.integral_feedback_gap_limit <= self.feedback_timeout))):
            raise ValueError("inconsistent integral/settling limits")
        return self

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as source:
            return cls(**json.load(source)).validate()


class Quintic:
    def __init__(self, start, delta, config, duration=0.0):
        if not all(math.isfinite(x) for x in (start, delta, duration)) or duration < 0:
            raise ValueError("non-finite target or negative duration")
        if abs(delta) >= config.travel_limit or abs(start + delta) >= 12.5:
            raise ValueError("target exceeds travel/protocol limit")
        self.start, self.delta = start, delta
        # Exact extrema of s=10u^3-15u^4+6u^5: 15/8, 10/sqrt(3), 60.
        self.minimum_duration = max(1 / config.hz,
                                    1.875 * abs(delta) / config.velocity_limit,
                                    math.sqrt(10 / math.sqrt(3) * abs(delta) / config.acceleration_limit),
                                    (60 * abs(delta) / config.jerk_limit) ** (1 / 3))
        if duration and duration < self.minimum_duration:
            raise ValueError(f"duration must be >= {self.minimum_duration:.6f} s")
        self.duration = duration or self.minimum_duration

    def sample(self, seconds):
        u = min(1.0, max(0.0, seconds / self.duration))
        s = u**3 * (10 + u * (-15 + 6 * u))
        v = 30 * u**2 * (1 - u)**2
        a = 60 * u * (1 - u) * (1 - 2 * u)
        return (self.start + self.delta * s, self.delta * v / self.duration,
                self.delta * a / self.duration**2)


def feedforward(q, dq, ddq, c):
    s = math.tanh(dq / c.friction_velocity)
    raw = (c.inertia * ddq + c.viscous * dq + c.coulomb * s + c.asymmetric * s * s
           + c.gravity_amplitude * math.sin(q + c.gravity_phase) + c.load_torque)
    return max(-c.feedforward_limit, min(c.feedforward_limit, raw))


class IntegralTrim:
    """Slow optional error integration; only advances on fresh feedback.

    The motor still runs its internal PD. This adds a bounded integral term to
    the effort field, never a second copy of host PD. No learning persists.
    """
    def __init__(self, config):
        self.c, self.value, self.last_received = config, 0.0, None
        self.freeze_reason = "disabled" if not config.integral_gain else None

    def update(self, q, dq, model_ff, state):
        c = self.c
        combined = max(-c.feedforward_limit, min(c.feedforward_limit, model_ff + self.value))
        if not c.integral_gain:
            return combined
        if self.last_received is None:
            self.last_received = state.received
            return combined
        dt = state.received - self.last_received
        if dt <= 0:
            return combined
        self.last_received = state.received
        self.freeze_reason = None
        if dt > c.feedback_timeout or state.status != 1:
            self.freeze_reason = "stale_or_disabled"
            return combined
        if abs(state.dq) >= c.integral_velocity_limit:
            self.freeze_reason = "moving_fast"
            return combined
        error = q - state.q
        if abs(error) <= c.integral_deadband:
            self.freeze_reason = "deadband"
            return combined
        increment = max(-c.integral_rate_limit * dt,
                        min(c.integral_rate_limit * dt, c.integral_gain * error * dt))
        candidate = max(-c.integral_limit, min(c.integral_limit, self.value + increment))
        increment = candidate - self.value
        raw = model_ff + candidate
        saturated = max(-c.feedforward_limit, min(c.feedforward_limit, raw))
        pd = c.kp * error + c.kd * (dq - state.dq)
        # Freeze windup into either rail; an increment that unwinds is allowed.
        if (raw > c.feedforward_limit and increment > 0) or (raw < -c.feedforward_limit and increment < 0):
            self.freeze_reason = "effort_saturation"
            return combined
        estimated = saturated + pd
        if (estimated > c.estimated_torque_limit and increment > 0
                or estimated < -c.estimated_torque_limit and increment < 0):
            self.freeze_reason = "estimated_torque_budget"
            return combined
        self.value = candidate
        return saturated


class SettlingWindow:
    """Position-span speed for low-speed arrival; instantaneous protection is separate."""
    def __init__(self, config):
        self.c, self.samples, self.speed = config, deque(maxlen=4096), None

    def observe(self, state):
        if not self.c.settle_window:
            self.speed = abs(state.dq)
            return self.speed <= self.c.velocity_tolerance
        if self.samples and state.received <= self.samples[-1][0]:
            return False
        self.samples.append((state.received, state.q))
        cutoff = state.received - self.c.settle_window
        while len(self.samples) > 2 and self.samples[1][0] <= cutoff:
            self.samples.popleft()
        span = state.received - self.samples[0][0]
        if span + 1e-9 < self.c.settle_window:
            self.speed = None
            return False
        positions = [q for _, q in self.samples]
        self.speed = (max(positions) - min(positions)) / span
        return self.speed <= self.c.velocity_tolerance


class SafetyError(RuntimeError):
    pass


def check_state(state, start, c, enabled=False):
    expected = 1 if enabled else 0
    if state.status != expected:
        raise SafetyError(f"motor status 0x{state.status:X}, expected 0x{expected:X}")
    if max(state.mos_temp, state.coil_temp) >= c.temperature_limit:
        raise SafetyError("temperature limit")
    if abs(state.q - start) >= c.travel_limit:
        raise SafetyError("relative travel limit")
    if abs(state.dq) >= c.actual_velocity_limit:
        raise SafetyError(f"actual velocity limit: dq={state.dq:.6f} rad/s, "
                          f"limit=+/-{c.actual_velocity_limit:.6f} rad/s")
    if abs(state.effort) >= c.estimated_torque_limit:
        raise SafetyError("reported torque limit")


def check_command(q, dq, ff, state, c):
    estimated = ff + c.kp * (q - state.q) + c.kd * (dq - state.dq)
    if abs(estimated) > c.estimated_torque_limit:
        raise SafetyError(f"estimated torque {estimated:.4f} Nm exceeds monitor budget")
    return estimated
