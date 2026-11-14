"""Single-motor lifecycle and bounded motion. No flash save or zero-setting."""
from dataclasses import asdict
from collections import deque
import time

from control import (IntegralTrim, Quintic, SafetyError, SettlingWindow,
                     check_command, check_state, feedforward)
from protocol import REGISTERS, feedback, command, register_request, register_reply


class Motor:
    def __init__(self, transport, config, clock=time.monotonic, sleep=time.sleep):
        self.bus, self.c = transport, config
        self.clock, self.sleep = clock, sleep
        self.state = None
        self.phase = "idle"
        self.last_command = None
        self.last_feedback = None
        self.report = None
        self.feedback_history = deque(maxlen=64)

    def _frame(self, timeout=0):
        frame = self.bus.receive(timeout)
        if frame is None or frame.can_id != self.c.feedback_id:
            return None
        return frame

    def _state(self, frame):
        try:
            state = feedback(frame.data, self.c.motor_id, frame.received)
        except ValueError:
            return None
        self.state = state
        self.last_feedback = {"can_id": frame.can_id, "data_hex": frame.data.hex(),
                              "device_timestamp_raw": frame.device_timestamp_raw,
                              "state": asdict(state), "phase": self.phase}
        if self.phase != "disable":
            self.feedback_history.append(self.last_feedback)
        if self.report is not None and self.phase in ("enable", "trajectory", "settle_hold"):
            peaks = self.report.setdefault("peaks", {})
            for key, value in (("abs_velocity_rad_s", abs(state.dq)),
                               ("abs_reported_torque_Nm", abs(state.effort))):
                peaks[key] = max(peaks.get(key, 0.0), value)
        return state

    def _command(self, q, dq, ff):
        data = command(q, dq, self.c.kp, self.c.kd, ff)
        self.bus.send(self.c.motor_id, data)
        self.last_command = {"q": q, "dq": dq, "kp": self.c.kp, "kd": self.c.kd,
                             "effort": ff, "data_hex": data.hex(), "sent": self.clock()}

    def drain(self):
        for _ in range(4096):
            frame = self.bus.receive(0)
            if frame is None:
                return
        raise SafetyError("unbounded receive backlog")

    def request_state(self):
        self.bus.send(0x7FF, bytes((self.c.motor_id, 0, 0xCC, 0, 0, 0, 0, 0)))

    def read_register(self, name, timeout=0.6):
        rid = REGISTERS[name]
        self.drain()
        sent = self.clock()
        self.bus.send(0x7FF, register_request(self.c.motor_id, rid))
        end = sent + timeout
        while self.clock() < end:
            frame = self._frame(min(0.02, end - self.clock()))
            if frame is not None and frame.received >= sent:
                value = register_reply(frame.data, self.c.motor_id, rid)
                if value is not None:
                    return value
        raise SafetyError(f"register {name} read timeout")

    def snapshot(self, timeout=0.6):
        self.drain()
        sent = self.clock()
        self.request_state()
        end = sent + timeout
        while self.clock() < end:
            frame = self._frame(min(0.02, end - self.clock()))
            if frame is not None and frame.received >= sent:
                state = self._state(frame)
                if state:
                    return state
        raise SafetyError("motor state request timeout")

    def disable(self, timeout=0.7):
        # Fresh response required; sending FD is not proof of motor disable.
        # Retrying continues even if draining or a preceding send failed.
        try:
            self.drain()
        except (OSError, SafetyError):
            pass
        begin = self.clock()
        end, next_send = begin + timeout, begin
        while self.clock() < end:
            if self.clock() >= next_send:
                try:
                    self.bus.send(self.c.motor_id, bytes([255] * 7 + [0xFD]))
                    self.request_state()
                except OSError:
                    pass
                next_send = self.clock() + 0.02
            try:
                frame = self._frame(min(0.01, max(0, end - self.clock())))
            except OSError:
                self.sleep(0.005)
                continue
            if frame is not None and frame.received >= begin:
                state = self._state(frame)
                if state and state.status == 0:
                    return True
        return False

    def probe(self):
        # Parameter queries do not enable, disable, clear faults or write values.
        return {"registers": {name: self.read_register(name) for name in REGISTERS},
                "state": asdict(self.snapshot())}

    def _stationary_window(self, initial):
        monitor = SettlingWindow(self.c)
        monitor.observe(initial)
        previous_received = initial.received
        deadline = self.clock() + max(0.6, 2 * self.c.settle_window + self.c.feedback_timeout)
        next_request = self.clock()
        while self.clock() < deadline:
            if self.clock() >= next_request:
                self.request_state()  # Only query disabled motor; no enabling/control.
                next_request = self.clock() + (0.01 if self.c.integral_gain else 0.05)
            frame = self._frame(min(0.01, max(0, deadline - self.clock()),
                                    max(0, next_request - self.clock())))
            if frame is None:
                continue
            state = self._state(frame)
            if state:
                check_state(state, initial.q, self.c)
                gap = state.received - previous_received
                previous_received = state.received
                if self.report is not None:
                    self.report['preflight_max_feedback_gap_s'] = max(
                        self.report.get('preflight_max_feedback_gap_s', 0), gap)
                if self.c.integral_gain and gap > self.c.integral_feedback_gap_limit + 1e-6:
                    raise SafetyError(
                        f"integral preflight feedback gap {gap:.6f} s exceeds "
                        f"{self.c.integral_feedback_gap_limit:.6f} s; motor enable withheld")
                if monitor.observe(state):
                    return state
        raise SafetyError("motor is moving before enable or stationary window unavailable")

    def prepare(self):
        if not self.disable():
            raise SafetyError("cannot confirm initial disabled state")
        actual = {name: self.read_register(name) for name in REGISTERS}
        expected = {"ESC_ID": self.c.motor_id, "MST_ID": self.c.feedback_id,
                    "CTRL_MODE": 1, "PMAX": 12.5, "VMAX": 30.0, "TMAX": 10.0}
        for name, value in expected.items():
            if abs(actual[name] - value) > 1e-5 or actual[name] != actual[name]:
                raise SafetyError(f"{name}={actual[name]}, required {value}; correct configuration first")
        if actual["TIMEOUT"] != 2000:
            self.bus.send(0x7FF, register_request(self.c.motor_id, REGISTERS["TIMEOUT"], 2000))
            self.sleep(0.03)
            if self.read_register("TIMEOUT") != 2000:
                raise SafetyError("volatile TIMEOUT=2000 readback failed")
        state = self.snapshot()
        check_state(state, state.q, self.c)
        if self.c.settle_window:
            state = self._stationary_window(state)
        elif abs(state.dq) > self.c.velocity_tolerance:
            raise SafetyError("motor is moving before enable")
        return state

    def _enable_at(self, start):
        self.drain()
        sent = self.clock()
        self.bus.send(self.c.motor_id, bytes([255] * 7 + [0xFC]))
        deadline = sent + self.c.feedback_timeout
        next_send = sent
        while self.clock() < deadline:
            if self.clock() >= next_send:
                # First command is at measured position, zero reference speed/FF.
                self._command(start, 0, 0)
                next_send = self.clock() + 1 / self.c.hz
            frame = self._frame(min(1 / self.c.hz, max(0, deadline - self.clock())))
            if frame is not None and frame.received >= sent:
                state = self._state(frame)
                if state:
                    if state.status not in (0, 1):
                        raise SafetyError(f"enable fault 0x{state.status:X}")
                    if state.status == 1:
                        check_state(state, start, self.c, enabled=True)
                        return
        raise SafetyError("enable confirmation timeout")

    def move(self, delta, duration=0, log=None):
        self.c.validate()
        # Reject invalid targets before any bus interaction.
        Quintic(0, delta, self.c, duration)
        self.feedback_history.clear()
        self.last_command = self.last_feedback = None
        self.report = {"config": asdict(self.c), "delta_rad": delta,
                       "started": self.clock(), "outcome": "running"}
        trim = IntegralTrim(self.c)
        settling = SettlingWindow(self.c)
        try:
            self.phase = "prepare"
            initial = self.prepare()
            trajectory = Quintic(initial.q, delta, self.c, duration)
            self.report.update({"initial_state": asdict(initial), "target": initial.q + delta,
                                "trajectory_duration": trajectory.duration})
            self.phase = "enable"
            self._enable_at(initial.q)
            begin = self.clock()
            self.report["trajectory_started"] = begin
            next_tick, last_tick = begin, begin
            settled_since, last_sample = None, None
            result = None
            while True:
                now = self.clock()
                if now - last_tick > self.c.scheduling_timeout:
                    raise SafetyError("control scheduling gap")
                last_tick = now
                elapsed = now - begin
                self.phase = "trajectory" if elapsed < trajectory.duration else "settle_hold"
                # Check every received sample, including intermediate frames in a batch.
                for _ in range(512):
                    frame = self._frame(0)
                    if frame is None:
                        break
                    state = self._state(frame)
                    if state:
                        check_state(state, initial.q, self.c, enabled=True)
                        velocity_settled = settling.observe(state)
                        if (state.received >= begin + trajectory.duration
                                and state.received != last_sample):
                            last_sample = state.received
                            if (abs(initial.q + delta - state.q) <= self.c.position_tolerance
                                    and velocity_settled):
                                if settled_since is None:
                                    settled_since = state.received
                            else:
                                settled_since = None
                else:
                    raise SafetyError("excess receive backlog")
                state = self.state
                age = self.clock() - state.received
                if age < 0 or age > self.c.feedback_timeout:
                    raise SafetyError("motor feedback timeout")
                if self.c.integral_gain and age > self.c.integral_feedback_gap_limit + 1e-6:
                    raise SafetyError("integral control feedback age limit")
                q, dq, ddq = trajectory.sample(elapsed)
                model_ff = feedforward(q, dq, ddq, self.c)
                ff = trim.update(q, dq, model_ff, state)
                estimated = check_command(q, dq, ff, state, self.c)
                self._command(q, dq, ff)
                if log is not None:
                    log.writerow((elapsed, q, dq, ddq, ff, state.q, state.dq,
                                  state.effort, estimated, age, state.mos_temp,
                                  state.coil_temp, state.status, model_ff, trim.value))
                if (settled_since is not None
                        and state.received - settled_since >= self.c.settle_time + self.c.hold_time):
                    result = {"duration": trajectory.duration, "elapsed": elapsed,
                              "target": initial.q + delta, "final_state": asdict(state),
                              "error": initial.q + delta - state.q}
                    break
                if elapsed > trajectory.duration + self.c.settle_timeout + self.c.hold_time:
                    error = initial.q + delta - state.q
                    raise SafetyError(f"arrival/hold timeout: position_error={error:.6f} rad, "
                                      f"tolerance={self.c.position_tolerance:.6f} rad, "
                                      f"raw_velocity={state.dq:.6f} rad/s")
                next_tick += 1 / self.c.hz
                # Do not burst replay missed samples after scheduler delays.
                if next_tick < self.clock():
                    next_tick = self.clock() + 1 / self.c.hz
                self.sleep(max(0, next_tick - self.clock()))
            self.report["outcome"] = "completed"
            return result
        except BaseException as error:
            # Capture the rejected sample before disable feedback overwrites state.
            # This report is held in memory; disk writes happen after the stop.
            self.report.update({"outcome": "failed", "error": str(error) or type(error).__name__,
                                "failure_phase": self.phase, "failed_at": self.clock(),
                                "failure_feedback": self.last_feedback,
                                "last_command": self.last_command})
            raise
        finally:
            self.report.update({"integral_trim_Nm": trim.value,
                                "integral_freeze_reason": trim.freeze_reason,
                                "settling_speed_rad_s": settling.speed})
            self.report["feedback_history"] = list(self.feedback_history)
            self.phase = "disable"
            confirmed = self.disable()
            self.report.update({"disabled_confirmed": confirmed,
                                "disabled_state": asdict(self.state) if confirmed else None,
                                "finished": self.clock()})
            if not confirmed:
                self.report["outcome"] = "failed"
                raise SafetyError("未确认电机失能：已重复发送停止帧；检查供电/总线并使用硬件急停")
