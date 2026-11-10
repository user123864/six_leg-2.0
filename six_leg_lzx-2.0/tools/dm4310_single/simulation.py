"""Deterministic toy plant for offline integration tests, not hardware validation."""
import math
import struct

from protocol import quantize, dequantize, INTEGER_REGISTERS
from transport import Frame


class SimulatedBus:
    def __init__(self, config, period=0.02, breakaway=None):
        self.c, self.now, self.period = config, 0.0, period
        self.next_feedback = period
        self.q, self.dq, self.effort = 1.766041, 0.0, 0.0
        self.enabled = False
        self.breakaway = breakaway  # Optional synthetic (+/-) static friction stress case.
        self.target = (self.q, 0, 0, 0, 0)
        self.queue = []
        self.sent = []
        self.last_command = 0.0
        self.regs = {7: config.feedback_id, 8: config.motor_id, 9: 0, 10: 1,
                     21: 12.5, 22: 30.0, 23: 10.0,
                     13: 0, 14: int.from_bytes(b'5017', 'little'), 35: 4, 36: ord('4')}

    def clock(self):
        return self.now

    def sleep(self, duration):
        end = self.now + max(0, duration)
        while self.now < end:
            # Smooth low-speed friction is stiff near zero. Substep below its
            # inertia/friction slope time constant instead of inducing fake chatter.
            dt = min(0.00002, end - self.now)
            if self.regs[9] and self.now - self.last_command > self.regs[9] * 0.00005:
                self.enabled = False
            q, v, kp, kd, ff = self.target
            self.effort = max(-10, min(10, ff + kp * (q - self.q) + kd * (v - self.dq))) if self.enabled else 0
            s = math.tanh(self.dq / self.c.friction_velocity)
            friction = self.c.viscous * self.dq + self.c.coulomb * s + self.c.asymmetric * s * s
            gravity = self.c.gravity_amplitude * math.sin(self.q + self.c.gravity_phase)
            acceleration = (self.effort - friction - gravity - self.c.load_torque) / max(self.c.inertia, 0.001)
            drive = self.effort - gravity - self.c.load_torque
            if (self.breakaway and abs(self.dq) < 1e-4
                    and -self.breakaway[1] <= drive <= self.breakaway[0]):
                self.dq, acceleration = 0.0, 0.0
            self.dq += acceleration * dt
            self.q += self.dq * dt
            self.now += dt
            if self.now + 1e-12 >= self.next_feedback:
                self.emit_state()
                self.next_feedback += self.period

    def emit_state(self):
        p = quantize(self.q, -12.5, 12.5, 16)
        v = quantize(self.dq, -30, 30, 12)
        t = quantize(self.effort, -10, 10, 12)
        data = bytes(((int(self.enabled) << 4) | self.c.motor_id, p >> 8, p & 255,
                      v >> 4, ((v & 15) << 4) | (t >> 8), t & 255, 26, 24))
        self.queue.append(Frame(self.c.feedback_id, data, self.now))

    def send(self, can_id, data):
        self.sent.append((can_id, data))
        if can_id == 0x7FF:
            motor_id, operation, rid = struct.unpack("<HBB", data[:4])
            if motor_id != self.c.motor_id:
                return
            if operation == 0xCC:
                self.emit_state()
            elif operation in (0x33, 0x55) and rid in self.regs:
                if operation == 0x55:
                    self.regs[rid] = struct.unpack("<I", data[4:])[0]
                payload = struct.pack("<I" if rid in INTEGER_REGISTERS else "<f", self.regs[rid])
                self.queue.append(Frame(self.c.feedback_id, data[:4] + payload, self.now))
        elif can_id == self.c.motor_id:
            self.last_command = self.now
            if data == bytes([255] * 7 + [0xFC]):
                self.enabled = True
                self.emit_state()
            elif data == bytes([255] * 7 + [0xFD]):
                self.enabled = False
                self.effort = 0
                self.emit_state()
            else:
                self.target = (dequantize((data[0] << 8) | data[1], -12.5, 12.5, 16),
                               dequantize((data[2] << 4) | (data[3] >> 4), -30, 30, 12),
                               dequantize(((data[3] & 15) << 8) | data[4], 0, 500, 12),
                               dequantize((data[5] << 4) | (data[6] >> 4), 0, 5, 12),
                               dequantize(((data[6] & 15) << 8) | data[7], -10, 10, 12))

    def receive(self, timeout=0):
        if not self.queue and timeout:
            self.sleep(timeout)
        return self.queue.pop(0) if self.queue else None

    def close(self):
        pass
