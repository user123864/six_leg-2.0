#!/usr/bin/env python3
"""Minimal DM4310 protocol API and CLI. Depends only on protocol.py/transport.py."""
import argparse
from dataclasses import asdict
import json
import math
import signal
import sys
import time

from protocol import REGISTERS, command, feedback, register_request, register_reply
from transport import DEFAULT_SDK, SocketCAN, USB2CANFD


class DM4310:
    def __init__(self, bus, motor_id=1, feedback_id=6, clock=time.monotonic, sleep=time.sleep):
        if not 1 <= motor_id <= 15 or not 1 <= feedback_id < 0x7FF:
            raise ValueError('invalid motor/feedback ID')
        self.bus, self.motor_id, self.feedback_id = bus, motor_id, feedback_id
        self.clock, self.state, self.stopping = clock, None, False
        self.sleep = sleep
        self.last_device_timestamp_raw = None
        self.stale_feedback_count = 0

    def send_mit(self, position=0, velocity=0, kp=0, kd=0, torque=0):
        """Encode and send exactly these five values; no extra control terms."""
        self.bus.send(self.motor_id, command(position, velocity, kp, kd, torque))

    def receive(self, timeout=0):
        frame = self.bus.receive(timeout)
        if frame is None or frame.can_id != self.feedback_id:
            return None
        try:
            decoded = feedback(frame.data, self.motor_id, frame.received)
            raw = frame.device_timestamp_raw
            if raw is not None:
                previous = self.last_device_timestamp_raw
                if previous is not None and raw <= previous:
                    # SDK async USB transfers can deliver an older DISABLED
                    # state after ENABLED. Compare order only: no timestamp
                    # units, offset or latency are assumed. Never hide faults.
                    if decoded.status in (0, 1):
                        self.stale_feedback_count += 1
                        return None
                self.last_device_timestamp_raw = raw if previous is None else max(raw, previous)
            self.state = decoded
            return self.state
        except ValueError:
            return None

    def _drain(self):
        for _ in range(4096):
            if self.bus.receive(0) is None:
                return
        raise OSError('receive backlog')

    def request_state(self):
        self.bus.send(0x7FF, bytes((self.motor_id, 0, 0xCC, 0, 0, 0, 0, 0)))

    def get_state(self, timeout=0.6):
        self._drain()
        sent = self.clock()
        self.request_state()
        while self.clock() < sent + timeout:
            state = self.receive(min(.01, max(0, sent + timeout - self.clock())))
            if state is not None and state.received >= sent:
                return state
        raise TimeoutError('state response timeout')

    def read_register(self, name, timeout=0.6):
        rid = REGISTERS[name]
        self._drain()
        sent = self.clock()
        self.bus.send(0x7FF, register_request(self.motor_id, rid))
        while self.clock() < sent + timeout:
            frame = self.bus.receive(min(.01, max(0, sent + timeout - self.clock())))
            if frame is not None and frame.can_id == self.feedback_id and frame.received >= sent:
                value = register_reply(frame.data, self.motor_id, rid)
                if value is not None:
                    return value
        raise TimeoutError(f'{name} response timeout')

    def set_timeout(self, ticks):
        """Explicit volatile TIMEOUT write; one tick = 50 microseconds."""
        if type(ticks) is not int or not 0 <= ticks <= 0xFFFFFFFF:
            raise ValueError('TIMEOUT must be a uint32')
        self.bus.send(0x7FF, register_request(self.motor_id, REGISTERS['TIMEOUT'], ticks))
        actual = self.read_register('TIMEOUT')
        if actual != ticks:
            raise OSError(f'TIMEOUT readback {actual}, expected {ticks}')
        return actual

    def enable(self, timeout=0.6):
        """Enable with neutral MIT setpoints; caller then supplies its own commands."""
        self._drain()
        self.send_mit()  # Clear a previous MIT setpoint while still disabled.
        sent = self.clock()
        self.bus.send(self.motor_id, bytes([255] * 7 + [0xFC]))
        next_send = sent
        while self.clock() < sent + timeout:
            if self.clock() >= next_send:
                self.send_mit()
                next_send = self.clock() + .005
            state = self.receive(min(.005, max(0, sent + timeout - self.clock())))
            if state is not None and state.received >= sent:
                if state.status == 1:
                    return state
                if state.status != 0:
                    raise OSError(f'motor fault 0x{state.status:X}')
        raise TimeoutError('enable confirmation timeout')

    def disable(self, timeout=0.7):
        self.stopping = True
        try:
            try:
                self._drain()
            except (OSError, KeyboardInterrupt):
                pass
            sent = self.clock()
            next_send = sent
            while self.clock() < sent + timeout:
                if self.clock() >= next_send:
                    try:
                        self.bus.send(self.motor_id, bytes([255] * 7 + [0xFD]))
                        self.request_state()
                    except OSError:
                        pass
                    next_send = self.clock() + .02
                try:
                    state = self.receive(min(.01, max(0, sent + timeout - self.clock())))
                except (OSError, KeyboardInterrupt):
                    self.sleep(.005)
                    continue
                if state is not None and state.received >= sent and state.status == 0:
                    return state
            raise TimeoutError('未收到失能确认；检查总线并使用硬件停机手段')
        finally:
            self.stopping = False

    def run_mit(self, position=0, velocity=0, kp=0, kd=0, torque=0, seconds=1, hz=200):
        """Send one constant MIT setpoint for a finite time; always disable on exit.

        No arrival criterion, feedforward model, integral or trajectory planning.
        Successful return means protocol exchange and disable confirmation only.
        """
        payload = command(position, velocity, kp, kd, torque)
        if not all(math.isfinite(x) and x > 0 for x in (seconds, hz)):
            raise ValueError('seconds and hz must be positive finite numbers')
        count = 0
        try:
            enabled = self.enable()
            begin = self.clock()
            next_send = begin
            while self.clock() < begin + seconds:
                now = self.clock()
                if now >= next_send:
                    self.bus.send(self.motor_id, payload)
                    count += 1
                    next_send = now + 1 / hz
                state = self.receive(min(.005, max(0, next_send - self.clock()),
                                         max(0, begin + seconds - self.clock())))
                if state is not None and state.status != 1:
                    raise OSError(f'motor status changed to 0x{state.status:X}')
            result = {'command_id': self.motor_id, 'data_hex': payload.hex(),
                      'sent_commands': count, 'enabled_state': asdict(enabled),
                      'last_active_state': asdict(self.state), 'seconds': seconds}
        finally:
            stopped = self.disable()
        result.update(disabled_confirmed=True, disabled_state=asdict(stopped))
        return result

    def clear_error(self, expected_status=None):
        """Explicit FB fault reset, followed by FD and fresh status-0 confirmation.

        Never called automatically by enable/disable. Never sends FC or retains
        a previous nonzero setpoint. An enabled motor must be stopped first.
        """
        before = self.get_state()
        if expected_status is not None and before.status != expected_status:
            raise ValueError(f'fault changed: expected 0x{expected_status:X}, got 0x{before.status:X}')
        if before.status == 0:
            return before
        if before.status not in range(8, 15):
            raise ValueError(f'clear-error requires a faulted motor, got 0x{before.status:X}; stop first')
        try:
            self.send_mit()
            self.bus.send(self.motor_id, bytes([255]*7+[0xFD]))
            self.bus.send(self.motor_id, bytes([255]*7+[0xFB]))
        finally:
            stopped = self.disable()
        return stopped


def number(s):
    value = float(s)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError('value must be finite')
    return value


def parser():
    p = argparse.ArgumentParser(description='DM4310 最小协议工具（不含定位控制算法）')
    p.add_argument('--backend', choices=('usb', 'socketcan'), default='usb')
    p.add_argument('--interface', default='can0')
    p.add_argument('--sdk', default=DEFAULT_SDK)
    p.add_argument('--device-index', type=int)
    p.add_argument('--canfd', action='store_true', help='USB CAN FD 1M/5M；要求两端已配置，不自动改速率')
    p.add_argument('--id', type=lambda s: int(s, 0), default=1)
    p.add_argument('--feedback-id', type=lambda s: int(s, 0), default=6)
    sub = p.add_subparsers(dest='action', required=True)
    sub.add_parser('state', help='只读状态')
    sub.add_parser('params', help='只读通信参数')
    read = sub.add_parser('read', help='读取一个寄存器')
    read.add_argument('name', choices=REGISTERS)
    timeout = sub.add_parser('timeout', help='显式设置易失 TIMEOUT，不保存 Flash')
    timeout.add_argument('ticks', type=lambda s: int(s, 0))
    sub.add_parser('disable', help='失能并等待确认')
    sub.add_parser('clear-error', help='显式清除故障并确认失能；不使能、不设零')
    enable = sub.add_parser('enable', help='零增益/零力矩指令的短时使能测试，结束失能')
    enable.add_argument('--seconds', type=number, default=1)
    for action in ('pack', 'mit'):
        s = sub.add_parser(action, help='离线编码' if action == 'pack' else '直接透传 MIT 指令，结束失能')
        s.add_argument('--position', type=number)
        if action == 'mit':
            s.add_argument('--delta', type=number, help='相对当前实测位置的恒定目标 rad')
            s.add_argument('--seconds', type=number, default=1)
            s.add_argument('--hz', type=number, default=200)
        s.add_argument('--velocity', type=number, default=0)
        s.add_argument('--kp', type=number, default=0)
        s.add_argument('--kd', type=number, default=0)
        s.add_argument('--torque', type=number, default=0)
    return p


def main(argv=None):
    args = parser().parse_args(argv)
    bus = motor = None
    handlers = {}
    def interrupt(signum, frame):
        if motor is None or not motor.stopping:
            raise KeyboardInterrupt
    try:
        if args.canfd and args.backend != 'usb':
            raise ValueError('此工具 --canfd 当前用于 USB SDK 后端')
        if not 1 <= args.id <= 15 or not 1 <= args.feedback_id < 0x7FF:
            raise ValueError('invalid motor/feedback ID')
        if args.action == 'pack':
            data = command(args.position or 0, args.velocity, args.kp, args.kd, args.torque)
            print(json.dumps({'command_id': args.id, 'data_hex': data.hex()}, indent=2))
            return 0
        if args.action == 'mit':
            if args.position is not None and args.delta is not None:
                raise ValueError('choose --position or --delta')
            if args.kp > 0 and args.position is None and args.delta is None:
                raise ValueError('Kp > 0 requires an explicit --position or --delta')
            command(args.position or 0, args.velocity, args.kp, args.kd, args.torque)
        for sig in (signal.SIGINT, signal.SIGTERM):
            handlers[sig] = signal.signal(sig, interrupt)
        usb_options = {'canfd': True} if args.canfd else {}
        bus = (USB2CANFD(args.sdk, args.device_index, args.feedback_id, **usb_options) if args.backend == 'usb'
               else SocketCAN(args.interface, args.feedback_id))
        motor = DM4310(bus, args.id, args.feedback_id)
        if args.action == 'state':
            result = asdict(motor.get_state())
        elif args.action == 'params':
            result = {name: motor.read_register(name) for name in REGISTERS}
        elif args.action == 'read':
            result = {args.name: motor.read_register(args.name)}
        elif args.action == 'timeout':
            result = {'TIMEOUT': motor.set_timeout(args.ticks)}
        elif args.action == 'disable':
            result = {'disabled_confirmed': True, 'state': asdict(motor.disable())}
        elif args.action == 'clear-error':
            result = {'disabled_confirmed': True, 'state': asdict(motor.clear_error())}
        elif args.action == 'enable':
            result = motor.run_mit(seconds=args.seconds)
        else:
            position = args.position or 0
            if args.delta is not None:
                position = motor.get_state().q + args.delta
            result = motor.run_mit(position, args.velocity, args.kp, args.kd, args.torque,
                                   args.seconds, args.hz)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    except KeyboardInterrupt:
        print('已中断，MIT 发送流程已执行失能退出。', file=sys.stderr)
        return 130
    except (OSError, ValueError, KeyError) as error:
        print(f'错误：{error}', file=sys.stderr)
        return 1
    finally:
        if bus is not None:
            bus.close()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    sys.exit(main())
