#!/usr/bin/env python3
"""Explicit small-motion acceptance test; never changes gains/limits to rescue failure."""
import argparse
from dataclasses import asdict
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import time
import urllib.error
import urllib.request

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from dm4310 import DM4310
from protocol import feedback
from transport import USB2CANFD, DEFAULT_SDK
from ui_server import MotorController


class AuditBus:
    def __init__(self, sdk, canfd=False):
        self.bus = USB2CANFD(sdk,canfd=canfd)
        self.canfd = canfd
        self.stage = 'setup'
        self.sent, self.received = [], []
        self.closed = False

    def send(self, can_id, data):
        begin = time.monotonic()
        self.bus.send(can_id, data)
        self.sent.append({'stage': self.stage, 'begin': begin, 'end': time.monotonic(),
                          'can_id': can_id, 'data_hex': data.hex()})

    def receive(self, timeout=0):
        frame = self.bus.receive(timeout)
        if frame:
            row = {'stage': self.stage, 'received': frame.received,
                   'processed': time.monotonic(), 'device_timestamp_raw': frame.device_timestamp_raw,
                   'can_id': frame.can_id, 'data_hex': frame.data.hex(),
                   'is_fd':frame.is_fd, 'brs':frame.brs}
            try:
                row['state'] = asdict(feedback(frame.data, 1, frame.received))
            except ValueError:
                pass
            self.received.append(row)
        return frame

    def close(self):
        if not self.closed:
            self.closed = True
            self.bus.close()


def check_ui_idle():
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open('http://127.0.0.1:8765/api/state', timeout=2) as response:
            state = json.load(response)
    except urllib.error.URLError:
        return
    if state['phase'] != 'disconnected':
        raise RuntimeError('请先在界面断开电机；不得与另一控制器并发占用适配器')


def wait_for_stop(controller, heartbeat=True, timeout=12):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        if heartbeat:
            controller.heartbeat()
        state = controller.snapshot()
        if state['phase'] in ('disabled', 'fault'):
            return state
        time.sleep(.01)
    controller.submit('stop')
    raise TimeoutError('测试未按预期停止，已请求失能')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--motion', action='store_true', help='明确允许固定空载的小幅实机测试')
    parser.add_argument('--pairs', type=int, choices=(1, 2, 3), default=3)
    parser.add_argument('--sdk', type=Path, default=DEFAULT_SDK)
    parser.add_argument('--canfd',action='store_true')
    args = parser.parse_args()
    if not args.motion:
        parser.error('需要 --motion；此工具会使能电机并执行小幅运动')
    check_ui_idle()
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    report_path = HERE/'logs'/f'environment_baseline_{stamp}.json'
    started, cpu_started = time.monotonic(), os.times()
    report = {'sdk_path':str(args.sdk.resolve()),'settings': {'delta_rad': .03, 'duration_s': 3, 'kp': 50, 'kd': 1.5,
                           'position_tolerance_rad': .005, 'velocity_limit_rad_s': 1,
                           'torque_limit_Nm': .6, 'pairs': args.pairs}, 'trials': []}
    bus = controller = None
    try:
        bus = AuditBus(args.sdk,args.canfd)
        api = DM4310(bus)
        initial = api.get_state()
        if initial.status != 0:
            raise RuntimeError('测试开始需要失能状态')
        timeout = api.read_register('TIMEOUT')
        if timeout != 2000:
            raise RuntimeError(f'TIMEOUT={timeout}，需先通过原界面配置并确认 100 ms RAM 通信保护')
        report['initial_state'] = asdict(initial)
        bus.stage = 'watchdog_neutral'
        try:
            api.enable()
            # Intentionally stop MIT transmission at zero gains/zero feedforward.
            last_mit = max(row['end'] for row in bus.sent if row['can_id']==1
                           and row['data_hex'] != 'fffffffffffffffc')
            time.sleep(.25)
            observed = api.get_state()
            report['watchdog'] = {'last_neutral_mit': last_mit, 'observed_state': asdict(observed),
                                  'observation_elapsed_s': observed.received-last_mit,
                                  'communication_fault_observed': observed.status==13,
                                  'note': 'This brackets a stopped-command test; it does not measure exact timeout latency.'}
            if observed.status != 13:
                raise RuntimeError('停止 MIT 发送后未观测到预期通信超时故障 0xD')
            # Clear only the deliberately induced, verified communication fault.
            # This sends FB/FD, never FC, and requires fresh status 0 afterwards.
            report['watchdog_recovery_state'] = asdict(api.clear_error(expected_status=13))
        finally:
            pending_error = sys.exc_info()[0] is not None
            try:
                report['watchdog_cleanup_state'] = asdict(api.disable())
            except Exception as cleanup_error:
                report['watchdog_cleanup_error'] = repr(cleanup_error)
                if not pending_error:
                    raise
        controller = MotorController(lambda: bus, log_path=HERE/'logs'/f'environment_controller_{stamp}.jsonl')
        controller.submit('connect')
        # Stop pathways use neutral commands, without additional deliberate travel.
        for name, heartbeats in [('manual_stop_neutral', True), ('heartbeat_loss_neutral', False)]:
            bus.stage = name
            controller.heartbeat()
            controller.submit('jog', dict(speed=0,seconds=3,direction=1,kp=0,kd=0,torque=0))
            if heartbeats:
                time.sleep(.2)
                sent = time.monotonic()
                state = controller.submit('stop')
                report[name] = {'stop_call_elapsed_s':time.monotonic()-sent,'run':state['last_run']}
            else:
                state = wait_for_stop(controller, heartbeat=False, timeout=4)
                report[name] = {'run':state['last_run']}
            if not state['disabled_confirmed'] or state['phase'] != 'disabled':
                raise RuntimeError(f'{name} 未确认失能')
            if not heartbeats and '心跳中断' not in state['last_run']['reason']:
                raise RuntimeError('未验证到心跳中断停止分支')
            print(json.dumps({'stage':name,'disabled_confirmed':True},ensure_ascii=False),flush=True)
        for index in range(args.pairs*2):
            direction = 1 if index%2==0 else -1
            bus.stage = f'trajectory_{index+1}_{"positive" if direction>0 else "negative"}'
            controller.heartbeat()
            controller.submit('trajectory',dict(target=.03*direction,duration=3,kp=50,kd=1.5))
            state = wait_for_stop(controller)
            run = dict(state['last_run'])
            run['direction'] = direction
            run['stage'] = bus.stage
            report['trials'].append(run)
            report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print(json.dumps({'stage':bus.stage,'passed':run['tracking']['passed'],
                              'terminal_error':run['tracking']['terminal_error_before_disable'],
                              'velocity_peak':run['max_abs_velocity'], 'disabled_confirmed':state['disabled_confirmed']},ensure_ascii=False),flush=True)
            if not run['tracking']['passed'] or not state['disabled_confirmed']:
                raise RuntimeError('该次基线测试未通过，停止后续运动，不自动调参')
            time.sleep(.4)
        report['final_state'] = controller.snapshot()['motor']
        report['stale_feedback_discarded'] = controller.motor.stale_feedback_count
        report['completed'] = True
    except BaseException as error:
        report['error'] = repr(error)
        raise
    finally:
        if controller:
            controller.close()
            report['shutdown_state'] = controller.snapshot()
        elif bus:
            bus.close()
        if bus:
            report['sent'], report['received'] = bus.sent, bus.received
            report['transport_closed'] = bus.closed
        cpu_ended = os.times()
        report['process_cpu_seconds'] = cpu_ended.user+cpu_ended.system-cpu_started.user-cpu_started.system
        report['wall_seconds'] = time.monotonic()-started
        report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print('REPORT',report_path,flush=True)


if __name__ == '__main__':
    main()
