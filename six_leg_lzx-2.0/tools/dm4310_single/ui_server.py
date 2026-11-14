#!/usr/bin/env python3
"""Loopback-only motor UI; one worker owns the SDK and all CAN operations."""
import argparse
import errno
from collections import deque
from concurrent.futures import Future
from dataclasses import asdict
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import queue
import secrets
import signal
import sys
import threading
import time
from urllib.parse import urlsplit
from urllib.request import build_opener, ProxyHandler

from dm4310 import DM4310
from protocol import command
from trajectory import QuinticPlan, TrackingRecord, trajectory_settings
from transport import DEFAULT_SDK, Frame, SocketCAN, USB2CANFD

HERE = Path(__file__).resolve().parent


def next_send_deadline(deadline, now, period=.005):
    """Advance the anchored schedule, skipping missed slots without burst replay."""
    return deadline + (math.floor(max(0., now-deadline)/period)+1)*period


class DemoBus:
    """Real-time adapter for the explicit --demo mode; never opens USB."""
    def __init__(self):
        from control import Config
        from simulation import SimulatedBus
        self.bus = SimulatedBus(Config())
        self.base = self.previous = time.monotonic()

    def advance(self):
        now = time.monotonic()
        self.bus.sleep(max(0, now - self.previous))
        self.previous = now

    def send(self, can_id, data):
        self.advance()
        self.bus.send(can_id, data)

    def receive(self, timeout=0):
        self.advance()
        if not self.bus.queue and timeout:
            time.sleep(min(timeout, .005))
            self.advance()
        f = self.bus.receive(0)
        return Frame(f.can_id, f.data, self.base + f.received) if f else None

    def close(self):
        pass


def jog_parameters(data):
    for name in ('speed', 'seconds', 'direction'):
        value = data.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{name} 必须是有限数值')
    if not 0 <= data['speed'] <= 30:
        raise ValueError('MIT 速度指令范围为 0～30 rad/s')
    if not .2 <= data['seconds'] <= 60:
        raise ValueError('单次运行时间范围为 0.2～60 秒')
    if data['direction'] not in (-1, 1):
        raise ValueError('direction 必须是 +1 或 -1')
    return data['direction'] * data['speed'], float(data['seconds'])


def mit_settings(data):
    jog_parameters(data)
    bounds = {'kp': (0., 500., 0.), 'kd': (0., 5., 1.),
              'position': (-12.5, 12.5, 0.), 'torque': (-10., 10., 0.),
              'velocity_limit': (.05, 30., 1.), 'torque_limit': (.01, 10., .6),
              'temperature_limit': (30., 100., 50.)}
    result = {}
    for name, (minimum, maximum, default) in bounds.items():
        value = data.get(name, default)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not minimum <= value <= maximum):
            raise ValueError(f'{name} 范围为 {minimum:g}～{maximum:g}')
        result[name] = float(value)
    mode = data.get('position_mode', 'relative')
    if mode not in ('relative', 'absolute'):
        raise ValueError('位置模式必须是 relative 或 absolute')
    result['position_mode'] = mode
    if data['speed'] > result['velocity_limit']:
        raise ValueError('速度指令超过当前速度保护值，请同步调整「实际速度保护」')
    return result


def prepare_mit(initial_position, velocity, settings):
    if settings is None:
        return dict(position=0., velocity=0., kp=0., kd=0., torque=0.)
    position = settings['position']
    if settings['position_mode'] == 'relative':
        position += initial_position
    # Validate the resolved target before motor enable; never clamp it silently.
    command(position, velocity, settings['kp'], settings['kd'], settings['torque'])
    return dict(position=position, velocity=velocity, kp=settings['kp'],
                kd=settings['kd'], torque=settings['torque'])


class MotorController:
    """The UI requests finite velocity jogs. Stop bypasses the command queue."""
    def __init__(self, factory, demo=False, log_path=None):
        self.factory, self.demo = factory, demo
        self.lock = threading.Lock()
        self.commands = queue.Queue(maxsize=32)
        self.stop_requested = threading.Event()
        self.command_epoch = 0
        self.shutdown_requested = threading.Event()
        self.bus = self.motor = None
        self.velocity, self.deadline, self.last_heartbeat = 0.0, 0.0, 0.0
        self.next_send = self.next_query = 0.0
        self.last_loop = time.monotonic()
        self.active = False
        self.mit = None
        self.tracking = None
        self.next_tracking_ui = 0.
        self.limits = dict(velocity_limit=1., torque_limit=.6, temperature_limit=50.)
        self.state = {'phase': 'disconnected', 'connected': False, 'demo': demo,
                      'motor': None, 'parameters': None, 'error': None,
                      'disabled_confirmed': None, 'target_velocity': 0,
                      'remaining_s': 0, 'last_run': None, 'events': [], 'active_command': None,
                      'ui_version': 3, 'trajectory': None, 'sdk_variant': 'standard'}
        self.events = deque(maxlen=60)
        self.run = None
        self.log_path = log_path
        self.log = None
        if log_path:
            Path(log_path).parent.mkdir(parents=True, exist_ok=True)
            self.log = Path(log_path).open('x', encoding='utf-8', buffering=1)
        self.thread = threading.Thread(target=self._worker, name='dm4310-can', daemon=True)
        self.thread.start()

    def _update(self, **values):
        with self.lock:
            self.state.update(values)

    def _event(self, message, level='info', **detail):
        entry = {'time': datetime.now().strftime('%H:%M:%S'), 'message': message, 'level': level}
        with self.lock:
            self.events.append(entry)
            self.state['events'] = list(self.events)
        self._record('event', **entry, **detail)

    def _record(self, kind, **data):
        if self.log:
            try:
                self.log.write(json.dumps({'kind': kind, 'monotonic': time.monotonic(), **data},
                                          ensure_ascii=False) + '\n')
            except OSError:
                # A disk problem must never prevent the stop path.
                pass

    def snapshot(self):
        with self.lock:
            result = dict(self.state)
            result['events'] = list(self.state['events'])
        now = time.monotonic()
        result['remaining_s'] = max(0, self.deadline - now) if self.active else 0
        result['feedback_age_s'] = max(0, now - result['motor']['received']) if result['motor'] else None
        return result

    def heartbeat(self):
        with self.lock:
            self.last_heartbeat = time.monotonic()

    def submit(self, action, data=None, timeout=4):
        if action not in ('connect', 'disconnect', 'enable', 'jog', 'trajectory', 'stop'):
            raise ValueError('未知操作')
        with self.lock:
            if action in ('stop', 'disconnect'):
                self.command_epoch += 1
                self.stop_requested.set()
            epoch = self.command_epoch
        if action == 'jog':
            mit_settings(data or {})  # Reject invalid requests before queueing hardware work.
        elif action == 'trajectory':
            trajectory_settings(data or {})
        future = Future()
        try:
            self.commands.put_nowait((action, data or {}, future, epoch))
        except queue.Full:
            raise OSError('操作队列已满；停止请求仍优先生效')
        try:
            return future.result(timeout=timeout)
        except TimeoutError:
            if future.done():
                raise
            # Do not let a timed-out request execute a motor start later.
            future.cancel()
            self.stop_requested.set()
            raise TimeoutError('操作超时，已请求停止')

    def _publish_state(self, state, raw=None):
        self._update(motor=asdict(state))
        if self.active and self.run is not None:
            if self.tracking:
                self.tracking.observe(state)
            self.run['max_abs_velocity'] = max(self.run['max_abs_velocity'], abs(state.dq))
            self.run['max_abs_reported_torque'] = max(self.run['max_abs_reported_torque'], abs(state.effort))
            self.run['last_active_position'] = state.q
            self._record('feedback', state=asdict(state), raw=raw)

    def _connect(self):
        if self.motor is not None:
            return
        self._update(phase='connecting', error=None)
        try:
            self.bus = self.factory()
            self.motor = DM4310(self.bus)
            params = {name: self.motor.read_register(name) for name in
                      ('ESC_ID', 'MST_ID', 'CTRL_MODE', 'PMAX', 'VMAX', 'TMAX', 'TIMEOUT', 'CAN_BR')}
            expected = {'ESC_ID': 1, 'MST_ID': 6, 'CTRL_MODE': 1, 'PMAX': 12.5, 'VMAX': 30., 'TMAX': 10.,
                        'CAN_BR': 9 if getattr(self.bus, 'canfd', False) else 4}
            for name, value in expected.items():
                if not math.isfinite(params[name]) or abs(params[name] - value) > 1e-5:
                    raise OSError(f'{name}={params[name]}，界面需要 {value}')
            state = self.motor.get_state()
            if state.status != 0:
                raise OSError(f'电机状态为 0x{state.status:X}；请先停止并失能')
            # Required for a bounded UI session: RAM only, never save to flash.
            if params['TIMEOUT'] != 2000:
                params['TIMEOUT'] = self.motor.set_timeout(2000)
            self._publish_state(state)
            self.heartbeat()
            self.next_query = time.monotonic()
            self._update(phase='disabled', connected=True, parameters=params,
                         disabled_confirmed=True, error=None)
            self._event('已连接，电机失能；通信超时保护 100 ms')
        except BaseException:
            if self.bus is not None:
                self.bus.close()
            self.bus = self.motor = None
            self._update(connected=False, phase='fault')
            raise

    def _finish_tracking(self, stopped, reason):
        if self.tracking is None or self.run is None:
            return
        result = self.tracking.finish(stopped, reason)
        directory = Path(self.log_path).parent if self.log_path else HERE / 'logs'
        path = directory / f'trajectory_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}.csv'
        try:
            directory.mkdir(parents=True, exist_ok=True)
            self.tracking.save_csv(path)
            result['csv'] = str(path) if self.tracking.samples else None
        except OSError as error:
            result['csv_error'] = str(error)
            self._event(f'轨迹已停止，但 CSV 保存失败：{error}', 'error')
        self.run['tracking'] = result
        self._update(trajectory=self.tracking.ui(time.monotonic()-self.tracking.started))
        self.tracking = None

    def _stop(self, reason=None):
        self.active = False
        self.velocity = 0
        self.mit = None
        self._update(target_velocity=0, phase='stopping', active_command=None)
        try:
            if self.motor is None:
                self._update(phase='disconnected')
                return
            stopped = self.motor.disable()
            self._publish_state(stopped)
            if self.run is not None:
                self._finish_tracking(stopped, reason)
                self.run.update(disabled_position=stopped.q,
                                displacement=stopped.q - self.run['initial_position'],
                                finished=time.monotonic(), reason=reason or '用户停止',
                                disabled_confirmed=True)
                self._record('run_result', **self.run)
                self._update(last_run=dict(self.run))
                self.run = None
            self._update(phase='fault' if reason and reason.startswith('异常') else 'disabled',
                         disabled_confirmed=True,
                         error=reason if reason and reason.startswith('异常') else None)
            self._event(f'{reason or "已停止"} · 已确认失能')
        except BaseException as error:
            if self.run is not None:
                self._finish_tracking(None, reason)
                self.run.update(finished=time.monotonic(), reason=reason or str(error),
                                disabled_confirmed=False, disabled_position=None,
                                displacement=None)
                self._record('run_result', **self.run)
                self._update(last_run=dict(self.run))
                self.run = None
            self._update(phase='fault', disabled_confirmed=False, error=f'未确认失能：{error}')
            self._event(f'未确认失能：{error}', 'error')
            raise
        finally:
            self.stop_requested.clear()

    def _start(self, velocity, seconds, label, settings=None, trajectory=None):
        if self.motor is None:
            raise ValueError('请先连接电机')
        if self.active:
            raise ValueError('请先停止，再开始下一次点动')
        if self.snapshot()['phase'] == 'fault':
            raise ValueError('请先点击停止或重新连接，检查异常信息')
        if time.monotonic() - self.last_heartbeat > 1:
            raise ValueError('界面心跳已过期，请重新打开控制页面')
        if self.stop_requested.is_set():
            raise ValueError('停止请求正在处理')
        initial = self.motor.get_state()
        if initial.status != 0:
            raise OSError('开始前需要失能状态')
        plan = None
        if trajectory is not None:
            plan = QuinticPlan.create(initial.q, trajectory)
            # Check a stationary start using position; raw velocity is quantized/noisy.
            positions = [initial.q]
            until = time.monotonic() + .3
            while time.monotonic() < until:
                if self.stop_requested.wait(.03):
                    raise ValueError('启动已被停止请求取消')
                initial = self.motor.get_state()
                positions.append(initial.q)
                if initial.status != 0 or max(positions)-min(positions) > .002:
                    raise ValueError('起点尚未静止，拒绝启动轨迹')
            plan = QuinticPlan.create(initial.q, trajectory)
            settings = trajectory
            seconds = plan.duration + settings['settle_timeout']
            mit = dict(position=initial.q, velocity=0., kp=settings['kp'], kd=settings['kd'], torque=0.)
        else:
            mit = prepare_mit(initial.q, velocity, settings)
        limits = ({name: settings[name] for name in ('velocity_limit', 'torque_limit', 'temperature_limit')}
                  if settings else dict(velocity_limit=1., torque_limit=.6, temperature_limit=50.))
        if max(initial.mos_temp, initial.coil_temp) >= limits['temperature_limit']:
            raise OSError(f'温度达到 {limits["temperature_limit"]:g} ℃，拒绝使能')
        if self.stop_requested.is_set() or time.monotonic()-self.last_heartbeat > 1:
            raise ValueError('启动检查期间已请求停止或界面心跳过期')
        self._update(phase='enabling', error=None, disabled_confirmed=None)
        try:
            enabled = self.motor.enable()
            if self.stop_requested.is_set():
                self._stop('用户停止')
                return
            self._publish_state(enabled)
            if plan and abs(enabled.q-initial.q) > .002:
                raise OSError('使能期间位置变化超过 0.002 rad，请检查起点')
            now = time.monotonic()
            self.tracking = TrackingRecord(plan, settings, now) if plan else None
            self.run = {'label': label, 'target_velocity': velocity, 'requested_seconds': seconds,
                        'initial_position': initial.q, 'started': now,
                        'max_abs_velocity': 0., 'max_abs_reported_torque': 0.,
                        'mit_command': dict(mit), 'protection': dict(limits)}
            self.mit, self.limits = mit, limits
            self.velocity, self.deadline = velocity, now + seconds
            self.next_send = self.last_loop = now
            self.active = True
            self._update(phase='tracking' if plan else 'running' if settings is not None else 'enabled',
                         target_velocity=velocity, active_command=dict(mit),
                         trajectory=self.tracking.ui(0) if self.tracking else None)
            self._event(label, velocity=velocity, seconds=seconds, mit=dict(mit), protection=limits)
        except BaseException:
            self._stop('异常：使能或启动失败')
            raise

    def _handle(self, action, data):
        if action == 'connect':
            self._connect()
        elif action == 'stop':
            self._stop('用户停止')
        elif action == 'disconnect':
            self._disconnect()
        elif action == 'enable':
            self._start(0, 1., '零指令使能测试 · 1 秒')
        elif action == 'jog':
            velocity, seconds = jog_parameters(data)
            settings = mit_settings(data)
            self._start(velocity, seconds, f'MIT {"正向" if velocity >= 0 else "反向"}运行 · {seconds:g} 秒', settings)
        elif action == 'trajectory':
            settings = trajectory_settings(data)
            self._start(0, 0, '五次多项式轨迹跟踪', trajectory=settings)

    def _disconnect(self):
        try:
            if self.motor is not None:
                self._stop('断开连接')
        finally:
            if self.bus is not None:
                self.bus.close()
            self.bus = self.motor = None
            self._update(connected=False, phase='disconnected', target_velocity=0)

    def _tick(self):
        now = time.monotonic()
        if self.stop_requested.is_set():
            self._stop('用户停止')
        if self.motor is None:
            return
        if self.active:
            if now >= self.deadline:
                if self.tracking:
                    self.tracking.completion = 'not_met'
                self._stop('轨迹到位超时 · 未达标' if self.tracking else '定时点动结束')
                return
            if now - self.last_heartbeat > 1:
                self._stop('界面心跳中断，自动停止')
                return
            if now - self.last_loop > .08:
                raise OSError('发送线程调度停顿超过 80 ms')
            if now >= self.next_send:
                if self.tracking:
                    ref = self.tracking.plan.sample(now-self.tracking.started)
                    self.mit.update(position=ref['q'], velocity=ref['dq'])
                self.motor.send_mit(**self.mit)
                self.next_send = next_send_deadline(self.next_send, now)
        elif now >= self.next_query:
            self.motor.request_state()
            self.next_query = now + .1
        for _ in range(512):
            state = self.motor.receive(0)
            if state is None:
                break
            self._publish_state(state)
            if self.active:
                if state.status != 1:
                    raise OSError(f'运行状态变为 0x{state.status:X}')
                if abs(state.dq) > self.limits['velocity_limit']:
                    raise OSError(f'实际速度超过 {self.limits["velocity_limit"]:g} rad/s：{state.dq:.3f}')
                if abs(state.effort) > self.limits['torque_limit']:
                    raise OSError(f'反馈力矩超过 {self.limits["torque_limit"]:g} N·m：{state.effort:.3f}')
                if max(state.mos_temp, state.coil_temp) >= self.limits['temperature_limit']:
                    raise OSError(f'温度达到 {self.limits["temperature_limit"]:g} ℃')
                if self.tracking:
                    tracking = self.tracking
                    if abs(state.q-tracking.plan.start) > tracking.settings['travel_limit']:
                        raise OSError('轨迹实际行程超过保护值')
                    ref = tracking.plan.sample(state.received-tracking.started)
                    if abs(ref['q']-state.q) > tracking.settings['tracking_error_limit']:
                        raise OSError('轨迹跟踪偏差超过保护值')
        if self.active and time.monotonic() - self.motor.state.received > .35:
            raise OSError('反馈失联超过 350 ms')
        if self.active and self.tracking:
            if self.tracking.qualified:
                self.tracking.completion = 'met'
                self._stop('轨迹到位并保持 · 通过')
                return
            if now >= self.next_tracking_ui:
                self._update(trajectory=self.tracking.ui(now-self.tracking.started), active_command=dict(self.mit))
                self.next_tracking_ui = now + .05
        self.last_loop = now

    def _worker(self):
        try:
            while not self.shutdown_requested.is_set():
                try:
                    action, data, future, epoch = self.commands.get_nowait()
                except queue.Empty:
                    pass
                else:
                    if future.set_running_or_notify_cancel():
                        try:
                            if action in ('jog', 'enable', 'trajectory') and epoch != self.command_epoch:
                                raise ValueError('该启动操作已被停止请求取消')
                            self._handle(action, data)
                            future.set_result(self.snapshot())
                        except Exception as error:
                            self._update(error=str(error))
                            self._event(str(error), 'error')
                            future.set_exception(error)
                try:
                    self._tick()
                except Exception as error:
                    self._event(f'异常：{error}', 'error')
                    if self.motor is not None:
                        try:
                            self._stop(f'异常：{error}')
                        except Exception:
                            # Hardware TIMEOUT is also active if USB cannot confirm.
                            if self.bus:
                                self.bus.close()
                            self.bus = self.motor = None
                            self._update(connected=False)
                self.shutdown_requested.wait(.001)
        finally:
            try:
                self._disconnect()
            except Exception:
                pass
            if self.log:
                self.log.close()

    def close(self):
        self.stop_requested.set()
        self.shutdown_requested.set()
        self.thread.join(timeout=4)


def make_handler(controller, token):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _host_ok(self):
            return self.headers.get('Host') in (f'127.0.0.1:{self.server.server_port}',
                                                f'localhost:{self.server.server_port}')

        def _reply(self, code, body, content_type='application/json; charset=utf-8'):
            data = body.encode() if isinstance(body, str) else json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if not self._host_ok():
                return self._reply(403, {'error': '仅允许本机访问'})
            path = urlsplit(self.path).path
            if path == '/':
                html = (HERE / 'ui.html').read_text().replace('__CONTROL_TOKEN__', token)
                return self._reply(200, html, 'text/html; charset=utf-8')
            if path == '/api/state':
                return self._reply(200, controller.snapshot())
            self._reply(404, {'error': 'not found'})

        def do_POST(self):
            if not self._host_ok():
                return self._reply(403, {'error': '仅允许本机访问'})
            origin = self.headers.get('Origin')
            if origin and origin not in (f'http://127.0.0.1:{self.server.server_port}',
                                         f'http://localhost:{self.server.server_port}'):
                return self._reply(403, {'error': '来源不匹配'})
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 < length <= 4096:
                    raise ValueError('invalid body length')
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict) or not secrets.compare_digest(str(body.pop('token', '')), token):
                    return self._reply(403, {'error': '控制令牌无效，请刷新本机页面'})
                action = urlsplit(self.path).path.removeprefix('/api/')
                if action == 'heartbeat':
                    controller.heartbeat()
                    return self._reply(200, {'ok': True})
                if action == 'trajectory-preview':
                    state = controller.snapshot()
                    start = state['motor']['q'] if state.get('motor') and state['connected'] else 0.
                    result = QuinticPlan.create(start, trajectory_settings(body)).preview()
                    result['start_source'] = 'feedback' if state['connected'] else 'offline_zero'
                    return self._reply(200, result)
                result = controller.submit(action, body)
                self._reply(200, result)
            except (ValueError, OSError, TimeoutError) as error:
                self._reply(400, {'error': str(error)})
    return Handler


def existing_ui(port):
    """Recognize this app using read-only endpoints, including older running builds."""
    opener = build_opener(ProxyHandler({}))
    url = f'http://127.0.0.1:{port}'
    try:
        with opener.open(url + '/', timeout=.75) as response:
            html = response.read(65536).decode('utf-8')
        if '<title>DM-J4310 · 电机控制台</title>' not in html:
            return None
        with opener.open(url + '/api/state', timeout=.75) as response:
            state = json.loads(response.read(65536))
        if (isinstance(state, dict) and type(state.get('demo')) is bool
                and 'phase' in state and 'connected' in state):
            return state
    except (OSError, ValueError, UnicodeError):
        pass
    return None


def main(argv=None):
    p = argparse.ArgumentParser(description='DM4310 本机控制界面')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--demo', action='store_true', help='模拟模式，不打开硬件')
    p.add_argument('--backend', choices=('usb', 'socketcan'), default='usb')
    p.add_argument('--interface', default='can0')
    p.add_argument('--sdk', default=DEFAULT_SDK)
    p.add_argument('--canfd', action='store_true', help='USB CAN FD 1M/5M，要求两端已配置')
    args = p.parse_args(argv)
    if args.canfd and (args.backend != 'usb' or args.demo):
        p.error('--canfd 用于实机 USB SDK 后端')
    if not 0 <= args.port <= 65535:
        p.error('--port 必须在 0～65535 之间')
    # Claim the port before creating a worker/log or installing signal handlers.
    # A repeated launch must never start a second motor controller.
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), BaseHTTPRequestHandler)
    except OSError as error:
        if error.errno == errno.EADDRINUSE:
            state = existing_ui(args.port)
            url = f'http://127.0.0.1:{args.port}'
            if state is not None:
                mode = '模拟' if state['demo'] else '实机'
                print(f'DM4310 {mode}界面已在运行，无需重复启动。\n请打开：{url}', flush=True)
                if state['demo'] != args.demo:
                    print('现有服务与请求的模拟/实机模式不一致；请先关闭原服务或指定其他端口。',
                          file=sys.stderr)
                    return 1
                if not args.demo and args.canfd != (state.get('bus_mode') == 'canfd_1m_5m'):
                    print('现有服务与请求的经典 CAN / CAN FD 模式不同，请先关闭旧服务。', file=sys.stderr)
                    return 1
                return 0
            print(f'端口 {args.port} 已被其他程序占用；请更换 --port，或先关闭占用程序。',
                  file=sys.stderr)
        else:
            print(f'无法启动本机界面：{error}', file=sys.stderr)
        return 1
    factory = DemoBus if args.demo else (
        (lambda: USB2CANFD(args.sdk, canfd=args.canfd)) if args.backend == 'usb'
        else (lambda: SocketCAN(args.interface, 6)))
    log = HERE / 'logs' / f'ui_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}.jsonl'
    controller = None
    handlers = {}
    try:
        controller = MotorController(factory, args.demo, log)
        controller._update(bus_mode='canfd_1m_5m' if args.canfd else 'classic_1m')
        experimental = HERE / 'sdk/experimental/linux_x86_64/libdm_device_notify1ms.so'
        if not args.demo and args.backend == 'usb' and Path(args.sdk).resolve() == experimental:
            controller._update(sdk_variant='notify1ms_experiment')
            print('驱动：本地低延迟实验副本（原厂 SDK 文件保留）', flush=True)
        done = threading.Event()
        for sig in (signal.SIGINT, signal.SIGTERM):
            handlers[sig] = signal.signal(sig, lambda *a: (controller.stop_requested.set(), done.set()))
        server.RequestHandlerClass = make_handler(controller, secrets.token_urlsafe(32))
        server.timeout = .2
        print(f'DM4310 {"模拟" if args.demo else "实机"}界面：http://127.0.0.1:{server.server_port}', flush=True)
        print(f'记录：{log}', flush=True)
        while not done.is_set():
            server.handle_request()
        return 0
    finally:
        if controller is not None:
            controller.close()
        server.server_close()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    sys.exit(main())
