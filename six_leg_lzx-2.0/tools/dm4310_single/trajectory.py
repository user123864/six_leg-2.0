"""Output-shaft quintic references and tracking measurements; no feedforward or integral."""
from collections import deque
from dataclasses import dataclass
import csv
import math


def finite_number(data, name, default, low, high, exclusive_low=False):
    value = data.get(name, default)
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or value > high
            or (value <= low if exclusive_low else value < low)):
        raise ValueError(f'{name} 需要在 {"(" if exclusive_low else "["}{low:g}, {high:g}] 内')
    return float(value)


def trajectory_settings(data):
    specs = {
        'target': (.03, -12.5, 12.5, False), 'duration': (3., 0., 60., False),
        'v_max': (.02, 0., 30., True), 'a_max': (.03, 0., 1000., True),
        'j_max': (.1, 0., 10000., True), 'kp': (50., 0., 500., True),
        'kd': (1.5, 0., 5., False), 'position_tolerance': (.005, 0., 1., True),
        'velocity_tolerance': (.02, 0., 30., True), 'hold_seconds': (1., .2, 5., False),
        'settle_timeout': (5., 1., 30., False), 'travel_limit': (.5, 0., 25., True),
        'tracking_error_limit': (.05, 0., 25., True),
        'velocity_limit': (1., .05, 30., False), 'torque_limit': (.6, .01, 10., False),
        'temperature_limit': (50., 30., 100., False),
    }
    result = {name: finite_number(data, name, *spec) for name, spec in specs.items()}
    mode = data.get('target_mode', 'relative')
    if mode not in ('relative', 'absolute'):
        raise ValueError('目标模式需要 relative 或 absolute')
    result['target_mode'] = mode
    if result['v_max'] > result['velocity_limit']:
        raise ValueError('参考速度上限超过实际速度保护值')
    if result['position_tolerance'] >= result['tracking_error_limit']:
        raise ValueError('到位容差需要小于跟踪偏差保护值')
    if result['hold_seconds'] + .3 > result['settle_timeout']:
        raise ValueError('到位等待时间需要大于保持时间加 0.3 秒')
    return result


@dataclass(frozen=True)
class QuinticPlan:
    start: float
    target: float
    duration: float
    minimum_duration: float

    @classmethod
    def create(cls, start, settings):
        target = settings['target'] + (start if settings['target_mode'] == 'relative' else 0)
        if not math.isfinite(start) or not -12.5 <= start <= 12.5 or not -12.5 <= target <= 12.5:
            raise ValueError('起点或换算后的目标位置超出 ±12.5 rad 编码范围')
        distance = abs(target - start)
        if distance > settings['travel_limit']:
            raise ValueError('目标位移超过所设行程保护值')
        minimum = max(.05, 1.875 * distance / settings['v_max'],
                      math.sqrt((10 / math.sqrt(3)) * distance / settings['a_max']),
                      (60 * distance / settings['j_max']) ** (1 / 3))
        duration = settings['duration'] or minimum
        if duration + 1e-9 < minimum:
            raise ValueError(f'参考时长过短；满足约束至少需要 {minimum:.4f} 秒（填 0 可自动计算）')
        if duration > 60:
            raise ValueError('参考时长超过当前界面的 60 秒范围，请调整位移或参考约束')
        return cls(float(start), target, duration, minimum)

    def sample(self, seconds):
        u = min(1., max(0., seconds / self.duration))
        d = self.target - self.start
        q = self.start + d * u**3 * (10 + u * (-15 + 6 * u))
        v = d * 30 * u**2 * (1 - u)**2 / self.duration
        a = d * 60 * u * (1 - u) * (1 - 2 * u) / self.duration**2
        j = d * (60 - 360 * u + 360 * u*u) / self.duration**3
        if seconds < 0 or seconds > self.duration:
            j = 0.
        return {'t': max(0., seconds), 'q': q, 'dq': v, 'ddq': a, 'jerk': j}

    def preview(self):
        d = abs(self.target - self.start)
        return {'start': self.start, 'target': self.target, 'delta': self.target-self.start,
                'duration': self.duration, 'minimum_duration': self.minimum_duration,
                'peak_reference_velocity': 1.875*d/self.duration,
                'peak_reference_acceleration': (10/math.sqrt(3))*d/self.duration**2,
                'peak_reference_jerk': 60*d/self.duration**3,
                'points': [self.sample(self.duration*i/120) for i in range(121)]}


class TrackingRecord:
    def __init__(self, plan, settings, started):
        self.plan, self.settings, self.started = plan, dict(settings), started
        self.samples = []
        self.position_window = deque()
        self.squared_error = self.max_error = 0.
        self.last_state = None
        self.last_received = None
        self.settled_since = None
        self.window_speed = None
        self.qualified = False
        self.completion = None

    def observe(self, state):
        if self.last_received is not None and state.received <= self.last_received:
            return
        self.last_received, self.last_state = state.received, state
        elapsed = max(0., state.received - self.started)
        ref = self.plan.sample(elapsed)
        error = ref['q'] - state.q
        self.max_error = max(self.max_error, abs(error))
        self.squared_error += error * error
        self.samples.append({'elapsed_s': elapsed, 'q_des_rad': ref['q'], 'dq_des_rad_s': ref['dq'],
                             'ddq_des_rad_s2': ref['ddq'], 'q_rad': state.q, 'dq_rad_s': state.dq,
                             'reported_Nm': state.effort, 'position_error_rad': error,
                             'mos_C': state.mos_temp, 'coil_C': state.coil_temp, 'status': state.status})
        if len(self.samples) > 50000:
            raise OSError('轨迹反馈数量异常')
        window = self.position_window
        window.append((state.received, state.q))
        while len(window) > 2 and window[1][0] <= state.received - .3:
            window.popleft()
        span = state.received - window[0][0]
        self.window_speed = ((max(q for _, q in window)-min(q for _, q in window))/span
                             if span >= .3 - 1e-9 else None)
        if elapsed >= self.plan.duration:
            within = (state.status == 1 and abs(self.plan.target-state.q) <= self.settings['position_tolerance']
                      and self.window_speed is not None
                      and self.window_speed <= self.settings['velocity_tolerance'])
            if within:
                if self.settled_since is None:
                    self.settled_since = state.received
                self.qualified = state.received-self.settled_since >= self.settings['hold_seconds']
            else:
                self.settled_since, self.qualified = None, False

    def ui(self, elapsed):
        ref = self.plan.sample(elapsed)
        error = ref['q']-self.last_state.q if self.last_state else None
        step = max(1, math.ceil(len(self.samples)/240))
        trace = self.samples[::step]
        if self.samples and (not trace or trace[-1] is not self.samples[-1]):
            trace = trace + [self.samples[-1]]
        return {'reference': ref, 'target': self.plan.target, 'start': self.plan.start,
                'duration': self.plan.duration, 'stage': 'tracking' if elapsed < self.plan.duration else 'settling',
                'position_error': error, 'max_abs_position_error': self.max_error,
                'rms_position_error': math.sqrt(self.squared_error/len(self.samples)) if self.samples else None,
                'window_speed': self.window_speed, 'qualified': self.qualified,
                'trace': [[r['elapsed_s'],r['q_des_rad'],r['q_rad']] for r in trace],
                'settings': dict(self.settings), 'sample_count': len(self.samples)}

    def finish(self, stopped, reason):
        outcome = self.completion or ('fault' if reason and reason.startswith('异常') else 'cancelled')
        last = self.last_state
        return {'outcome': outcome, 'passed': outcome == 'met' and stopped is not None,
                'start': self.plan.start, 'target': self.plan.target,
                'reference_duration': self.plan.duration, 'sample_count': len(self.samples),
                'position_before_disable': last.q if last else None,
                'terminal_error_before_disable': self.plan.target-last.q if last else None,
                'position_after_disable': stopped.q if stopped else None,
                'max_abs_position_error': self.max_error,
                'rms_position_error': math.sqrt(self.squared_error/len(self.samples)) if self.samples else None,
                'window_speed_before_disable': self.window_speed, 'settings': dict(self.settings),
                'feedforward_enabled': False, 'integral_enabled': False, 'csv': None}

    def save_csv(self, path):
        if not self.samples:
            return
        with path.open('x', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(self.samples[0]))
            writer.writeheader()
            writer.writerows(self.samples)
