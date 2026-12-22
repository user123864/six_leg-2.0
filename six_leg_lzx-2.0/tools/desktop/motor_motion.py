"""Local motor-motion planning. This module never connects to hardware."""
from dataclasses import asdict, dataclass
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
JOINT_TITLES = {"coxa": "髋", "femur": "大腿", "tibia": "小腿"}
SINGLE_MOTOR_MAX_KP = 20.
SINGLE_MOTOR_MAX_KD = 2.


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def single_motor_gain_limits(motor):
    """Legacy send_command clamps Kp to 20 and Kd to 2; profiles may be stricter."""
    op = motor['operating_limits']
    kp, kd = op['kp_max'], op['kd_max']
    if not finite(kp) or not finite(kd) or kp<=0 or kd<0:
        raise ValueError('单电机增益预算无效')
    return min(SINGLE_MOTOR_MAX_KP,kp), min(SINGLE_MOTOR_MAX_KD,kd)


def load_limits():
    path = ROOT / "deploy/robot/jetson/bench-20261201/joint-calibration.csv"
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    limits = {}
    for row in rows:
        name = row["joint"]
        low, high = (math.degrees(float(row[key])) for key in ("motor_min_rad", "motor_max_rad"))
        if name in limits or not all(finite(v) for v in (low, high)) or low >= high:
            raise ValueError("机械限位表缺失、重复或无效：" + name)
        limits[name] = (low, high)
    if len(limits) != 18:
        raise ValueError("机械限位表必须包含 18 个关节")
    return limits


@dataclass(frozen=True)
class MotionSettings:
    mode: str = "absolute"
    target_deg: float = 10.
    delta_deg: float = 10.
    preview_start_deg: float = 0.
    duration_sec: float = 3.
    kp: float = 20.
    kd: float = .5
    speed_limit_deg_s: float = 20.

    @classmethod
    def defaults(cls, name):
        kind = name.split("_")[1]
        angle = {"coxa": 10., "femur": -15., "tibia": 30.}[kind]
        return cls(target_deg=angle, delta_deg=angle, kd=.5 if kind=='coxa' else .8,
                   duration_sec=max(3., 1.875 * abs(angle) / 20. + .1))

    @classmethod
    def from_dict(cls, value):
        if not isinstance(value, dict) or set(value) != set(cls.__dataclass_fields__):
            raise ValueError("运动参数字段不完整")
        result = cls(**value)
        numbers = [v for k, v in value.items() if k != "mode"]
        if result.mode not in ("absolute", "relative") or not all(finite(v) for v in numbers):
            raise ValueError("运动参数包含非法数值")
        return result

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class MotionPlan:
    joint: str
    start_deg: float
    target_deg: float
    duration_sec: float
    kp: float
    kd: float
    speed_limit_deg_s: float

    @classmethod
    def create(cls, joint, settings, limits, start_deg=None, enforce_speed=True):
        if joint not in limits:
            raise ValueError("未知关节")
        # Validate direct dataclass construction just as strictly as imported JSON.
        settings = MotionSettings.from_dict(settings.to_dict())
        start = settings.preview_start_deg if start_deg is None else start_deg
        target = settings.target_deg if settings.mode == "absolute" else start + settings.delta_deg
        lo, hi = limits[joint]
        if not lo <= settings.preview_start_deg <= hi or not lo <= settings.target_deg <= hi or \
                not lo-hi <= settings.delta_deg <= hi-lo:
            raise ValueError("保存的角度参数超出机械范围")
        if not finite(start) or not lo <= start <= hi:
            raise ValueError(f"起点超出机械限位 {lo:g}°～{hi:g}°")
        if not lo <= target <= hi:
            raise ValueError(f"目标 {target:g}° 超出机械限位 {lo:g}°～{hi:g}°")
        if not .5 <= settings.duration_sec <= 180:
            raise ValueError("运动时长须为 0.5～180 秒")
        if not 0 <= settings.kp <= 500 or not 0 <= settings.kd <= 5:
            raise ValueError("Kp 范围 0～500，Kd 范围 0～5")
        if not .1 <= settings.speed_limit_deg_s <= 30:
            raise ValueError("预览限速须为 0.1～30 °/s")
        result = cls(joint, start, target, settings.duration_sec, settings.kp, settings.kd,
                     settings.speed_limit_deg_s)
        if enforce_speed and result.peak_speed_deg_s > settings.speed_limit_deg_s + 1e-8:
            raise ValueError(f"时长过短，按当前限速至少需 {result.minimum_duration_sec:.2f} 秒")
        return result

    @property
    def peak_speed_deg_s(self):
        return 1.875 * abs(self.target_deg - self.start_deg) / self.duration_sec

    @property
    def minimum_duration_sec(self):
        return max(.5, 1.875 * abs(self.target_deg - self.start_deg) / self.speed_limit_deg_s)

    def sample(self, elapsed):
        t = max(0., min(1., elapsed / self.duration_sec))
        blend = 10 * t**3 - 15 * t**4 + 6 * t**5
        derivative = 30 * t**2 * (1 - t)**2 / self.duration_sec
        difference = self.target_deg - self.start_deg
        return self.start_deg + difference * blend, difference * derivative

    def to_dict(self):
        return {"position_frame": "motor", **asdict(self), "interpolation": "quintic"}


def confirmed_command(motor, elapsed_since_snapshot=0.):
    """Kp/Kd are controller reports, never inferred from UI edits or CAN feedback."""
    command = motor.get("controller_command")
    if not isinstance(command, dict) or command.get("source") != "controller_command" or \
            command.get("accepted") is not True:
        return None
    keys = ("target_deg", "kp", "kd", "age_ms")
    if not all(finite(command.get(k)) for k in keys) or not 0 <= command["kp"] <= 500 or \
            not 0 <= command["kd"] <= 5 or not 0 <= command["age_ms"] + elapsed_since_snapshot * 1000 <= 200:
        return None
    return command
