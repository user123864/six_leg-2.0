#!/usr/bin/env python3
"""Linux DM-J4310 single-motor CLI. Invoking without a subcommand never sends CAN."""
import argparse
import csv
from dataclasses import asdict
from datetime import datetime
import json
import math
from pathlib import Path
import platform
import signal
import sys

from control import Config, Quintic, SafetyError
from driver import Motor
from transport import DEFAULT_SDK, SocketCAN, USB2CANFD, load_sdk

HERE = Path(__file__).resolve().parent


def finite(value):
    result = float(value)
    if not math.isfinite(result):
        raise argparse.ArgumentTypeError("must be finite")
    return result


def parser():
    p = argparse.ArgumentParser(description="DM-J4310 Linux 单电机驱动；输出轴单位 rad、rad/s、N·m")
    p.add_argument("--config", type=Path, default=HERE / "calibrated_drive_config.json")
    p.add_argument("--backend", choices=("usb", "socketcan"), default="usb")
    p.add_argument("--interface", default="can0", help="SocketCAN interface")
    p.add_argument("--sdk", type=Path, default=DEFAULT_SDK, help="DM Device SDK 1.1.0 libdm_device.so")
    p.add_argument("--device-index", type=int, default=None)
    commands = p.add_subparsers(dest="action", required=True)
    commands.add_parser("doctor", help="检查软件环境，不打开设备、不发送 CAN")
    commands.add_parser("probe", help="只查询电机参数/状态，不使能、不写参数")
    timing = commands.add_parser("timing", help="只读测量反馈到达时序，电机须已失能")
    timing.add_argument("--seconds", type=finite, default=3.0)
    timing.add_argument("--request-hz", type=finite, default=100.0)
    timing.add_argument("--log", type=Path, help="timing JSON path")
    commands.add_parser("disable", help="重复失能并等待状态码 0 确认")
    for action, help_text in (("plan", "离线查看轨迹，不打开硬件"),
                              ("simulate", "离线软件模型验证，不打开硬件"),
                              ("move", "真实电机相对位移，完成后失能")):
        sub = commands.add_parser(action, help=help_text)
        sub.add_argument("--delta", type=finite, required=True, help="relative output position in rad")
        sub.add_argument("--duration", type=finite, default=0, help="seconds; 0 chooses bounded minimum")
        if action in ("move", "simulate"):
            sub.add_argument("--log", type=Path, help="CSV path (default logs/<action>_<timestamp>.csv)")
        if action == "simulate":
            sub.add_argument("--breakaway", type=finite, nargs=2, metavar=("POS_NM", "NEG_NM"),
                             help="synthetic static-friction magnitudes; offline stress test only")
    return p


def doctor(args):
    report = {"platform": platform.platform(), "python": platform.python_version(),
              "network_interfaces": sorted(p.name for p in Path("/sys/class/net").iterdir()),
              "sdk": str(args.sdk)}
    try:
        load_sdk(args.sdk)  # Validate ELF, dependencies and API symbols; no context/device.
        report["sdk_load"] = "OK (1.1.0 API symbols present; device compatibility not tested)"
    except (OSError, AttributeError) as error:
        report["sdk_load"] = str(error)
    return report


def main(argv=None):
    args = parser().parse_args(argv)
    bus = None
    old_signals = {}
    cleanup = False

    def interrupt(signum, frame):
        if not cleanup:
            raise KeyboardInterrupt

    try:
        c = Config.load(args.config)
        if args.action == "doctor":
            print(json.dumps(doctor(args), ensure_ascii=False, indent=2))
            return 0
        if args.action in ("plan", "simulate", "move"):
            trajectory = Quintic(0, args.delta, c, args.duration)
            if args.action == "plan":
                print(json.dumps({"delta_rad": args.delta, "duration_s": trajectory.duration,
                                  "maximum_reference_velocity": 1.875 * abs(args.delta) / trajectory.duration,
                                  "maximum_reference_acceleration": 10 / math.sqrt(3) * abs(args.delta) / trajectory.duration**2,
                                  "maximum_reference_jerk": 60 * abs(args.delta) / trajectory.duration**3}, indent=2))
                return 0
        for signum in (signal.SIGINT, signal.SIGTERM):
            old_signals[signum] = signal.signal(signum, interrupt)
        if args.action == "simulate":
            from simulation import SimulatedBus
            if args.breakaway and any(x < 0 for x in args.breakaway):
                raise ValueError("synthetic breakaway torque must be nonnegative")
            bus = SimulatedBus(c, breakaway=args.breakaway)
            motor = Motor(bus, c, bus.clock, bus.sleep)
        else:
            bus = (USB2CANFD(args.sdk, args.device_index, c.feedback_id) if args.backend == "usb"
                   else SocketCAN(args.interface, c.feedback_id))
            motor = Motor(bus, c)
        if args.action == "probe":
            result = motor.probe()
        elif args.action == "timing":
            from diagnostics import measure_timing
            timing_result = measure_timing(motor, args.seconds, args.request_hz)
            path = args.log or HERE / "logs" / f"timing_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}.json"
            path = path.resolve()
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("x", encoding="utf-8") as stream:
                json.dump(timing_result, stream, ensure_ascii=False, indent=2)
            result = {"summary": timing_result["summary"], "json": str(path),
                      "sent_state_requests": timing_result["sent_state_requests"],
                      "motor_enable_sent": False, "motor_parameters_written": False}
        elif args.action == "disable":
            cleanup = True
            try:
                if not motor.disable():
                    raise SafetyError("未收到失能确认；检查总线和电源")
            finally:
                cleanup = False
            result = {"disabled_confirmed": True, "state": asdict(motor.state)}
        else:
            path = args.log or HERE / "logs" / f"{args.action}_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}.csv"
            path = path.resolve()
            report_path = path.with_suffix(".report.json")
            if report_path.exists():
                raise FileExistsError(f"diagnostic report already exists: {report_path}")
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("x", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(("elapsed_s", "q_des_rad", "dq_des_rad_s", "ddq_des_rad_s2", "ff_Nm",
                                 "q_rad", "dq_rad_s", "reported_Nm", "estimated_Nm", "feedback_age_s",
                                 "mos_C", "coil_C", "status", "model_ff_Nm", "integral_trim_Nm"))
                # Disable must survive a second Ctrl+C while cleanup runs.
                real_disable = motor.disable

                def disable_safely(*a, **kw):
                    nonlocal cleanup
                    previous, cleanup = cleanup, True
                    try:
                        return real_disable(*a, **kw)
                    finally:
                        cleanup = previous

                motor.disable = disable_safely
                try:
                    result = motor.move(args.delta, args.duration, writer)
                finally:
                    # The driver has finished its stop attempt before writing JSON.
                    if motor.report is not None:
                        try:
                            with report_path.open("x", encoding="utf-8") as report_stream:
                                json.dump(motor.report, report_stream, ensure_ascii=False, indent=2)
                        except OSError as report_error:
                            print(f"诊断报告保存失败：{report_error}", file=sys.stderr)
                        else:
                            print(f"诊断报告：{report_path}", file=sys.stderr)
                        if motor.report.get("outcome") == "failed":
                            stopped = motor.report.get("disabled_confirmed", False)
                            print(f"停机反馈：{'已确认失能' if stopped else '未确认失能'}", file=sys.stderr)
            result.update({"disabled_confirmed": True, "csv": str(path),
                           "diagnostic_report": str(report_path),
                           "simulation": args.action == "simulate"})
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    except KeyboardInterrupt:
        print("已中断；若此前开始运动，已执行失能流程。", file=sys.stderr)
        return 130
    except (OSError, ValueError, TypeError, AttributeError, SafetyError) as error:
        print(f"错误：{error}", file=sys.stderr)
        return 1
    finally:
        cleanup = True
        if bus is not None:
            bus.close()
        for signum, handler in old_signals.items():
            signal.signal(signum, handler)


if __name__ == "__main__":
    sys.exit(main())
