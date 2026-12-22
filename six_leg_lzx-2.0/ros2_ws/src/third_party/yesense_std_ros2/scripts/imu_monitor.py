#!/usr/bin/env python3
"""
IMU 消息频率与延迟监测脚本（多进程版）

ROS 订阅运行在独立子进程中，与 matplotlib 主进程完全隔离，互不阻塞，
可真实反映消息传输延迟。

用法:
    python3 imu_monitor.py [--window 5.0] [--history 60.0]

参数:
    --window   频率统计滑动窗口时长，单位秒（默认 5.0）
    --history  图表显示的历史时长，单位秒（默认 60.0）
"""

import argparse
import collections
import multiprocessing as mp
import time

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.font_manager as _fm
import matplotlib.animation as animation
import numpy as np

# ─────────────────────────────────────────────────────────────────────────────
# 中文字体配置（主进程 matplotlib 使用）
# ─────────────────────────────────────────────────────────────────────────────

_CN_FONT_CANDIDATES = [
    "Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei",
    "WenQuanYi Zen Hei", "Droid Sans Fallback", "SimHei", "Microsoft YaHei",
]
_available_fonts = {f.name for f in _fm.fontManager.ttflist}
for _font in _CN_FONT_CANDIDATES:
    if _font in _available_fonts:
        matplotlib.rcParams["font.family"] = "sans-serif"
        matplotlib.rcParams["font.sans-serif"] = [_font] + matplotlib.rcParams["font.sans-serif"]
        break
matplotlib.rcParams["axes.unicode_minus"] = False


# ─────────────────────────────────────────────────────────────────────────────
# ROS 子进程入口
# ─────────────────────────────────────────────────────────────────────────────

def _ros_worker(queue: mp.Queue, window_sec: float, ready_event: mp.Event) -> None:
    """
    在独立子进程中初始化 rclpy，订阅 /imu_data_ros，
    计算频率和延迟后通过 queue 发送给主进程。

    queue 数据格式（tuple）:
        ('data',   wall_time: float, freq_hz: float|None, delay_ms: float)
        ('warmup', remaining_sec: float)
    """
    import collections as _col
    import time as _time

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (
        QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    )
    from sensor_msgs.msg import Imu

    class _ImuNode(Node):
        def __init__(self) -> None:
            super().__init__("imu_monitor")
            self._window_sec = window_sec
            self._start_ros_sec: float = self.get_clock().now().nanoseconds * 1e-9
            self._recv_window: _col.deque = _col.deque()
            self._first_recv_wall = None

            # BEST_EFFORT + KEEP_LAST(1)：只保留最新一条，
            # 防止子进程自身回调积压（若 queue.put 阻塞时消费变慢）
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(Imu, "/imu_data_ros", self._cb, qos)
            self.get_logger().info(
                f"订阅 /imu_data_ros，频率统计窗口 = {window_sec:.1f} s"
            )

        def _cb(self, msg) -> None:
            ros_now_sec: float = self.get_clock().now().nanoseconds * 1e-9
            stamp_sec: float   = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

            # 过滤节点启动前积压的消息
            if stamp_sec < self._start_ros_sec:
                return

            now_wall: float = _time.monotonic()
            delay_ms: float = (ros_now_sec - stamp_sec) * 1e3

            # 滑动窗口维护
            self._recv_window.append(now_wall)
            while self._recv_window and (now_wall - self._recv_window[0]) > self._window_sec:
                self._recv_window.popleft()

            if self._first_recv_wall is None:
                self._first_recv_wall = now_wall

            warmed_up: bool = (now_wall - self._first_recv_wall) >= self._window_sec

            # 频率计算
            freq_hz = None
            n = len(self._recv_window)
            if warmed_up and n >= 2:
                elapsed = self._recv_window[-1] - self._recv_window[0]
                if elapsed > 0:
                    freq_hz = (n - 1) / elapsed

            # 发送到主进程（满则丢弃，不阻塞回调）
            try:
                if warmed_up:
                    queue.put_nowait(('data', now_wall, freq_hz, delay_ms))
                elif self._first_recv_wall is not None:
                    remaining = max(0.0, self._window_sec - (now_wall - self._first_recv_wall))
                    queue.put_nowait(('warmup', remaining))
            except Exception:
                pass  # 队列满时直接丢弃

    rclpy.init()
    node = _ImuNode()
    ready_event.set()   # 通知主进程节点已就绪
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ─────────────────────────────────────────────────────────────────────────────
# 主进程：Matplotlib 绘图
# ─────────────────────────────────────────────────────────────────────────────

def _build_figure(window_sec: float):
    fig, (ax_freq, ax_delay) = plt.subplots(2, 1, figsize=(12, 7))
    fig.suptitle("/imu_data_ros  消息频率 & 传输延迟", fontsize=14)

    ax_freq.set_xlabel("时间 (s，相对起始)")
    ax_freq.set_ylabel("频率 (Hz)")
    ax_freq.set_title(f"消息频率（{window_sec:.0f} s 滑动窗口）")
    ax_freq.grid(True, linestyle="--", alpha=0.5)
    (line_freq,) = ax_freq.plot([], [], color="steelblue", linewidth=1.2, label="频率")
    ax_freq.legend(loc="upper right")

    ax_delay.set_xlabel("时间 (s，相对起始)")
    ax_delay.set_ylabel("延迟 (ms)")
    ax_delay.set_title("传输延迟（header.stamp → 接收时刻）")
    ax_delay.grid(True, linestyle="--", alpha=0.5)
    (line_delay,) = ax_delay.plot([], [], color="tomato", linewidth=1.2, label="延迟")
    ax_delay.legend(loc="upper right")

    text_freq = ax_freq.text(
        0.01, 0.95, "", transform=ax_freq.transAxes,
        verticalalignment="top", fontsize=9,
        bbox=dict(boxstyle="round", facecolor="lightyellow", alpha=0.7),
    )
    text_delay = ax_delay.text(
        0.01, 0.95, "", transform=ax_delay.transAxes,
        verticalalignment="top", fontsize=9,
        bbox=dict(boxstyle="round", facecolor="lightyellow", alpha=0.7),
    )

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    return fig, ax_freq, ax_delay, line_freq, line_delay, text_freq, text_delay


def _make_update(ax_freq, ax_delay, line_freq, line_delay,
                 text_freq, text_delay, t0: float,
                 queue: mp.Queue, history_sec: float):

    freq_series:  collections.deque = collections.deque()
    delay_series: collections.deque = collections.deque()
    warmup_remaining = [0.0]
    # 全程累计极值（从开始绘图起，不随滑动窗口丢弃而缩小）
    freq_all_max  = [float('-inf')]
    freq_all_min  = [float('inf')]
    delay_all_max = [float('-inf')]
    delay_all_min = [float('inf')]

    def update(_frame):
        # ── 批量消费队列，清空本帧内所有待处理数据 ──────────────────────────
        while True:
            try:
                item = queue.get_nowait()
            except Exception:
                break

            if item[0] == 'data':
                _, wall_t, freq_hz, delay_ms = item
                cutoff = wall_t - history_sec
                delay_series.append((wall_t, delay_ms))
                delay_all_max[0] = max(delay_all_max[0], delay_ms)
                delay_all_min[0] = min(delay_all_min[0], delay_ms)
                if freq_hz is not None:
                    freq_series.append((wall_t, freq_hz))
                    freq_all_max[0] = max(freq_all_max[0], freq_hz)
                    freq_all_min[0] = min(freq_all_min[0], freq_hz)
                while freq_series  and freq_series[0][0]  < cutoff:
                    freq_series.popleft()
                while delay_series and delay_series[0][0] < cutoff:
                    delay_series.popleft()
                warmup_remaining[0] = 0.0

            elif item[0] == 'warmup':
                warmup_remaining[0] = item[1]

        # ── 延迟曲线 ──────────────────────────────────────────────────────────
        if delay_series:
            dt = np.array([d[0] - t0 for d in delay_series])
            dv = np.array([d[1]      for d in delay_series])
            line_delay.set_data(dt, dv)
            if len(dt) >= 2:
                ax_delay.set_xlim(dt[0], max(dt[-1], dt[0] + 1.0))
            if len(dv) >= 1:
                vmin, vmax = dv.min(), dv.max()
                margin = max((vmax - vmin) * 0.1, 0.5)
                ax_delay.set_ylim(max(0.0, vmin - margin), vmax + margin)
            text_delay.set_text(
                f"当前: {dv[-1]:.2f} ms  均值: {dv.mean():.2f} ms  "
                f"最大: {delay_all_max[0]:.2f} ms  最小: {delay_all_min[0]:.2f} ms"
            )

        # ── 频率曲线 ──────────────────────────────────────────────────────────
        if freq_series:
            ft = np.array([d[0] - t0 for d in freq_series])
            fv = np.array([d[1]      for d in freq_series])
            line_freq.set_data(ft, fv)
            if len(ft) >= 2:
                ax_freq.set_xlim(ft[0], max(ft[-1], ft[0] + 1.0))
            if len(fv) >= 1:
                vmin, vmax = fv.min(), fv.max()
                margin = max((vmax - vmin) * 0.1, 1.0)
                ax_freq.set_ylim(max(0.0, vmin - margin), vmax + margin)
            text_freq.set_text(
                f"当前: {fv[-1]:.1f} Hz  均值: {fv.mean():.1f} Hz  "
                f"最大: {freq_all_max[0]:.1f} Hz  最小: {freq_all_min[0]:.1f} Hz"
            )
        elif warmup_remaining[0] > 0:
            text_freq.set_text(f"预热中，{warmup_remaining[0]:.1f} s 后开始统计频率...")

        return line_freq, line_delay, text_freq, text_delay

    return update


# ─────────────────────────────────────────────────────────────────────────────
# 入口
# ─────────────────────────────────────────────────────────────────────────────

def main() -> None:
    parser = argparse.ArgumentParser(description="IMU 消息频率与延迟监测")
    parser.add_argument("--window",  type=float, default=5.0,
                        help="频率统计滑动窗口（秒，默认 5.0）")
    parser.add_argument("--history", type=float, default=60.0,
                        help="图表显示历史时长（秒，默认 60.0）")
    args = parser.parse_args()

    # 使用 fork 启动子进程：继承父进程的环境变量（source 的 ROS2 路径），
    # rclpy 仅在子进程中初始化，不存在 fork+已初始化rclpy 的冲突问题。
    ctx = mp.get_context("fork")

    # 进程间通信队列和事件必须由同一 context 创建
    queue: mp.Queue    = ctx.Queue(maxsize=4000)
    ready_event        = ctx.Event()

    proc = ctx.Process(
        target=_ros_worker,
        args=(queue, args.window, ready_event),
        daemon=True,
    )
    proc.start()

    print("等待 ROS 节点初始化...", flush=True)
    if not ready_event.wait(timeout=15.0):
        print("[ERROR] ROS 节点启动超时，请确认 ROS2 环境已 source。")
        proc.terminate()
        return

    t0 = time.monotonic()

    fig, ax_freq, ax_delay, line_freq, line_delay, text_freq, text_delay = \
        _build_figure(args.window)

    update_fn = _make_update(
        ax_freq, ax_delay, line_freq, line_delay,
        text_freq, text_delay, t0,
        queue, args.history,
    )

    ani = animation.FuncAnimation(   # noqa: F841  保持引用防止 GC
        fig, update_fn,
        interval=200,
        blit=False,
        cache_frame_data=False,
    )

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        proc.terminate()
        proc.join(timeout=3.0)


if __name__ == "__main__":
    main()
