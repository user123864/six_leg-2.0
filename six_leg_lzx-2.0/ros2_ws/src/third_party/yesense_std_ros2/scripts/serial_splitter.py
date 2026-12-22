#!/usr/bin/env python3
"""
串口数据转发/分流脚本

从物理串口（默认 /dev/ttyACM0，波特率 460800）读取数据，
同时创建两个虚拟串口（PTY），将数据实时广播到这两个虚拟口，
供其他程序独立打开使用。

用法:
    python3 serial_splitter.py [选项]

常用选项:
    --src  /dev/ttyACM0   物理源串口设备（默认 /dev/ttyACM0）
    --baud 460800         波特率（默认 460800）
    --link0 /tmp/vserial0 虚拟串口 0 的符号链接路径
    --link1 /tmp/vserial1 虚拟串口 1 的符号链接路径

其他程序可直接打开 /tmp/vserial0 或 /tmp/vserial1（波特率同上）进行读取。
"""

import argparse
import collections
import fcntl
import os
import pty
import queue
import signal
import sys
import termios
import threading
import time

try:
    import serial
except ImportError:
    print("[serial_splitter] 缺少 pyserial，请先安装：pip3 install pyserial", file=sys.stderr)
    sys.exit(1)


_stop_event = threading.Event()


# ─────────────────────────────────────────────────────────────────────────────
# PTY 虚拟串口封装
# ─────────────────────────────────────────────────────────────────────────────

class VirtualPort:
    """
    使用 pty.openpty() 创建一对主从伪终端。

    写入方向：我们写 master_fd → 数据出现在 slave 的读缓冲 → 外部程序读 slave。

    关键设计：
    1. slave_fd 必须保持打开（O_WRONLY 占位），否则 master 写入触发 EIO。
    2. master_fd 使用**阻塞**模式写入，由独立的写线程完成，
       保证每次写入的数据完整性——不会出现部分字节丢失导致帧错位。
    3. 主循环通过队列向写线程投递数据，互不阻塞。
    """

    def __init__(self, link_path: str, name: str):
        self.link_path = link_path
        self.name = name
        self.dropped = 0      # 因队列满而丢弃的字节数
        self.written = 0      # 成功写入的字节数

        # 创建 PTY 主从对
        self.master_fd, _slave_tmp = pty.openpty()
        self.slave_path = os.ttyname(_slave_tmp)

        # 以 O_WRONLY 重新打开从端作为占位符，防止 EIO，同时不占用读队列
        self.slave_fd = os.open(self.slave_path, os.O_WRONLY | os.O_NOCTTY)
        os.close(_slave_tmp)   # 关闭原始 O_RDWR 的 slave fd

        # 对主端设置 raw 模式，禁止所有字符处理
        self._set_raw(self.master_fd)

        # master_fd 保持**阻塞**模式（默认），write 会完整写入
        # 不再设置 O_NONBLOCK

        # 创建固定路径的符号链接
        if os.path.exists(link_path) or os.path.islink(link_path):
            os.remove(link_path)
        os.symlink(self.slave_path, link_path)

        # 启动独立写线程
        self._queue: queue.Queue = queue.Queue(maxsize=1024)
        self._write_thread = threading.Thread(
            target=self._write_loop, name=f"writer-{name}", daemon=True)
        self._write_thread.start()

        print(f"[{name}] 虚拟串口就绪: {link_path}  =>  {self.slave_path}")

    @staticmethod
    def _set_raw(fd: int):
        """设置 PTY 为 raw 模式，数据原样透传，不做任何终端行处理。"""
        attrs = termios.tcgetattr(fd)
        # 输入标志：关闭所有输入处理（换行转换、流控等）
        attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK
                      | termios.ISTRIP | termios.INLCR  | termios.IGNCR
                      | termios.ICRNL  | termios.IXON)
        # 输出标志：关闭输出后处理
        attrs[1] &= ~termios.OPOST
        # 控制标志：8位数据，无校验
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB)) | termios.CS8
        # 本地标志：关闭回显、规范模式、信号生成
        attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                      | termios.ISIG | termios.IEXTEN)
        attrs[6][termios.VMIN]  = 1
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)

    def write(self, data: bytes) -> int:
        """
        将数据投递到写线程队列。
        队列满时丢弃整块数据（不会出现只丢半块导致帧错位）。
        """
        try:
            self._queue.put_nowait(data)
            return len(data)
        except queue.Full:
            self.dropped += len(data)
            return 0

    def _write_loop(self):
        """独立写线程：阻塞写入 PTY，保证字节流完整性。"""
        while True:
            try:
                data = self._queue.get()
            except Exception:
                break
            if data is None:  # 关闭信号
                break
            view = memoryview(data)
            sent = 0
            try:
                while sent < len(view):
                    n = os.write(self.master_fd, bytes(view[sent:]))
                    if n <= 0:
                        break
                    sent += n
                self.written += sent
            except OSError:
                self.dropped += len(data) - sent
                self.written += sent

    def close(self):
        # 通知写线程退出
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        self._write_thread.join(timeout=2.0)
        for fd in (self.master_fd, self.slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass
        if os.path.islink(self.link_path):
            try:
                os.remove(self.link_path)
            except OSError:
                pass


# ─────────────────────────────────────────────────────────────────────────────
# 统计线程（每秒打印吞吐量）
# ─────────────────────────────────────────────────────────────────────────────

def _stats_worker(ser_counter: list, vports: list):
    """
    ser_counter[0]  : 从物理串口读取的字节数（由主循环累加）
    vports          : VirtualPort 列表，读取各自的 written/dropped
    """
    prev_ser     = 0
    prev_written = [0] * len(vports)
    while not _stop_event.wait(timeout=1.0):
        cur_ser = ser_counter[0]
        rx = cur_ser - prev_ser
        prev_ser = cur_ser

        parts = [f"串口RX {rx:>7,} B/s"]
        for i, vp in enumerate(vports):
            w = vp.written - prev_written[i]
            prev_written[i] = vp.written
            drop_info = f"  丢弃:{vp.dropped}" if vp.dropped else ""
            parts.append(f"{vp.name} TX {w:>7,} B/s{drop_info}")

        print("\r" + "  |  ".join(parts), end="", flush=True)


# ─────────────────────────────────────────────────────────────────────────────
# 主读取 & 分发循环
# ─────────────────────────────────────────────────────────────────────────────

def run(src: str, baud: int, vports: list, chunk: int = 4096):
    print(f"[serial_splitter] 打开源串口 {src}  波特率 {baud}")
    try:
        ser = serial.Serial(src, baudrate=baud, timeout=0.1,
                            bytesize=serial.EIGHTBITS,
                            parity=serial.PARITY_NONE,
                            stopbits=serial.STOPBITS_ONE)
    except serial.SerialException as e:
        print(f"[serial_splitter] 无法打开 {src}: {e}", file=sys.stderr)
        sys.exit(1)

    print(f"[serial_splitter] 就绪，Ctrl-C 退出")
    print(f"[serial_splitter] 提示: 另开终端用 hexdump -C {vports[0].link_path} 验证数据")

    ser_counter = [0]   # 用列表以便线程共享
    stats_thread = threading.Thread(
        target=_stats_worker, args=(ser_counter, vports), daemon=True)
    stats_thread.start()

    try:
        while not _stop_event.is_set():
            try:
                data = ser.read(chunk)
            except serial.SerialException as e:
                print(f"\n[serial_splitter] 读取错误: {e}", file=sys.stderr)
                ser.close()
                time.sleep(1.0)
                try:
                    ser = serial.Serial(src, baudrate=baud, timeout=0.1)
                    print(f"[serial_splitter] 重新连接成功")
                except serial.SerialException:
                    continue

            if not data:
                continue

            ser_counter[0] += len(data)

            for vp in vports:
                vp.write(data)

    except KeyboardInterrupt:
        pass
    finally:
        print("\n[serial_splitter] 正在关闭…")
        _stop_event.set()
        ser.close()
        for vp in vports:
            vp.close()
        print("[serial_splitter] 已退出")


# ─────────────────────────────────────────────────────────────────────────────
# 入口
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="物理串口 → 两个虚拟串口（PTY）数据分流",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--src",   default="/dev/ttyACM0",  help="源串口设备")
    parser.add_argument("--baud",  default=460800, type=int, help="波特率")
    parser.add_argument("--link0", default="/tmp/vserial0", help="虚拟串口 0 的符号链接路径")
    parser.add_argument("--link1", default="/tmp/vserial1", help="虚拟串口 1 的符号链接路径")
    args = parser.parse_args()

    signal.signal(signal.SIGTERM, lambda *_: _stop_event.set())

    vports = [
        VirtualPort(args.link0, "vserial0"),
        VirtualPort(args.link1, "vserial1"),
    ]

    run(args.src, args.baud, vports)


if __name__ == "__main__":
    main()
