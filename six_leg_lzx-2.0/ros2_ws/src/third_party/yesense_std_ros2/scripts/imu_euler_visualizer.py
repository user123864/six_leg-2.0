#!/usr/bin/env python3
"""
IMU 欧拉角实时可视化脚本
订阅 /imu_data_ros 话题，将四元数转换为翻滚角、俯仰角、航向角（度），
并通过内置 HTTP 服务 + SSE 在浏览器中实时绘制曲线图。

用法:
    python3 imu_euler_visualizer.py [--port 8080]

打开浏览器访问: http://localhost:8080
"""

import argparse
import json
import math
import queue
import socketserver
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

# ─────────────────────────────────────────────────────────────────────────────
# 全局状态
# ─────────────────────────────────────────────────────────────────────────────

# 每个 SSE 客户端持有一个独立的队列，由 _clients_lock 保护
_sse_clients: list = []
_clients_lock = threading.Lock()

# 限制推送帧率（最大 30 Hz），避免前端过载
_MIN_INTERVAL = 1.0 / 30.0
_last_push_time = 0.0
_push_lock = threading.Lock()


# ─────────────────────────────────────────────────────────────────────────────
# 工具函数
# ─────────────────────────────────────────────────────────────────────────────

def quaternion_to_euler_deg(x: float, y: float, z: float, w: float):
    """
    四元数（ZYX 旋转顺序）→ 欧拉角（单位：度）
    返回: (roll, pitch, yaw)
        roll  ∈ [-180, 180]  — 绕 X 轴，翻滚角
        pitch ∈ [-90,  90]   — 绕 Y 轴，俯仰角
        yaw   ∈ [-180, 180]  — 绕 Z 轴，航向角
    """
    # 翻滚角 Roll
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # 俯仰角 Pitch（裁剪防止万向节锁造成数值越界）
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    # 航向角 Yaw
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _broadcast(data: dict):
    """向所有已连接的 SSE 客户端广播一帧数据（非阻塞，跳过慢客户端）。"""
    with _clients_lock:
        for q in _sse_clients:
            try:
                q.put_nowait(data)
            except queue.Full:
                pass  # 客户端消费过慢，丢弃本帧


# ─────────────────────────────────────────────────────────────────────────────
# ROS 2 节点
# ─────────────────────────────────────────────────────────────────────────────

class ImuEulerNode(Node):
    def __init__(self):
        super().__init__('imu_euler_visualizer')
        self._start_time = time.time()
        self.create_subscription(Imu, '/imu_data_ros', self._imu_cb, 10)
        self.get_logger().info(
            'IMU 欧拉角可视化节点已启动，请在浏览器打开 http://localhost:8080'
        )

    def _imu_cb(self, msg: Imu):
        global _last_push_time

        now = time.time()
        with _push_lock:
            if now - _last_push_time < _MIN_INTERVAL:
                return  # 限速
            _last_push_time = now

        roll, pitch, yaw = quaternion_to_euler_deg(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )

        _broadcast({
            'time':  round(now - self._start_time, 3),
            'roll':  round(roll,  3),
            'pitch': round(pitch, 3),
            'yaw':   round(yaw,   3),
        })


# ─────────────────────────────────────────────────────────────────────────────
# 前端页面（内嵌 HTML）
# ─────────────────────────────────────────────────────────────────────────────

_HTML = """\
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>IMU 欧拉角实时曲线</title>
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }
  body   { background: #0f1117; color: #e0e0e0; font-family: 'Segoe UI', Arial, sans-serif; padding: 16px; }
  h1     { text-align: center; font-size: 1.35rem; color: #58d8ff; margin-bottom: 16px; letter-spacing: .06em; }
  .cards { display: flex; gap: 12px; justify-content: center; flex-wrap: wrap; margin-bottom: 16px; }
  .card  { background: #1a1f2e; border-radius: 10px; padding: 12px 28px; text-align: center; min-width: 148px; }
  .card .lbl { font-size: .73rem; color: #777; text-transform: uppercase; letter-spacing: .1em; }
  .card .val { font-size: 2rem; font-weight: 700; margin-top: 4px; }
  #roll-v  { color: #ff6384; }
  #pitch-v { color: #36a2eb; }
  #yaw-v   { color: #4bc0c0; }
  .chart-wrap { background: #1a1f2e; border-radius: 10px; padding: 12px; }
  .footer { text-align: center; font-size: .72rem; color: #444; margin-top: 8px; }
  #dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%;
         background: #444; margin-right: 6px; vertical-align: middle; transition: background .3s; }
  #dot.ok { background: #4caf50; animation: blink 1.2s step-start infinite; }
  @keyframes blink { 50% { opacity: 0; } }
</style>
</head>
<body>
<h1>IMU 欧拉角实时曲线</h1>

<div class="cards">
  <div class="card">
    <div class="lbl">翻滚角 Roll</div>
    <div class="val" id="roll-v">—</div>
  </div>
  <div class="card">
    <div class="lbl">俯仰角 Pitch</div>
    <div class="val" id="pitch-v">—</div>
  </div>
  <div class="card">
    <div class="lbl">航向角 Yaw</div>
    <div class="val" id="yaw-v">—</div>
  </div>
</div>

<div class="chart-wrap">
  <canvas id="chart"></canvas>
</div>

<div class="footer">
  <span id="dot"></span><span id="stxt">连接中…</span>
</div>

<script src="https://cdn.jsdelivr.net/npm/chart.js@4.4.3/dist/chart.umd.min.js"></script>
<script>
'use strict';
const MAX_PTS = 300;

const chart = new Chart(document.getElementById('chart').getContext('2d'), {
  type: 'line',
  data: {
    labels: [],
    datasets: [
      { label: '翻滚角 Roll (°)',  data: [], borderColor: '#ff6384', backgroundColor: 'transparent', tension: .1, pointRadius: 0, borderWidth: 1.8 },
      { label: '俯仰角 Pitch (°)', data: [], borderColor: '#36a2eb', backgroundColor: 'transparent', tension: .1, pointRadius: 0, borderWidth: 1.8 },
      { label: '航向角 Yaw (°)',   data: [], borderColor: '#4bc0c0', backgroundColor: 'transparent', tension: .1, pointRadius: 0, borderWidth: 1.8 },
    ]
  },
  options: {
    animation: false,
    responsive: true,
    interaction: { mode: 'index', intersect: false },
    scales: {
      x: {
        title: { display: true, text: '时间 (s)', color: '#888' },
        ticks:  { color: '#888', maxTicksLimit: 10, maxRotation: 0 },
        grid:   { color: '#222' }
      },
      y: {
        title: { display: true, text: '角度 (°)', color: '#888' },
        ticks:  { color: '#888' },
        grid:   { color: '#222' },
        suggestedMin: -180,
        suggestedMax:  180
      }
    },
    plugins: {
      legend:  { labels: { color: '#ccc', boxWidth: 14 } },
      tooltip: { titleColor: '#ccc', bodyColor: '#aaa' }
    }
  }
});

const rollEl  = document.getElementById('roll-v');
const pitchEl = document.getElementById('pitch-v');
const yawEl   = document.getElementById('yaw-v');
const dot     = document.getElementById('dot');
const stxt    = document.getElementById('stxt');

const es = new EventSource('/stream');

es.onopen = () => {
  dot.className = 'ok';
  stxt.textContent = '已连接';
};

es.onmessage = (e) => {
  const d = JSON.parse(e.data);
  const t = d.time.toFixed(1);

  chart.data.labels.push(t);
  chart.data.datasets[0].data.push(d.roll);
  chart.data.datasets[1].data.push(d.pitch);
  chart.data.datasets[2].data.push(d.yaw);

  if (chart.data.labels.length > MAX_PTS) {
    chart.data.labels.shift();
    chart.data.datasets.forEach(ds => ds.data.shift());
  }

  chart.update('none');

  rollEl.textContent  = d.roll.toFixed(2)  + '°';
  pitchEl.textContent = d.pitch.toFixed(2) + '°';
  yawEl.textContent   = d.yaw.toFixed(2)   + '°';
  stxt.textContent    = '已连接 | t = ' + t + ' s';
};

es.onerror = () => {
  dot.className = '';
  stxt.textContent = '连接中断，正在重连…';
};
</script>
</body>
</html>
"""

# ─────────────────────────────────────────────────────────────────────────────
# HTTP / SSE 服务器
# ─────────────────────────────────────────────────────────────────────────────

_HTML_BYTES = _HTML.encode('utf-8')


class _Handler(BaseHTTPRequestHandler):
    """极简 HTTP 处理器：提供 HTML 主页和 SSE 数据流。"""

    def log_message(self, fmt, *args):
        pass  # 静默请求日志，不干扰 ROS 日志输出

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(_HTML_BYTES)))
            self.end_headers()
            self.wfile.write(_HTML_BYTES)

        elif self.path == '/stream':
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Connection', 'keep-alive')
            self.send_header('X-Accel-Buffering', 'no')
            self.end_headers()

            client_q: queue.Queue = queue.Queue(maxsize=60)
            with _clients_lock:
                _sse_clients.append(client_q)

            try:
                while True:
                    try:
                        data = client_q.get(timeout=5.0)
                        wire = ('data: ' + json.dumps(data) + '\n\n').encode()
                        self.wfile.write(wire)
                        self.wfile.flush()
                    except queue.Empty:
                        # 发送注释行保持长连接不被代理/浏览器断开
                        self.wfile.write(b': ping\n\n')
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                with _clients_lock:
                    _sse_clients.remove(client_q)

        else:
            self.send_response(404)
            self.end_headers()


class _ThreadedHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    """每个连接分配独立线程，支持多个浏览器标签同时访问。"""
    daemon_threads = True
    allow_reuse_address = True


# ─────────────────────────────────────────────────────────────────────────────
# 程序入口
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description='IMU 欧拉角实时可视化')
    parser.add_argument('--port', type=int, default=8080,
                        help='HTTP 服务监听端口（默认 8080）')
    args, _ = parser.parse_known_args()

    # 初始化 ROS 2
    rclpy.init(args=sys.argv)
    node = ImuEulerNode()

    # ROS 2 spin 在后台守护线程中运行
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    # HTTP 服务在主线程中运行
    server = _ThreadedHTTPServer(('0.0.0.0', args.port), _Handler)
    print(f'[IMU Visualizer] 服务已启动 → http://localhost:{args.port}')
    print('[IMU Visualizer] 按 Ctrl+C 退出')

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\n[IMU Visualizer] 正在退出…')
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
