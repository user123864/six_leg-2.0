#!/usr/bin/env python3
"""
NavAll 消息实时可视化脚本

订阅 ROS2 nav_all 话题（yesense_interface/NavAll），通过内置 HTTP 服务 + SSE
在浏览器中实时绘制各分类数据的曲线图。

用法:
    python3 navall_visualizer.py [--port 8080] [--topic nav_all] [--max-points 500]

打开浏览器访问: http://localhost:8080
"""

import argparse
import json
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import rclpy
from rclpy.node import Node
from yesense_interface.msg import NavAll

# ─────────────────────────────────────────────────────────────────────────────
# 全局状态（SSE 客户端列表）
# ─────────────────────────────────────────────────────────────────────────────

_sse_clients: list = []           # list[queue.Queue]
_clients_lock = threading.Lock()

# 推送频率限制（最大 30 Hz）
_MIN_INTERVAL = 1.0 / 30.0
_last_push_time = 0.0
_push_lock = threading.Lock()

# ─────────────────────────────────────────────────────────────────────────────
# 分类定义：key -> (标签, [(字段名, 显示颜色), ...])
# ─────────────────────────────────────────────────────────────────────────────

CATEGORIES = {
    "acc":      ("加速度 Acc (m/s²)",         [("x", "#e74c3c"), ("y", "#2ecc71"), ("z", "#3498db")]),
    "gyro":     ("角速度 Gyro (deg/s)",        [("x", "#e74c3c"), ("y", "#2ecc71"), ("z", "#3498db")]),
    "euler":    ("欧拉角 Euler (°)",           [("pitch", "#e74c3c"), ("roll", "#2ecc71"), ("yaw", "#3498db")]),
    "quat":     ("四元数 Quaternion",          [("q0", "#e74c3c"), ("q1", "#2ecc71"), ("q2", "#3498db"), ("q3", "#f39c12")]),
    "temp":     ("传感器温度 Temp (°C)",       [("temp", "#e74c3c")]),
    "pos":      ("位置 Position",              [("longitude", "#e74c3c"), ("latitude", "#2ecc71"), ("altitude", "#3498db")]),
    "status":   ("导航状态 Status",            [("fusion_status", "#e74c3c"), ("gnss_status", "#2ecc71")]),
    "vel":      ("速度 Velocity (m/s)",        [("vel_e", "#e74c3c"), ("vel_n", "#2ecc71"), ("vel_u", "#3498db")]),
    "pressure": ("气压 Pressure",             [("val", "#9b59b6")]),
    "tid":      ("时间戳 TID",                 [("tid", "#1abc9c")]),
}

# ─────────────────────────────────────────────────────────────────────────────
# HTML 前端页面
# ─────────────────────────────────────────────────────────────────────────────

def _build_html(max_points: int) -> str:
    cat_buttons = "\n".join(
        f'<button class="cat-btn" data-cat="{key}" title="{label}">{key.upper()}</button>'
        for key, (label, _) in CATEGORIES.items()
    )

    cat_meta_js = json.dumps({
        key: {"label": label, "fields": [{"name": f, "color": c} for f, c in fields]}
        for key, (label, fields) in CATEGORIES.items()
    }, ensure_ascii=False)

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>NavAll 实时可视化</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4.4.0/dist/chart.umd.min.js"></script>
<style>
  *, *::before, *::after {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    font-family: "Segoe UI", "Microsoft YaHei", sans-serif;
    background: #1a1a2e;
    color: #e0e0e0;
    display: flex;
    flex-direction: column;
    height: 100vh;
    overflow: hidden;
  }}
  /* ─── 顶栏 ─── */
  header {{
    background: #16213e;
    padding: 10px 18px;
    display: flex;
    align-items: center;
    gap: 12px;
    border-bottom: 1px solid #0f3460;
    flex-shrink: 0;
  }}
  header h1 {{ font-size: 1.1rem; font-weight: 600; color: #4ecca3; white-space: nowrap; }}
  .status-dot {{
    width: 10px; height: 10px; border-radius: 50%;
    background: #555; flex-shrink: 0;
    transition: background 0.4s;
  }}
  .status-dot.connected {{ background: #2ecc71; box-shadow: 0 0 6px #2ecc71; }}
  #status-text {{ font-size: 0.8rem; color: #aaa; }}
  #freq-text {{ font-size: 0.8rem; color: #4ecca3; margin-left: auto; }}
  /* ─── 分类菜单 ─── */
  nav {{
    background: #16213e;
    padding: 8px 18px;
    display: flex;
    gap: 8px;
    flex-wrap: wrap;
    border-bottom: 1px solid #0f3460;
    flex-shrink: 0;
  }}
  .cat-btn {{
    padding: 6px 16px;
    border: 1px solid #0f3460;
    border-radius: 20px;
    background: #1a1a2e;
    color: #ccc;
    cursor: pointer;
    font-size: 0.82rem;
    font-weight: 600;
    letter-spacing: 0.04em;
    transition: all 0.2s;
  }}
  .cat-btn:hover {{ background: #0f3460; color: #fff; }}
  .cat-btn.active {{
    background: #4ecca3;
    color: #1a1a2e;
    border-color: #4ecca3;
    box-shadow: 0 0 8px #4ecca3aa;
  }}
  /* ─── 主内容区 ─── */
  main {{
    flex: 1;
    display: flex;
    flex-direction: column;
    padding: 14px 18px 10px;
    min-height: 0;
  }}
  #chart-title {{
    font-size: 0.95rem;
    color: #4ecca3;
    margin-bottom: 8px;
    font-weight: 600;
    flex-shrink: 0;
  }}
  .chart-wrap {{
    flex: 1;
    position: relative;
    min-height: 0;
  }}
  canvas {{ display: block; }}
  /* ─── 数值表格 ─── */
  #value-table {{
    display: flex;
    gap: 12px;
    flex-wrap: wrap;
    padding: 8px 0 2px;
    flex-shrink: 0;
  }}
  .val-card {{
    background: #16213e;
    border: 1px solid #0f3460;
    border-radius: 8px;
    padding: 6px 14px;
    min-width: 110px;
    text-align: center;
  }}
  .val-card .val-name {{ font-size: 0.72rem; color: #aaa; }}
  .val-card .val-num  {{ font-size: 1.1rem; font-weight: 700; font-family: monospace; }}
</style>
</head>
<body>
<header>
  <div class="status-dot" id="dot"></div>
  <h1>NavAll 实时可视化</h1>
  <span id="status-text">连接中…</span>
  <span id="freq-text">-- Hz</span>
</header>
<nav id="cat-nav">{cat_buttons}</nav>
<main>
  <div id="chart-title">请选择上方分类</div>
  <div class="chart-wrap"><canvas id="chart"></canvas></div>
  <div id="value-table"></div>
</main>

<script>
// ── 分类元数据 ──────────────────────────────────────────────────────────────
const CAT_META = {cat_meta_js};
const MAX_POINTS = {max_points};

// ── 环形时间轴标签数组 ──────────────────────────────────────────────────────
let timeLabels = new Array(MAX_POINTS).fill('');

// ── 每个字段的环形数据缓冲区 ───────────────────────────────────────────────
// buffers[cat][field] = Float32Array(MAX_POINTS)
const buffers = {{}};
for (const [cat, meta] of Object.entries(CAT_META)) {{
  buffers[cat] = {{}};
  for (const f of meta.fields) {{
    buffers[cat][f.name] = new Array(MAX_POINTS).fill(null);
  }}
}}

let writeIdx = 0;       // 环形写指针
let currentCat = null;  // 当前显示的分类

// ── Chart.js 初始化 ─────────────────────────────────────────────────────────
const ctx = document.getElementById('chart').getContext('2d');
const chart = new Chart(ctx, {{
  type: 'line',
  data: {{ labels: timeLabels, datasets: [] }},
  options: {{
    animation: false,
    responsive: true,
    maintainAspectRatio: false,
    interaction: {{ mode: 'index', intersect: false }},
    plugins: {{
      legend: {{
        labels: {{ color: '#ccc', font: {{ size: 12 }} }}
      }},
      tooltip: {{
        backgroundColor: '#16213ecc',
        titleColor: '#4ecca3',
        bodyColor: '#eee',
      }}
    }},
    scales: {{
      x: {{
        ticks: {{ color: '#888', maxTicksLimit: 8, maxRotation: 0 }},
        grid:  {{ color: '#ffffff0d' }},
      }},
      y: {{
        ticks: {{ color: '#888' }},
        grid:  {{ color: '#ffffff12' }},
      }}
    }}
  }}
}});

// ── 切换分类 ────────────────────────────────────────────────────────────────
function selectCategory(cat) {{
  currentCat = cat;
  const meta = CAT_META[cat];

  // 按钮样式
  document.querySelectorAll('.cat-btn').forEach(b => {{
    b.classList.toggle('active', b.dataset.cat === cat);
  }});

  // 标题
  document.getElementById('chart-title').textContent = meta.label;

  // 重建数据集
  chart.data.datasets = meta.fields.map(f => ({{
    label: f.name,
    data: buffers[cat][f.name],
    borderColor: f.color,
    backgroundColor: f.color + '22',
    borderWidth: 1.5,
    pointRadius: 0,
    tension: 0.2,
  }}));
  chart.update('none');

  // 重建数值卡片
  const table = document.getElementById('value-table');
  table.innerHTML = '';
  meta.fields.forEach(f => {{
    const card = document.createElement('div');
    card.className = 'val-card';
    card.innerHTML = `<div class="val-name">${{f.name}}</div>
      <div class="val-num" id="v-${{cat}}-${{f.name}}" style="color:${{f.color}}">--</div>`;
    table.appendChild(card);
  }});
}}

// 默认选中第一个分类
selectCategory(Object.keys(CAT_META)[0]);

// 所有按钮绑定事件
document.querySelectorAll('.cat-btn').forEach(btn => {{
  btn.addEventListener('click', () => selectCategory(btn.dataset.cat));
}});

// ── 频率统计 ────────────────────────────────────────────────────────────────
let msgTimes = [];
function updateFreq() {{
  const now = performance.now();
  msgTimes.push(now);
  const cutoff = now - 3000;
  while (msgTimes.length && msgTimes[0] < cutoff) msgTimes.shift();
  const hz = msgTimes.length / 3.0;
  document.getElementById('freq-text').textContent = hz.toFixed(1) + ' Hz';
}}

// ── SSE 数据接收 ─────────────────────────────────────────────────────────────
const dot        = document.getElementById('dot');
const statusText = document.getElementById('status-text');

function connect() {{
  const es = new EventSource('/events');

  es.onopen = () => {{
    dot.classList.add('connected');
    statusText.textContent = '已连接';
  }};

  es.onmessage = (e) => {{
    let pkt;
    try {{ pkt = JSON.parse(e.data); }} catch {{ return; }}
    updateFreq();

    // 写入环形缓冲
    const t = pkt.t !== undefined ? pkt.t.toFixed(3) : '';
    timeLabels[writeIdx] = t;

    for (const cat of Object.keys(CAT_META)) {{
      if (!(cat in pkt)) continue;
      for (const [field, val] of Object.entries(pkt[cat])) {{
        if (buffers[cat][field] !== undefined) {{
          buffers[cat][field][writeIdx] = val;
        }}
      }}
    }}

    writeIdx = (writeIdx + 1) % MAX_POINTS;

    // 将环形缓冲重排为线性顺序（Chart.js 不直接支持环形）
    const ordered = (arr) => arr.slice(writeIdx).concat(arr.slice(0, writeIdx));

    chart.data.labels = ordered(timeLabels);
    if (currentCat) {{
      chart.data.datasets.forEach(ds => {{
        ds.data = ordered(buffers[currentCat][ds.label]);
      }});
      chart.update('none');

      // 更新数值卡片（取最新值）
      const latestIdx = (writeIdx - 1 + MAX_POINTS) % MAX_POINTS;
      const meta = CAT_META[currentCat];
      meta.fields.forEach(f => {{
        const el = document.getElementById(`v-${{currentCat}}-${{f.name}}`);
        if (el) {{
          const v = buffers[currentCat][f.name][latestIdx];
          el.textContent = (v === null || v === undefined) ? '--' : (+v).toFixed(4);
        }}
      }});
    }}
  }};

  es.onerror = () => {{
    dot.classList.remove('connected');
    statusText.textContent = '连接断开，重连中…';
    es.close();
    setTimeout(connect, 2000);
  }};
}}

connect();
</script>
</body>
</html>
"""


# ─────────────────────────────────────────────────────────────────────────────
# HTTP 处理器
# ─────────────────────────────────────────────────────────────────────────────

_html_cache: str = ""


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # 静默 HTTP 日志

    def do_GET(self):
        if self.path == "/events":
            self._handle_sse()
        elif self.path in ("/", "/index.html"):
            self._handle_page()
        else:
            self.send_error(404)

    def _handle_page(self):
        body = _html_cache.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _handle_sse(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Accel-Buffering", "no")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()

        q: queue.Queue = queue.Queue(maxsize=60)
        with _clients_lock:
            _sse_clients.append(q)

        try:
            while True:
                try:
                    payload = q.get(timeout=10)
                except queue.Empty:
                    # 心跳
                    self.wfile.write(b": keep-alive\n\n")
                    self.wfile.flush()
                    continue
                msg = f"data: {payload}\n\n".encode("utf-8")
                self.wfile.write(msg)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            with _clients_lock:
                if q in _sse_clients:
                    _sse_clients.remove(q)


# ─────────────────────────────────────────────────────────────────────────────
# ROS2 节点
# ─────────────────────────────────────────────────────────────────────────────

class NavAllVisualizer(Node):
    def __init__(self, topic: str, node_name: str = "navall_visualizer"):
        super().__init__(node_name)
        self._t0 = time.monotonic()
        self.create_subscription(NavAll, topic, self._cb, 10)
        self.get_logger().info(f"订阅话题: {topic}")

    def _cb(self, msg: NavAll):
        global _last_push_time

        now = time.monotonic()
        with _push_lock:
            if now - _last_push_time < _MIN_INTERVAL:
                return
            _last_push_time = now

        t = now - self._t0

        pkt = {
            "t": round(t, 3),
            "acc":      {"x": msg.acc.x,      "y": msg.acc.y,      "z": msg.acc.z},
            "gyro":     {"x": msg.gyro.x,     "y": msg.gyro.y,     "z": msg.gyro.z},
            "euler":    {"pitch": msg.euler.pitch, "roll": msg.euler.roll, "yaw": msg.euler.yaw},
            "quat":     {"q0": msg.quat.q0,   "q1": msg.quat.q1,   "q2": msg.quat.q2, "q3": msg.quat.q3},
            "temp":     {"temp": msg.temp.temp},
            "pos":      {"longitude": msg.pos.longitude, "latitude": msg.pos.latitude, "altitude": msg.pos.altitude},
            "status":   {"fusion_status": msg.status.fusion_status, "gnss_status": msg.status.gnss_status},
            "vel":      {"vel_e": msg.vel.vel_e, "vel_n": msg.vel.vel_n, "vel_u": msg.vel.vel_u},
            "pressure": {"val": msg.pressure.val},
            "tid":      {"tid": msg.tid.tid},
        }

        payload = json.dumps(pkt, ensure_ascii=False)
        with _clients_lock:
            for q in list(_sse_clients):
                try:
                    q.put_nowait(payload)
                except queue.Full:
                    pass  # 丢弃慢速客户端的帧


# ─────────────────────────────────────────────────────────────────────────────
# 入口
# ─────────────────────────────────────────────────────────────────────────────

def main():
    global _html_cache

    parser = argparse.ArgumentParser(description="NavAll 实时可视化")
    parser.add_argument("--port",       type=int, default=8080,     help="HTTP 端口（默认 8080）")
    parser.add_argument("--topic",      type=str, default="nav_all", help="ROS2 话题名（默认 nav_all）")
    parser.add_argument("--max-points", type=int, default=500,      help="图表最多显示的历史点数（默认 500）")
    args, ros_args = parser.parse_known_args()

    _html_cache = _build_html(args.max_points)

    # ── 启动 HTTP 服务器（后台线程）────────────────────────────────────────
    HTTPServer.allow_reuse_address = True
    server = HTTPServer(("0.0.0.0", args.port), _Handler)
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()
    print(f"[navall_visualizer] 浏览器访问: http://localhost:{args.port}", flush=True)

    # ── 启动 ROS2 节点 ───────────────────────────────────────────────────────
    node_name = f"navall_visualizer_{args.port}"
    rclpy.init(args=ros_args if ros_args else None)
    node = NavAllVisualizer(args.topic, node_name)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[navall_visualizer] 退出", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        server.shutdown()


if __name__ == "__main__":
    main()
