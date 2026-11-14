"""Windows desktop console for the Jetson dry-run container."""

import json
import math
from datetime import datetime
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

from PySide6.QtCore import QObject, QThread, QTimer, Qt, Signal, Slot
from PySide6.QtWidgets import (
    QAbstractItemView, QApplication, QFormLayout, QGroupBox, QHBoxLayout,
    QHeaderView, QLabel, QLineEdit, QMainWindow, QPlainTextEdit, QPushButton,
    QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from jetson_ssh import JetsonClient


ROOT = Path(__file__).resolve().parents[2]
POLL_MS = 4000
CONTROLLERS = ("joint_state_broadcaster", "motor_command_controller")
JOINT_FIELDS = ("position_rad", "velocity_rad_s", "effort_nm")
CONTAINER_STATES = {
    "missing": "未启动", "created": "已创建", "running": "运行中",
    "paused": "已暂停", "restarting": "正在重启", "removing": "正在移除",
    "exited": "已退出", "dead": "异常退出",
}
OPERATION_NAMES = {
    "connect": "连接", "disconnect": "断开", "start": "启动 dry-run",
    "stop": "停止 dry-run", "snapshot": "读取状态", "logs": "查看容器日志",
}


def joint_names():
    description = ROOT / "ros2_ws/src/hexapod_description/urdf/hexapod.ros2_control.xacro"
    joints = ET.parse(description).findall(".//{http://www.ros.org/wiki/xacro}hexapod_control_joint")
    names = [joint.attrib["name"] for joint in joints]
    if len(names) != 18 or len(set(names)) != 18:
        raise RuntimeError("机器人描述未定义 18 个唯一关节。")
    return names


def read_snapshot(raw, expected_names):
    snapshot = json.loads(raw)
    if not isinstance(snapshot, dict) or snapshot.get("backend") != "dry_run":
        raise ValueError("远程数据源与 dry-run 界面不符。")
    state = snapshot.get("container_state")
    ready = snapshot.get("ready")
    controllers = snapshot.get("controllers")
    joints = snapshot.get("joints")
    error = snapshot.get("error")
    if (not isinstance(state, str) or not isinstance(ready, bool)
            or not isinstance(controllers, dict) or not isinstance(joints, list)
            or (error is not None and not isinstance(error, str))):
        raise ValueError("远程状态字段不完整。")
    if state not in CONTAINER_STATES:
        raise ValueError(f"未识别的容器状态 {state}")
    positions = {}
    if ready and not error:
        if state != "running" or any(controllers.get(name) != "active" for name in CONTROLLERS):
            raise ValueError("远程就绪状态与控制器状态不一致。")
        for joint in joints:
            if not isinstance(joint, dict):
                raise ValueError("关节数据格式不完整。")
            name = joint.get("name")
            values = [joint.get(field) for field in JOINT_FIELDS]
            if (not isinstance(name, str) or name in positions or
                    any(type(value) not in (float, int) or not math.isfinite(value) for value in values)):
                raise ValueError("关节数据缺失、重复或包含无效数值。")
            positions[name] = values
        if set(positions) != set(expected_names):
            raise ValueError("远程关节名与项目描述不一致。")
    return state, controllers, positions, error


class SshWorker(QObject):
    result = Signal(str, str, str, bool)

    def __init__(self, client_factory=JetsonClient):
        super().__init__()
        self.client = client_factory()

    @Slot(str, object)
    def execute(self, operation, settings):
        try:
            if operation == "connect":
                self.client.connect(*settings)
                output = ""
            elif operation == "disconnect":
                self.client.close()
                output = ""
            else:
                output = self.client.run(operation)
        except Exception as error:
            self.result.emit(operation, "", str(error) or type(error).__name__, self.client.connected)
        else:
            self.result.emit(operation, output, "", self.client.connected)


class Desktop(QMainWindow):
    request = Signal(str, object)

    def __init__(self, worker=None, log_directory=None):
        super().__init__()
        self.names = joint_names()
        self.connected = False
        self.pending = None
        self.container_state = None
        self.snapshot_error = None
        self.closing = False
        now = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        log_directory = log_directory or ROOT / "logs/deployment/desktop"
        log_directory.mkdir(parents=True, exist_ok=True)
        self.log_path = log_directory / f"session_{now}.log"
        self.build_ui()

        self.thread = QThread(self)
        self.worker = worker or SshWorker()
        self.worker.moveToThread(self.thread)
        self.request.connect(self.worker.execute)
        self.worker.result.connect(self.finished_request)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.finished.connect(self.close)
        self.thread.start()
        self.poll = QTimer(self, interval=POLL_MS, singleShot=True)
        self.poll.timeout.connect(lambda: self.dispatch("snapshot"))
        self.append_log("界面已启动")
        self.update_buttons()

    def build_ui(self):
        self.setWindowTitle("六足机器人 · Dry-run 控制台")
        available = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1100, available.width() - 24), min(760, available.height() - 32))
        self.setMinimumSize(840, 620)
        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(20, 16, 20, 14)
        layout.setSpacing(12)
        self.setCentralWidget(content)

        title = QLabel("六足机器人  /  部署控制台")
        title.setStyleSheet("font-size: 24px; font-weight: 650; color: #17304a")
        layout.addWidget(title)
        scope = QLabel("DRY-RUN · ROS 关节命令回显   |   IMU、姿态、温度及真实电机反馈：未接入")
        scope.setStyleSheet("padding: 8px; background: #dceaf7; color: #163b63; border-radius: 4px")
        layout.addWidget(scope)

        connection = QHBoxLayout()
        self.host = QLineEdit("192.168.31.84")
        self.username = QLineEdit("robot")
        self.password = QLineEdit()
        self.password.setEchoMode(QLineEdit.EchoMode.Password)
        self.password.setPlaceholderText("密码或使用本机 SSH 密钥")
        self.password.returnPressed.connect(self.connect_clicked)
        for label, field, stretch in (("主机", self.host, 2), ("用户", self.username, 1),
                                      ("密码", self.password, 2)):
            connection.addWidget(QLabel(label))
            connection.addWidget(field, stretch)
        self.connect_button = QPushButton("连接")
        self.connect_button.clicked.connect(self.connect_clicked)
        self.disconnect_button = QPushButton("断开")
        self.disconnect_button.clicked.connect(lambda: self.dispatch("disconnect"))
        connection.addWidget(self.connect_button)
        connection.addWidget(self.disconnect_button)
        layout.addLayout(connection)

        operations = QHBoxLayout()
        self.buttons = {}
        for operation, label in (("start", "启动 dry-run"), ("stop", "停止 dry-run"),
                                 ("snapshot", "刷新状态"), ("logs", "查看容器日志")):
            button = QPushButton(label)
            button.clicked.connect(lambda _checked=False, op=operation: self.dispatch(op))
            operations.addWidget(button)
            self.buttons[operation] = button
        operations.addStretch()
        layout.addLayout(operations)

        self.status = QLabel("未连接")
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        self.status.setStyleSheet("padding: 7px; font-weight: 600; background: #eef2f6")
        layout.addWidget(self.status)

        split = QSplitter()
        table_box = QGroupBox("18 关节 · 回显快照")
        table_layout = QVBoxLayout(table_box)
        self.table = QTableWidget(18, 4)
        self.table.setHorizontalHeaderLabels(["关节", "位置 (rad)", "速度 (rad/s)", "力矩 (N·m)"])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(20)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        for row, name in enumerate(self.names):
            self.table.setItem(row, 0, QTableWidgetItem(name))
            for column in range(1, 4):
                self.table.setItem(row, column, QTableWidgetItem("—"))
        table_layout.addWidget(self.table)
        split.addWidget(table_box)

        side = QWidget()
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(8, 0, 0, 0)
        controller_box = QGroupBox("控制器状态")
        controller_form = QFormLayout(controller_box)
        self.controller_labels = {}
        for name in CONTROLLERS:
            label = QLabel("—")
            label.setTextFormat(Qt.TextFormat.PlainText)
            controller_form.addRow(name, label)
            self.controller_labels[name] = label
        side_layout.addWidget(controller_box)
        log_box = QGroupBox("会话与容器日志")
        log_layout = QVBoxLayout(log_box)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(2000)
        log_layout.addWidget(self.log)
        side_layout.addWidget(log_box, 1)
        split.addWidget(side)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        layout.addWidget(split, 1)
        log_label = QLabel(f"本机会话日志  {self.log_path}")
        log_label.setWordWrap(True)
        layout.addWidget(log_label)

    def append_log(self, message):
        entry = f"[{datetime.now().astimezone().isoformat(timespec='seconds')}] {message}"
        self.log.appendPlainText(entry)
        try:
            with self.log_path.open("a", encoding="utf-8") as file:
                file.write(entry + "\n")
        except OSError as error:
            self.log.appendPlainText(f"本机会话日志写入失败  {error}")

    def set_rows(self, positions=None, controllers=None):
        positions = positions or {}
        controllers = controllers or {}
        for row, name in enumerate(self.names):
            values = positions.get(name)
            for index in range(3):
                self.table.item(row, index + 1).setText(f"{values[index]:.4f}" if values else "—")
        for name, label in self.controller_labels.items():
            label.setText(str(controllers.get(name, "—")))

    def update_buttons(self):
        idle = self.pending is None and not self.closing
        self.connect_button.setEnabled(idle and not self.connected)
        self.disconnect_button.setEnabled(idle and self.connected)
        for field in (self.host, self.username, self.password):
            field.setEnabled(idle and not self.connected)
        remote_idle = idle and self.connected
        self.buttons["snapshot"].setEnabled(remote_idle)
        self.buttons["start"].setEnabled(remote_idle and self.container_state == "missing")
        has_container = self.container_state not in (None, "missing")
        for operation in ("stop", "logs"):
            self.buttons[operation].setEnabled(remote_idle and has_container)

    def connect_clicked(self):
        host = self.host.text().strip()
        username = self.username.text().strip()
        if (not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]*", host)
                or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*", username)):
            self.status.setText("请输入有效的 SSH 主机地址和用户名。")
            return
        password = self.password.text()
        self.password.clear()
        self.dispatch("connect", (host, username, password))

    def dispatch(self, operation, settings=None):
        if self.pending is not None:
            return
        self.poll.stop()
        self.pending = operation
        if operation == "snapshot":
            self.status.setText("正在刷新，表格显示上次收到的快照。")
        else:
            self.append_log(OPERATION_NAMES[operation])
            self.status.setText(f"正在{OPERATION_NAMES[operation]}…")
            if operation in ("connect", "disconnect", "start", "stop"):
                self.set_rows()
        self.update_buttons()
        self.request.emit(operation, settings)

    @Slot(str, str, str, bool)
    def finished_request(self, operation, output, error, connected):
        self.pending = None
        self.connected = connected
        if self.closing:
            if operation == "disconnect":
                self.thread.quit()
            else:
                self.dispatch("disconnect")
            return

        if operation != "disconnect" and not connected and not error:
            error = "SSH 会话已断开，请重新连接。"
        if operation == "snapshot" and not error:
            try:
                self.show_snapshot(output)
            except (ValueError, TypeError, OverflowError) as exc:
                error = f"状态读取失败  {exc}"
        if error:
            if operation != "snapshot" or error != self.snapshot_error:
                self.append_log(f"{OPERATION_NAMES[operation]}失败  {error}")
            self.snapshot_error = error
            self.container_state = None
            self.set_rows()
            brief = " ".join(error.split())[:180]
            self.status.setText(f"{'状态不可用' if connected else 'SSH 未连接'}  ·  {brief}")
        elif operation == "disconnect":
            self.container_state = None
            self.snapshot_error = None
            self.set_rows()
            self.status.setText("已断开 SSH")
            self.append_log("SSH 已断开")
        elif operation in ("connect", "start", "stop", "logs"):
            self.append_log(output or f"{OPERATION_NAMES[operation]}完成")
            self.dispatch("snapshot")
            return

        self.update_buttons()
        if connected:
            self.poll.start()

    def show_snapshot(self, output):
        state, controllers, positions, error = read_snapshot(output, self.names)
        if state != self.container_state:
            self.append_log(f"容器{CONTAINER_STATES[state]}")
        self.container_state = state
        self.set_rows(positions, controllers)
        detail = " ".join(error.split())[:180] if error else (
            "已读取 18 关节" if positions else "等待 dry-run 数据"
        )
        self.status.setText(
            f"SSH 已连接  ·  容器{CONTAINER_STATES[state]}  ·  {detail}"
            f"  ·  {datetime.now().astimezone().strftime('%H:%M:%S')}"
        )
        if error and error != self.snapshot_error:
            self.append_log(f"状态异常  {error}")
        if not error and self.snapshot_error:
            self.append_log("状态查询恢复")
        self.snapshot_error = error

    def closeEvent(self, event):
        if not self.thread.isRunning():
            event.accept()
            return
        event.ignore()
        self.closing = True
        self.poll.stop()
        self.update_buttons()
        if self.pending is None:
            self.dispatch("disconnect")
        else:
            self.status.setText("正在关闭，等待当前 SSH 请求结束。")


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = Desktop()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
