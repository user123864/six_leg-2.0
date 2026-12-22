"""Persistent SSH connection to the Jetson deployment workspace."""

import math
import json
import secrets
import struct
from pathlib import Path
import re
from shlex import quote
from threading import Event, Timer
import time

import paramiko


REMOTE_DIRECTORY = "hexapod_platform_dryrun/20261108_stage_a"
CALIBRATION_DIRECTORY = "hexapod_platform_docker/20261201_noimu"
MOTOR_OPERATIONS = {
    "motor_snapshot": "snapshot",
    "motor_enable": "enable",
    "motor_disable": "disable",
    "motor_preview": "preview",
    "motor_jog": "jog",
}
ESTOP_OPERATIONS = {"software_estop_stop": "stop", "software_estop_reset": "reset",
                    "software_estop_status": "status"}
SESSION_OPERATIONS = {"motor_session_prepare": "prepare", "motor_session_start": "start",
                      "leg_session_prepare":"leg_prepare","leg_session_start":"leg_start",
                      "leg_session_preview":"leg_preview","body_session_preview":"body_preview",
                      "body_session_prepare":"body_prepare","body_session_start":"body_start"}
TIMEOUT_SECONDS = {
    "start": 20, "stop": 45, "snapshot": 20, "logs": 15,
    **dict.fromkeys(MOTOR_OPERATIONS, 20),
    **dict.fromkeys(ESTOP_OPERATIONS, 6),
    **dict.fromkeys(SESSION_OPERATIONS, 4),
}
MAX_OUTPUT_BYTES = 1024 * 1024


def remote_command(operation, settings=None):
    if operation not in TIMEOUT_SECONDS:
        raise ValueError("Unknown desktop operation")
    if operation in ESTOP_OPERATIONS:
        return (f"cd {quote(CALIBRATION_DIRECTORY)} && bash scripts/deployment/estop.sh "
                + ESTOP_OPERATIONS[operation])
    if operation == "motor_snapshot":
        return (f"cd {quote(CALIBRATION_DIRECTORY)} && sudo -n python3 "
                "scripts/deployment/desktop_motor_snapshot.py --config config/lowids-20261201/motors.yaml")
    if operation not in MOTOR_OPERATIONS:
        args = ["scripts/deployment/dryrun.sh", operation]
    else:
        args = ["scripts/deployment/motor.sh", MOTOR_OPERATIONS[operation]]
        if operation != "motor_snapshot":
            joint = settings[0]
            if not re.fullmatch(r"(lf|lm|lr|rf|rm|rr)_(coxa|femur|tibia)_joint", joint):
                raise ValueError("无效的关节名。")
            args.append(joint)
            if operation in ("motor_preview", "motor_jog"):
                delta = settings[1]
                if not math.isfinite(delta) or not 0 < abs(delta) <= 2:
                    raise ValueError("位移必须在 ±2° 内且非零。")
                args.append(f"--delta-deg={delta:g}")
    return f"cd {quote(REMOTE_DIRECTORY)} && bash " + " ".join(map(quote, args))


class JetsonClient:
    def __init__(self):
        self.client = None
        self.owner = secrets.token_hex(16)
        self.run_id = None
        self.backend_seen = False

    def backend_request(self, operation, settings=None):
        if not self.connected:
            raise RuntimeError("SSH 未连接")
        payload={"operation":operation,"owner":self.owner,"run_id":self.run_id}
        if settings:
            payload.update(settings)
        raw=json.dumps(payload,allow_nan=False).encode()
        channel=self.client.get_transport().open_channel("direct-tcpip",("127.0.0.1",8768),("127.0.0.1",0),timeout=2.)
        deadline=time.monotonic()+(30. if operation in ('body_preview','body_prepare') else 10. if operation in ('leg_prepare','leg_preview') else 3.)
        try:
            channel.settimeout(2.)
            channel.sendall(struct.pack('!I',len(raw))+raw)
            def receive(size):
                result=b''
                while len(result)<size:
                    remaining=deadline-time.monotonic()
                    if remaining<=0:raise TimeoutError("单电机后台响应超时")
                    channel.settimeout(remaining)
                    part=channel.recv(size-len(result))
                    if not part:raise RuntimeError("单电机后台连接关闭")
                    result+=part
                return result
            length=struct.unpack('!I',receive(4))[0]
            if not 0<length<=262144:raise RuntimeError("单电机回执长度非法")
            response=json.loads(receive(length))
            self.backend_seen=True
            if response.get('success') is not True:raise ValueError(response.get('error','单电机请求失败'))
            data=response['data']
            if operation in ('start','leg_start','body_start'):self.run_id=data['run_id']
            return json.dumps(data,allow_nan=False)
        finally:
            channel.close()

    @property
    def connected(self):
        transport = self.client.get_transport() if self.client else None
        return bool(transport and transport.is_active() and transport.is_authenticated())

    def connect(self, host, username, password):
        self.close()
        known_hosts = Path.home() / ".ssh" / "known_hosts"
        client = paramiko.SSHClient()
        try:
            if not known_hosts.is_file():
                raise RuntimeError("找不到 SSH 主机记录。请先在终端连接 Jetson 并核对主机指纹。")
            client.load_host_keys(str(known_hosts))
            if client.get_host_keys().lookup(host) is None:
                raise RuntimeError("目标主机未经验证。请先在终端连接 Jetson 并核对主机指纹。")
            client.set_missing_host_key_policy(paramiko.RejectPolicy())
            client.connect(
                host, username=username, password=password or None,
                look_for_keys=not password, allow_agent=not password,
                timeout=6, banner_timeout=6, auth_timeout=8,
            )
            client.get_transport().set_keepalive(10)
        except paramiko.BadHostKeyException as exc:
            client.close()
            raise RuntimeError("SSH 主机指纹与本机记录不符。请在终端核对目标设备。") from exc
        except paramiko.AuthenticationException as exc:
            client.close()
            raise RuntimeError("SSH 登录失败。请核对用户名和密码。") from exc
        except Exception:
            client.close()
            raise
        self.client = client

    def close(self):
        if self.client is not None:
            self.client.close()
            self.client = None

    def run(self, operation, settings=None):
        backend_operation = ("status" if operation == "motor_snapshot" else
            SESSION_OPERATIONS.get(operation) or {"software_estop_stop":"stop",
                "software_estop_reset":"reset","software_estop_status":"estop_status"}.get(operation))
        if backend_operation:
            try:
                return self.backend_request(backend_operation, settings)
            except ValueError:
                if operation != "software_estop_stop":
                    raise
            except (OSError, EOFError, RuntimeError, paramiko.SSHException) as error:
                if operation in SESSION_OPERATIONS or self.backend_seen and operation not in ESTOP_OPERATIONS:
                    raise RuntimeError("单电机后台不可用，动作状态须重新确认："+str(error)) from error
                # Older deployments remain usable for read-only feedback and shared stop.
        command = remote_command(operation, settings)
        if not self.connected:
            raise RuntimeError("SSH 已断开，请重新连接。")

        client = self.client
        expired = Event()

        def on_timeout():
            # Closing the transport also releases a pending SSH channel request.
            expired.set()
            client.close()

        watchdog = Timer(TIMEOUT_SECONDS[operation], on_timeout)
        watchdog.daemon = True
        watchdog.start()
        out = bytearray()
        err = bytearray()
        try:
            transport = client.get_transport()
            with transport.open_session(timeout=8) as channel:
                channel.exec_command(command)
                while not expired.is_set():
                    if channel.recv_ready():
                        out.extend(channel.recv(32768))
                    if channel.recv_stderr_ready():
                        err.extend(channel.recv_stderr(32768))
                    if len(out) + len(err) > MAX_OUTPUT_BYTES:
                        raise RuntimeError("远程命令输出超过 1 MiB。")
                    if (channel.exit_status_ready() and not channel.recv_ready()
                            and not channel.recv_stderr_ready()):
                        status = channel.recv_exit_status()
                        break
                    time.sleep(0.03)
                else:
                    raise RuntimeError("SSH 请求超时。")
        except (EOFError, OSError, paramiko.SSHException) as exc:
            self.close()
            raise RuntimeError("SSH 请求中断。请重新连接并刷新状态。") from exc
        finally:
            watchdog.cancel()

        if expired.is_set() or status < 0:
            self.close()
            raise RuntimeError("SSH 请求未收到执行结果。请重新连接并刷新状态。")
        stdout = out.decode("utf-8", errors="replace").strip()
        stderr = err.decode("utf-8", errors="replace").strip()
        if status:
            raise RuntimeError(stderr or stdout or f"远程命令退出码 {status}")
        if operation == "logs" and stderr:
            return "\n".join(value for value in (stdout, stderr) if value)
        return stdout
