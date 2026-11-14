"""Persistent SSH connection to the existing Jetson dry-run workspace."""

from pathlib import Path
from threading import Event, Timer
import time

import paramiko


REMOTE_DIRECTORY = "hexapod_platform_dryrun/20261108_stage_a"
TIMEOUT_SECONDS = {"start": 20, "stop": 45, "snapshot": 20, "logs": 15}
MAX_OUTPUT_BYTES = 1024 * 1024


class JetsonClient:
    def __init__(self):
        self.client = None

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
                raise RuntimeError("找不到 SSH 主机记录。请先运行 inspect_target.ps1 核对主机指纹。")
            client.load_host_keys(str(known_hosts))
            if client.get_host_keys().lookup(host) is None:
                raise RuntimeError("目标主机未经验证。请先运行 inspect_target.ps1 核对主机指纹。")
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

    def run(self, operation):
        if operation not in TIMEOUT_SECONDS:
            raise ValueError("Unknown desktop operation")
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
            command = f"cd '{REMOTE_DIRECTORY}' && bash scripts/deployment/dryrun.sh '{operation}'"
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
