# 部署检查入口

## 先检查 Jetson 环境

在 Windows PowerShell 中，从团队项目根目录运行：

```powershell
cd D:\1hexapod_robot\six_leg_lzx-2.0
.\scripts\deployment\inspect_target.ps1
```

默认检查 `robot@192.168.31.84`。先连接实验室网络或 VPN，确认 Jetson 已开机。SSH 首次连接可能要求核对主机指纹，然后交互输入密码；密码不会写入脚本或报告。

脚本只读型号、架构、系统、资源、软件版本和运行中的容器列表，不启动 ROS、Docker 容器、CAN 或电机。它不加载目标机的 ROS setup 脚本，因此“ros2 不在 PATH”需要结合 `/opt/ros` 和包列表判断。

报告默认保存到本机 `logs/deployment/target_时间.txt`。可指定目标和输出位置：

```powershell
.\scripts\deployment\inspect_target.ps1 -HostAddress 192.168.31.84 -UserName robot -ReportPath .\logs\deployment\jetson.txt
```

也可在目标 Linux 中直接运行已复制过去的 `inspect_target.sh`：

```bash
bash scripts/deployment/inspect_target.sh
```

## dry-run 的含义

现有 `HexapodSystemHardware::write()` 在 `dry_run=true` 时执行：

```text
state_position = command_position
state_velocity = command_velocity
state_effort = command_effort
```

因此命令 0.1 rad 会回显 0.1 rad；没有惯量、重力、地面接触或真实反馈。它适合验收启动、消息、状态表和日志。GUI 中必须标记“dry-run / 命令回显”，不能表示机器人已物理站立或行走。

## 今晚优先完成的交付

1. 环境检查：明确 Nano/Orin Nano、系统、ROS/Docker、CPU 架构和可用资源。
2. 基础链：在适配的 Linux 环境从源码构建并运行现有 dry-run，查询控制器和 18 关节状态。
3. 最小界面：系统启动/停止、关节表、连接状态、故障提示和会话日志。未实现的运动/传感器接口显示不可用。
4. 基础 Docker：构建/运行基础链，日志保存在容器外，记录启动/退出结果。

目标是可演示、可复查的平台初版。真实运动、完整传感器状态、RL 实机运行还依赖队友的接口和实机前置验收。连接或系统适配未解决时，先用本地 mock 演示界面，标明其来源；这不算完成 ROS/Jetson 集成。

完整任务拆分见 [软件平台与部署实施方案](../../docs/software-platform-and-rl-integration-plan.md)。

## 下一步：独立容器中的 ROS dry-run

环境报告确认设备为 Jetson Nano / Ubuntu 18.04 / ARM64，未安装 ROS。保留宿主系统，在独立 Humble/Jammy CPU 容器中验证现有源码；Docker 服务已确认可用，当前账号可使用 `sudo docker`。

Windows 项目根目录的快捷入口（连接实验室网络后使用，交互输入 SSH 密码）：

```powershell
.\dryrun.ps1 check    # 自动验收并退出
.\dryrun.ps1 start    # 持续运行 dry-run
.\dryrun.ps1 status   # 查询容器运行状态
.\dryrun.ps1 logs     # 查看最近日志
.\dryrun.ps1 stop     # 结束并移除本项目的 dry-run 容器
```

默认操作远程独立副本 `~/hexapod_platform_dryrun/20261108_stage_a`。这不是同步源码的命令；修改本地文件后需要重新同步并构建。`-Preview` 只显示目标与命令，不连接；脚本不保存密码。

在 Linux 的项目副本根目录运行：

```bash
bash scripts/deployment/dryrun.sh build
bash scripts/deployment/dryrun.sh check
```

`check` 完成控制器与 18 关节的自动回显检查后退出，JSON 和日志保存在该副本的 `logs/deployment/check_时间/`。完整说明见 [Docker dry-run](../../deploy/docker/README.md)。实际通过情况以检查报告为准。

需要持续运行时，再用：

```bash
bash scripts/deployment/dryrun.sh start
bash scripts/deployment/dryrun.sh status
bash scripts/deployment/dryrun.sh logs
bash scripts/deployment/dryrun.sh stop
```

这些入口管理带有本项目 dry-run 标签的独立容器。使用 Docker bridge、`ROS_LOCALHOST_ONLY=1`，Windows GUI 经 SSH 查询容器内的 ROS 状态。[桌面控制台用法](../../docs/02-windows-dryrun-console.md) 说明了安装、连接与启停。`--network none` 在本机出现服务响应故障，最终重复验收采用 bridge、顺序初始化和等待就绪标记，详见 Docker 说明。
