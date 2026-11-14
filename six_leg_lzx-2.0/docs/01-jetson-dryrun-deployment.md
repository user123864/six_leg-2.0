# Jetson Nano dry-run 验收记录

2026-11-08，Jetson Nano 在 Ubuntu 18.04.6 宿主系统上通过 ARM64 ROS 2 Humble 容器运行 dry-run。`hexapod-platform:dryrun` 的受验镜像 ID 以 `3b17830b3048` 开头。7 个包构建成功，11 项测试通过。设备记录、构建日志和回显报告已集中归档。`logs/deployment/acceptance_20261108_09.zip`（部署电脑本地归档）

最初两个 spawner 并行启动时，`/controller_manager/list_controllers` 间歇超时。Docker bridge 配合 `ROS_LOCALHOST_ONLY=1` 的探测曾通过，保留并行启动时仍有失败记录。最终使用 bridge 和 `ROS_LOCALHOST_ONLY=1`，由一个 spawner 按顺序激活两个控制器。spawner 成功退出后，launch 记录 `HEXAPOD_CONTROLLERS_READY`，验收程序再查询状态和执行回显检查。失败与通过的记录在验收包内的 `stage_a_results.tar.gz` 中。

三次冷启动和随后一次 Windows PowerShell 检查均通过。每次都确认 `joint_state_broadcaster` 与 `motor_command_controller` 为 `active`，读到 18 个关节，并验证 `lf_coxa_joint` 的 `0.1 rad` 命令回显和归零。

| 北京时间 | 入口 | 归档内的报告目录 |
| --- | --- | --- |
| 23:14:06 | Linux CLI 冷启动 1 | `check_20261108_231406` |
| 23:14:15 | Linux CLI 冷启动 2 | `check_20261108_231415` |
| 23:14:26 | Linux CLI 冷启动 3 | `check_20261108_231426` |
| 23:27:20 | `dryrun.ps1 check` | `check_20261108_232720` |

打开验收包内的 `stage_a_results.tar.gz`，在对应的 `logs/deployment/check_时间/` 下查看 `dryrun_check.json` 和 `bringup.log`。

在 Windows 的项目根目录运行 `check`，通过 SSH 在 Jetson 上启动一轮验收并自动退出。

```powershell
.\dryrun.ps1 check
```

Linux CLI 的 `start`、`status`、`logs`、`stop` 也已实测。`start` 返回容器 ID，`status` 返回 `running`，`logs` 可查到就绪标记，`stop` 返回停止和移除结果。相关输出为 `stage_a_results.tar.gz` 内的 `lifecycle_*.log`。

```bash
cd ~/hexapod_platform_dryrun/20261108_stage_a
bash scripts/deployment/dryrun.sh start
bash scripts/deployment/dryrun.sh status
bash scripts/deployment/dryrun.sh logs
bash scripts/deployment/dryrun.sh stop
```

验收范围为容器部署、ROS bringup、命令回显和软件启停。归档内的 `lifecycle_logs.log` 确认硬件插件启动时 CAN I/O 已禁用，真实运动仍待单独验收。

原始 Jetson 验收归档共 123 个常规文件和 40 条目录记录，受验版本的镜像及运行文件哈希见归档内的 `stage_a_result.json`。11 月 9 日核对了 Jetson 源文件，本地 `control.launch.py` 的失败提示文案已对齐。`dryrun.sh` 的 `snapshot` 由后续桌面验收覆盖。

Jetson 部署目录保留源码、部署脚本和 Docker 构建配置。执行 `start` 或 `check` 会按需创建 `logs/`。Windows 留有一份 ARM64 基础镜像归档，用于目标机无法连接 Docker Hub 时导入。`logs/deployment/official_base/ros_humble_arm64.tar.gz`（部署电脑本地备份）

验收包和离线镜像按项目忽略规则留在部署电脑。仓库中的部署脚本与 smoke 程序可重新生成验收报告。
