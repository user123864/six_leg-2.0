# 03 团队软件平台与 Jetson 部署导读

## 1. 给队友讲清楚你交付了什么

> 我把团队已有的 ROS 2 启动链打包成 ARM64 Docker 镜像，在 Jetson Nano 上完成了 dry-run 验收。Windows 上可以用命令行或 Qt 控制台通过 SSH 管理这个容器。控制台能启动、停止、读取两个控制器与 18 个关节的状态，并显示错误和保存操作日志。关节值来自现有硬件插件的命令回显。本轮验收覆盖软件启停和 ROS 消息链路，真实电机、IMU 和站立行走接口还需要团队联调。

| 在哪里 | 这层做什么 |
| --- | --- |
| Windows | `platform.ps1` 打开桌面界面，界面用 Paramiko 发 SSH 请求。`dryrun.ps1` 是单独的 OpenSSH 命令行入口。 |
| Jetson 宿主 | `scripts/deployment/dryrun.sh` 操作 Docker 和部署副本。Jetson Nano 宿主为 Ubuntu 18.04.6，Docker 20.10.7。 |
| Docker 容器 | Jammy 环境运行 ROS 2 Humble，启动团队的 `hexapod_bringup`，通过既有控制器和硬件插件完成 dry-run。 |

```mermaid
flowchart LR
    subgraph W[Windows]
        A[platform.ps1] --> B[Qt 界面]
        B --> C[jetson_ssh.py]
        D[dryrun.ps1]
    end
    subgraph J[Jetson 宿主]
        E[dryrun.sh] --> F[Docker]
    end
    subgraph R[容器内]
        F --> G[control.launch.py]
        G --> H[控制器与 dry-run 硬件插件]
        H --> I[控制器服务与 joint_states]
        I --> K[read_dryrun_state.py]
    end
    C -->|SSH| E
    D -->|SSH| E
    K -.->|JSON 经 SSH 返回| B
```

**Docker 镜像**是装好依赖、编译好源码的运行模板。**容器**是用镜像启动的一次实例。**bringup**是组织机器人描述、控制器管理器及控制器启动的入口。Windows 读状态走 SSH，ROS 服务与话题查询在容器内完成。两个 Windows 入口在 Jetson 的 `dryrun.sh` 汇合。

## 2. 顺着一次操作看代码

### 部署准备与构建

1. `inspect_target.ps1` 先检查 SSH 的 22 端口，再把同目录的 `inspect_target.sh` 通过 SSH 交给目标机的 Bash。脚本用 Base64 传递文本，通信由 SSH 保护。目标机打印系统、CPU 架构、工具和 Docker 等信息，Windows 端保存报告。这个入口可以在远程部署副本尚未建立时运行。
2. `dryrun.ps1 build` 进入 Jetson 上的 `~/hexapod_platform_dryrun/20261108_stage_a`，执行 `dryrun.sh build`。`Dockerfile.dryrun` 从官方 ROS 基础镜像开始，复制已有的 7 个 ROS 包，顺序运行 `colcon build` 和 `colcon test`，产出 `hexapod-platform:dryrun` 镜像。Docker Hub 当时在目标机不可达，验收使用从 Windows 下载、核对归档哈希后导入 Jetson 的 ARM64 基础镜像。镜像和部署副本记录存于验收包内的 `jetson_stage_a_20261108.json`。`logs/deployment/acceptance_20261108_09.zip`（部署电脑本地归档）

### 从点击“启动 dry-run”到表格出现 18 行数值

1. **Windows 界面。** `Desktop.dispatch("start")` 标记请求正在执行，通过 Qt 信号交给 `SshWorker.execute()`。SSH 运行在后台线程，界面线程负责更新按钮和表格。`pending` 保证一次只处理一个请求。
2. **SSH。** `JetsonClient.run("start")` 在已验证的 SSH 会话上执行 `cd '<远程工作目录>' && bash scripts/deployment/dryrun.sh 'start'`，回传输出或抛出错误。连接时用 `known_hosts` 核对设备指纹。连接、授权、命令错误都会回到界面。
3. **Jetson 宿主。** `dryrun.sh start` 用镜像启动名为 `hexapod-platform-dryrun` 的容器，并将本次会话的目录挂载为容器的 `/logs`。`dryrun_entrypoint.sh` 加载 ROS 环境后用 `exec "$@"` 执行默认命令。`start` 成功表示 Docker 已启动容器，此时 ROS 还可能在初始化。
4. **ROS 启动。** `control.launch.py` 传入 `hardware_dry_run:=true` 生成机器人描述，启动 `robot_state_publisher` 与 `ros2_control_node`。一个 `spawner` 顺序激活 `joint_state_broadcaster` 和 `motor_command_controller`。`controllers_finished()` 根据进程退出码写入 `HEXAPOD_CONTROLLERS_READY`，或者报告失败并结束 launch。这样状态检查会等初始化成功后再发 ROS 查询。
5. **请求快照。** `finished_request()` 收到启动结果后发起 `snapshot`。`dryrun.sh snapshot` 检查容器是否存在、项目标签是否匹配、进程是否运行以及日志里是否有就绪标记。满足条件后，脚本把 `read_dryrun_state.py` 通过 `docker exec -i` 的标准输入交给容器内的 Python 执行。
6. **读取 ROS。** `read_dryrun_state.py` 查询 `/controller_manager/list_controllers`，订阅 `/joint_states`。两控制器都 `active`，且关节数据与 `joint_order.yaml` 一致后，输出 JSON。`joints` 是长度为 18 的列表，每项含名称和三个数值 `position_rad`、`velocity_rad_s`、`effort_nm`。原始 `JointState` 则有 `name`、`position`、`velocity`、`effort` 四个长度为 18 的数组。两端按关节名关联数据。
7. **更新界面。** `show_snapshot()` 调用 `read_snapshot()` 检查字段、控制器状态、关节名和有限数值，再由 `set_rows()` 更新表格。请求完成后等约 4 秒再发下一次查询。等待时界面标明表中是上一次快照，连接或快照出错时清空旧关节值并显示原因。

| 看到的结果 | 能说明什么 |
| --- | --- |
| `container_state=running` | Docker 进程在运行。 |
| 日志有 `HEXAPOD_CONTROLLERS_READY` | spawner 成功结束过。当前状态由快照再查。 |
| `ready=true` 且界面显示“已读取 18 关节” | 这次快照读到了两个活跃控制器与 18 关节回显。 |

关节值的来源可以追到已有的 `HexapodSystemHardware::write()`。在 `dry_run_` 分支，`command_position_`、`command_velocity_`、`command_effort_` 被复制到状态数组，再由 `joint_state_broadcaster` 发布。普通启动没有命令发布者时，表里的零值是初始回显。这个链路在容器内运行，CAN I/O 禁用。 [硬件插件](../ros2_ws/src/hexapod_hardware/src/hexapod_system_hardware.cpp)

### 自动验收与结束会话

- `check` 运行一个临时容器，`dryrun_smoke.sh` 等待就绪标记后调用 `check_dryrun.py`。检查程序先确认插件及 `dry_run=true`，再确认控制器状态。它发布一组带名字的 18 关节命令，将 `lf_coxa_joint` 设为 `0.1 rad`、其他关节设为 `0`，验证回显后再次发送并验证全零。报告 `dryrun_check.json` 和启动日志 `bringup.log` 写入 Jetson 部署副本的 `logs/deployment/check_时间/`。临时容器在验收结束后移除。
- `stop` 先验证容器标签，再由 Docker 发送启动时配置的 `SIGINT`，等待容器退出并移除它。界面随后查询到 `missing`，清空关节表。关闭窗口或点“断开”只结束 SSH 会话。`logs` 读取现有容器的最近 100 行 Docker 输出，需要回看时可在 `stop` 前先用界面取日志，会话日志会保留在 Windows。挂载到宿主目录的 ROS 日志也会保留。

## 3. 全部新增与修改文件

下面列出平台交付阶段新增的 **20 个文件**、修改的 **3 个原有文件**。本次单独补充这份导读，并在项目 README 加了入口。团队目录没有可用的 Git 基线，清单依据会话交付记录和之前的源码审计。

### Windows 入口与界面（5 个）

| 新增文件 | 谁调用、做什么 | 要改这一层时看哪里 |
| --- | --- | --- |
| [platform.ps1](../platform.ps1) | Windows 用户执行，找到 GUI 的 Python 并打开界面。`-Setup` 创建独立环境和安装依赖。 | 查启动失败时看 `$platformPython` 和最后两行。 |
| [dryrun.ps1](../dryrun.ps1) | Windows 用户执行，验证参数并用 OpenSSH 调用远程 `dryrun.sh`。 | 查操作、地址、用户名和路径默认值看 `param()`。用 `-Preview` 检查命令。 |
| [hexapod_gui.py](../tools/desktop/hexapod_gui.py) | `platform.ps1` 启动，处理连接、按钮、定时刷新、表格和会话日志。 | 改布局和按钮文字看 `build_ui()`，改刷新看 `POLL_MS`，改数据检查和展示看 `read_snapshot()` 与 `set_rows()`。 |
| [jetson_ssh.py](../tools/desktop/jetson_ssh.py) | `SshWorker` 调用，建立 SSH 会话，执行允许的远程操作，收集输出和退出码。 | 改远程目录看 `REMOTE_DIRECTORY`，查超时看 `TIMEOUT_SECONDS` 和 `run()`。 |
| [requirements.txt](../tools/desktop/requirements.txt) | `platform.ps1 -Setup` 使用，固定 PySide6 与 Paramiko 版本。 | 调整依赖后在独立 `.venv-platform` 复验。 |

### Jetson 宿主与容器（8 个）

| 新增文件 | 谁调用、做什么 | 要改这一层时看哪里 |
| --- | --- | --- |
| [inspect_target.ps1](../scripts/deployment/inspect_target.ps1) | Windows 用户执行，检查 TCP 22，经 SSH 执行检查脚本并保存报告。 | 换目标或输出位置可传 `-HostAddress`、`-UserName`、`-ReportPath`。 |
| [inspect_target.sh](../scripts/deployment/inspect_target.sh) | 由上一个入口通过 SSH 传给 Bash，也可在目标机直接运行。打印目标环境。 | 要增加检查项，沿用分节输出并保持只读。 |
| [dryrun.sh](../scripts/deployment/dryrun.sh) | GUI、Windows CLI 或 Jetson 终端调用。各 `case` 分支对应镜像构建、容器生命周期和快照查询。 | 查容器名、镜像名、日志目录和运行参数看变量及相应分支。 |
| [Dockerfile.dryrun](../deploy/docker/Dockerfile.dryrun) | `dryrun.sh build` 使用。安装依赖，构建七个包并执行已有测试。 | ROS 依赖看 `apt-get`，构建范围看 `COPY`，默认启动看 `ENTRYPOINT` 和 `CMD`。 |
| [dryrun_entrypoint.sh](../deploy/docker/dryrun_entrypoint.sh) | Docker 启动时和快照查询时调用。载入 ROS 与工作空间环境。 | 查包找不到时，核对两个 `source` 和镜像内安装路径。 |
| [dryrun_smoke.sh](../deploy/docker/dryrun_smoke.sh) | `check` 临时容器调用。启动 ROS、等待就绪、调用回显检查，退出时清理 launch。 | 查启动超时看等待循环和 `bringup.log`。 |
| [check_dryrun.py](../deploy/docker/check_dryrun.py) | `dryrun_smoke.sh` 调用。校验描述与控制器，发测试命令并核对回显。 | 查回显失败看 `check_echo()`、关节名和 `dryrun_check.json`。 |
| [read_dryrun_state.py](../deploy/docker/read_dryrun_state.py) | `dryrun.sh snapshot` 调用。读取 ROS 并输出一份 JSON 快照。 | 改 JSON 字段时同时检查 GUI 的 `read_snapshot()`、`JOINT_FIELDS` 和表头。 |

### 仓库规则与交付说明（7 个）

| 新增文件 | 用途 |
| --- | --- |
| [.gitignore](../.gitignore) | Git 忽略本地日志、ROS 生成目录、虚拟环境、缓存等输出。 |
| [.dockerignore](../.dockerignore) | Docker 忽略构建上下文中的日志、ROS 生成目录等路径，减少发送给 Docker 的文件。 |
| [部署入口说明](../scripts/deployment/README.md) | 查环境检查及 `dryrun.ps1` 命令。文末关于 GUI 尚待实现是早期阶段记录，当前 GUI 用法见 02。 |
| [Docker 说明](../deploy/docker/README.md) | 查镜像构建、自动验收与启动超时的排查记录。 |
| [软件平台实施方案](software-platform-and-rl-integration-plan.md) | 查任务边界、协作接口和阶段计划。实际通过的内容以 01、02 为准。 |
| [01 Jetson 部署验收](01-jetson-dryrun-deployment.md) | 查设备、镜像、冷启动、18 关节回显与 Linux 启停实测。 |
| [02 Windows 控制台](02-windows-dryrun-console.md) | 查安装、连接、按钮用法及界面验收。 |

### 团队原有文件的改动（3 个）

| 原有文件 | 改动 |
| --- | --- |
| [项目 README](../README.md) | 增加平台规划、部署环境检查、验收和操作入口。 |
| [control.launch.py](../ros2_ws/src/hexapod_bringup/launch/control.launch.py) | 将两个并行 spawner 合并成一个，顺序激活控制器。增加退出回调，成功记录标记，失败触发 ROS launch 关闭。 |
| [bringup README](../ros2_ws/src/hexapod_bringup/README.md) | 更新构建说明，写清启动顺序及成功、失败的表现。 |

原有 ROS 源码路径均保留。临时 UDP 配置和界面检查截图已清理，最终验收记录见第 6 节。团队的机器人描述、关节顺序、控制器配置、硬件插件和电机命令消息都被复用，可以在看懂启动链后按需查阅。 [机器人描述](../ros2_ws/src/hexapod_description/urdf/hexapod.ros2_control.xacro) · [关节顺序](../ros2_ws/src/hexapod_description/config/joint_order.yaml) · [控制器配置](../ros2_ws/src/hexapod_bringup/config/controllers.yaml) · [电机命令消息](../ros2_ws/src/hexapod_interfaces/msg/MotorCommandArray.msg)

## 4. 改完后要更新哪一层

| 想改什么 | 编辑位置 | 怎样确认改动生效 |
| --- | --- | --- |
| 窗口标题、按钮文案、刷新间隔 | Windows 的 `hexapod_gui.py`。可从 `POLL_MS = 4000` 入手。 | 重开 `platform.ps1`。文案可离线看，定时刷新需要连上目标机再观察。 |
| Jetson 地址、登录账户 | 界面输入框可直接改。若要改默认值，看 `build_ui()` 以及两个 PowerShell 入口的参数。 | 先核对目标机 SSH 指纹。用 `dryrun.ps1 status -Preview` 检查 CLI 的目标，用界面连接确认 GUI 目标。 |
| 远程部署副本位置 | `jetson_ssh.py` 的 `REMOTE_DIRECTORY` 和 `dryrun.ps1` 的 `-RemoteDirectory`。 | 用预览查 CLI 路径，再确认 GUI 查询的是同一部署副本。 |
| 容器启停参数、快照读取 | Jetson 侧 `dryrun.sh` 或 `read_dryrun_state.py`。 | 将变动同步到远程副本。`snapshot` 每次从副本读取 Python 文件，直接复验即可。启动参数需要重新启动容器才生效。 |
| 启动顺序、ROS 依赖、镜像内的验收程序 | `control.launch.py`、`Dockerfile.dryrun`、`dryrun_entrypoint.sh`、`dryrun_smoke.sh` 或 `check_dryrun.py`。 | 同步源码后重建镜像，再跑 `check`。用新镜像 `start` 后再看 GUI。 |

`dryrun.ps1 build` 在远程副本里构建。Windows 修改过的文件需要先同步到 Jetson，特别是 `control.launch.py` 这类随构建打包进镜像的文件。若只是界面文字或刷新间隔，重新打开 Windows GUI 即可。

### 出错时从哪一层找

| 现象 | 先查什么 |
| --- | --- |
| 窗口打不开 | `platform.ps1` 的 Python 路径和终端错误。 |
| 窗口打开但连不上 | `inspect_target.ps1` 检查网络可达性，`jetson_ssh.py::connect()` 区分指纹或认证错误。 |
| 容器在运行但迟迟没有关节数据 | 看容器日志有无就绪标记。无标记时查 `control.launch.py` 的 spawner 输出，有标记时看快照返回的 `error`。 |
| 容器端有数据但表格没有数值 | 检查 `read_snapshot()` 的字段、关节名和有限数值检查。本机会话日志会记录状态错误。 |

## 5. 阅读顺序与第一课

1. **先看 [platform.ps1](../platform.ps1)**。读懂本地入口，能判断问题发生在依赖准备还是 Python 窗口启动。
2. **再看 [hexapod_gui.py](../tools/desktop/hexapod_gui.py)**。只跟一次“启动”按钮，从 `dispatch()` 走到 `finished_request()` 和 `show_snapshot()`。Qt 的信号先理解为在界面线程与后台线程之间传递请求和结果。
3. **接着看 [jetson_ssh.py](../tools/desktop/jetson_ssh.py) 和 [dryrun.sh](../scripts/deployment/dryrun.sh)**。前者从操作名拼出远程命令，后者真正操作 Docker。先读 `start`、`snapshot`、`stop`。
4. **然后看 [read_dryrun_state.py](../deploy/docker/read_dryrun_state.py) 和 [control.launch.py](../ros2_ws/src/hexapod_bringup/launch/control.launch.py)**。理解每列数据怎么读到、就绪信号怎么产生。
5. **最后看镜像构建和自动验收**。先看 [Dockerfile.dryrun](../deploy/docker/Dockerfile.dryrun)，再读 [dryrun_smoke.sh](../deploy/docker/dryrun_smoke.sh) 和 [check_dryrun.py](../deploy/docker/check_dryrun.py)。系统检查脚本、忽略规则和验收归档在需要时查阅。

### 第一课只读 `platform.ps1`

| 代码块 | 输入与结果 | 这一块的作用 |
| --- | --- | --- |
| `param([switch]$Setup)` | 带 `-Setup` 时走准备分支，否则直接找现有环境。 | `[switch]` 是布尔开关，适合表示可选动作。删去准备入口后，首次使用得手工创建环境。 |
| `Join-Path $PSScriptRoot ...` | 用脚本所在目录拼出 `.venv-platform` 与其中的 Python 路径。 | 从其他目录调用时也能定位项目文件。改成基于当前目录的相对路径会依赖调用位置。 |
| `if ($Setup)` | 缺少解释器时用系统 `python -m venv` 创建环境，再用独立环境的 Python 安装依赖。 | 依赖安装和普通启动分开。`$LASTEXITCODE` 捕捉 Python 或 pip 的失败，避免安装失败后继续启动。 |
| `& $platformPython -B ...` | 用独立解释器执行 `hexapod_gui.py`，窗口由 Python 创建。 | `&` 执行变量里的程序路径。删掉这一行，脚本可以正常结束，但不会出现界面。 |

在团队目录运行下面两条命令，可以分别看到本地 GUI 启动和 CLI 预览。开窗口后，等你点“连接”才开始 SSH。预览会直接打印目标和命令。

```powershell
.\platform.ps1
.\dryrun.ps1 status -Preview
```

先试着回答这三个问题。

1. 新电脑没有 `.venv-platform`，应该带哪个参数启动？它用哪个 Python 创建环境，接着用哪个 Python 安装依赖？
2. 如果界面能打开，但是“连接”报认证错误，下一步应该读 `platform.ps1` 的安装分支，还是 `jetson_ssh.py` 的哪个方法？
3. 修改本地 `control.launch.py` 后直接点击“启动”，Jetson 会用哪份文件？要经过哪两步才能让改动进入新镜像？

## 6. 验收证据

- Jetson 构建 7 个包，11 项测试通过。三次 Linux 冷启动及一次 Windows CLI `check` 均通过 18 关节回显与归零检查。曾出现控制器服务查询间歇超时，最终验证的是 bridge、`ROS_LOCALHOST_ONLY=1`、顺序初始化和等待就绪这一组合。 [Jetson 验收](01-jetson-dryrun-deployment.md)
- Windows 原生界面通过连接、启动、状态显示、取日志、停止和断开。停止流程优化后另行复验了部署脚本，`stop` 实测 1.16 秒。最后一次复验时命名容器已移除。 [Windows 界面验收](02-windows-dryrun-console.md) · `logs/deployment/acceptance_20261108_09.zip`（部署电脑本地归档）
