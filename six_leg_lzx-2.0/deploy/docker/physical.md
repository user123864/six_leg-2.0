# Humble 实机容器

2026-12-01 更新：现场命令 ID 已迁移为每条总线 1～9，MST_ID 保留原值；当前运行配置
见 `config/lowids-20261201/motors.yaml`，配套镜像为 `hexapod-platform:bench-20261201-lowids`。
下文 11 月的高 ID 采样是历史记录。新 ID 不再要求 `feedback_id = command_id + 5`。
迁移及断电复测状态见 [ID 迁移记录](../../docs/id-migration-2026-12-01.md)。

实机入口使用 Jetson 的 SocketCAN 和达妙 USB2CANFD SLCAN 固件。当前设备由 `slcand -s8` 配置物理 CAN FD 5 Mbps，Linux 接口仍交换标准 8 字节 MIT 报文。部署脚本按 `expected_adapter_serial` 获取实际左右接口名，生成仅在此次容器中使用的电机配置。

## 构建

在具备 Docker Engine 的 Linux 项目根目录执行。目标为 Jetson 时使用 ARM64 镜像，可在 ARM64 Docker 主机上完成构建。

```bash
bash scripts/deployment/physical.sh build
```

可通过 `HEXAPOD_CONTROL_IMAGE`、`HEXAPOD_PHYSICAL_IMAGE` 设置版本标签。ARM64 下载源可用 `UBUNTU_PORTS_MIRROR=https://mirrors.ustc.edu.cn/ubuntu-ports` 和 `ROS2_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu` 覆盖；保留 apt 签名校验，不更改宿主系统源。

需要 Docker Hub、Ubuntu 和 ROS 软件源。实机镜像包含 Pinocchio、步态和 ROS 控制链。Jetson 上执行启动脚本需要 `python3-yaml`，硬件参数由只读挂载传入。

## 实机配置

以 `ros2_ws/src/hexapod_can/config/motors.yaml` 为基础创建目标机专用副本。对全部 18 个 `motors` 条目补充 `calibration`：

| 字段 | 含义 |
|---|---|
| `direction` | URDF 关节角增大时电机轴方向，取 `1` 或 `-1` |
| `motor_zero_rad` | URDF 角度为零时的电机侧角度，单位 rad |
| `velocity_limit_rad_s` | 本次实机运行允许的关节速度绝对值上限 |
| `effort_limit_nm` | 本次实机运行允许的关节力矩绝对值上限 |

转换为 `motor_position = motor_zero_rad + direction * joint_position`。速度和力矩也按 `direction` 转换，反馈做逆变换。核对标定使用的零位和正方向与主 URDF 一致。实机步态另需一份实际调过的 18 关节 `kp/kd` JSON，格式见 `hexapod_gait/config/offline_gains.json`。

每个电机可设置 `feedback_status_encoding: status_nibble`，但只能在确认其固件确实使用 ID 低四位格式后设置：反馈首字节高四位 `0` 表示失能、`1` 表示使能，`3/4/5/8/9/A/B/C/D/E` 表示故障。达妙 J4310 V1.1 使用说明书 V1.3 第 12 页规定 `D[0] = ID | (ERR << 4)`，并注明 ID 取 CAN_ID 低 8 位；完整 ID 的按位或格式有官方依据。默认 `auto` 同时检查这两种解释和全部已列状态，解释矛盾时为未知，不能据此确认使能/失能。例如 ID `0x11` 的反馈 `0x11` 有歧义。不能为了通过检查直接填写 `status_nibble`。

## 在当前服务运行时只读接入

尚未标定时可以先读取电机轴原始量：

```bash
bash scripts/deployment/physical.sh observe-raw
```

也可传入迁移得到的配置：`bash scripts/deployment/physical.sh observe-raw /path/to/motors.legacy.yaml`。

原始量发布到 `/hexapod/motor_states`，名称沿用 18 关节映射，数值是电机轴 rad、rad/s、N·m，未转换 URDF 零位/方向，也不驱动关节 TF。接口按 USB 序列号解析。只读模式不发送探测、使能、失能或运动报文，因此依赖当前宿主驱动持续产生反馈。

```bash
bash scripts/deployment/physical.sh observe /path/to/calibrated-motors.yaml
```

启动 `read_only` 后端和 `joint_state_broadcaster`。从当前宿主驱动产生的反馈填充 `/joint_states`，超过反馈年龄预算的关节状态显示 NaN。该后端的 `write()`、激活和退出均不发 CAN 帧。可对比宿主反馈和 ROS 读数验证方向及零位。`observe` 与 `run` 共用容器名 `hexapod-physical`，完成观察后先退出该容器。

## 实机运行入口

`run` 要求现有 `hexapod.service` 已停止，并且由独立的宿主机配置维持两路 `slcand`。当前旧服务停止时会终止它启动的 `slcand`。独立服务的安装操作只写文件、验证配置并重新加载 unit，不启动、不启用服务：

```bash
sudo bash scripts/deployment/install_can_service.sh
```

`deploy/systemd/can.jetson.json` 固定达妙固件 `-s8`，以序列号找到 tty，左路保持当前 `can1`、右路保持 `can0`。运行时拒绝接管既有接口，拒绝与活动旧控制服务共存；退出只终止自己创建的 `slcand`。安装脚本保留已有 `/etc/hexapod/can.json`，不会覆盖现场修改。

以下交接操作留到有支撑、能现场急停的实机验收时执行；本次软件验证不执行：先退出观测容器，停止 `hexapod.service`，再启动 `hexapod-can.service` 并运行序列号检查，之后才启动实机容器。`hexapod-can-health.service` 为只读服务，可保留。回退时先退出实机容器、停止 `hexapod-can.service`，再启动 `hexapod.service`。两种控制入口不能同时运行，不同时启用两种方案开机启动。

```bash
bash scripts/deployment/physical.sh run /path/to/calibrated-motors.yaml /path/to/physical-gains.json
```

启动后 `HexapodSystem` 为 inactive，只有状态广播器和步态节点启动。验证台架支撑、急停、固件通信看门狗和证实的限位后，在同一 ROS 环境通过控制器管理器显式激活硬件，再启动 `motor_command_controller`。在本计划的隔离验证阶段保持硬件 inactive。

实机步态与命令控制器共同依赖持续的 `/odometry/filtered`（`nav_msgs/msg/Odometry`，`odom`→`base_link`）和 `/hexapod/estop`（`std_msgs/msg/Bool`，现场急停输入的周期状态）。默认输入超时为 100 ms，建议以至少 50 Hz 发布并保留真实采样时间。姿态四元数必须归一化，位姿/速度必须有限；里程计由实际传感器与估计器产生，不能用仿真真值或固定姿态代替。`estop=true` 立即锁存，`false` 必须持续更新；信号丢失也停止。现场应由实际急停输入发布，独立的断电保护不依赖 ROS 消息。

步态缺少反馈时等待，运行中失去反馈时停发并锁存故障。硬件激活先发送失能帧，并在 150 ms 内确认全部 18 个电机的新鲜失能反馈；未确认则激活失败。之后才允许零增益反馈探测。在有效命令、关节反馈及力矩校验通过后发送使能帧，150 ms 内确认全部电机的新鲜使能状态，确认前不给带增益的控制帧。确认后位置从当前测量值开始，用 1 秒平滑曲线增加位置目标、增益、速度和前馈力矩；每周期继续检查反馈、力矩和使能状态。故障时发送失能帧并检查确认，不能把发送成功当成停机成功。上述超时及坡度仍须台架验收。

容器默认 `ROS_DOMAIN_ID=63`、`ROS_LOCALHOST_ONLY=1`。若机身状态或控制台在另一台机器，同一部署网络上的 ROS 进程需要相同的 domain ID，并配置 `ROS_LOCALHOST_ONLY=0`。

## 验收顺序

软件回归可以完全隔离运行：

```bash
docker run --rm --runtime=runc --network none -v "$PWD/logs/software:/logs" \
  hexapod-platform:physical /opt/hexapod/dryrun_smoke.sh
docker run --rm --runtime=runc --network none -v "$PWD/logs/synthetic:/logs" \
  hexapod-platform:physical python3 /opt/hexapod/check_physical_gait.py --output /logs/result.json
```

第二项仅启动步态节点，用合成关节、里程计、急停输入验证等待、18 关节命令、速度目标过渡、急停、里程计超时、急停输入超时、重复关节时间戳和故障锁存；不加载 CAN 硬件插件。脚本要求容器内只有 loopback 网络，防止测试输入进入现场 ROS 网络。只读观测容器运行后，可另开终端在同一容器执行 `python3 /opt/hexapod/check_passive.py --output /logs/passive.json`，校验唯一活动控制器为状态广播器，记录完整反馈。

`check_physical_startup.py` 可在 `--network none --cap-add NET_ADMIN` 中验证虚拟总线上的物理后端启动保护。当前 Nano 4.9.253 内核在新网络命名空间创建 CAN 套接字返回 `EAFNOSUPPORT`，可使用专用宿主虚拟接口兼容路径：先加载 `vcan` 模块，然后在 `--network host --cap-add NET_ADMIN` 的测试容器中设置 `ROS_DOMAIN_ID=199`、`ROS_LOCALHOST_ONLY=1`，运行 `python3 /opt/hexapod/check_physical_startup.py --host-vcan --output /logs/result.json`。脚本只创建 `can90/can91`，确认类型为 `vcan`，拒绝接管既有接口并自动删除自己创建的接口；测试配置与标定只存在于容器临时目录。此测试验证双总线收发、inactive 时零输出、控制器联锁参数，以及缺失真实反馈/只有本地回显时拒绝激活。

现场当前尚未接入 IMU，也没有独立急停设备。因此完整实机步态的输入条件尚不满足，保持等待状态；通过软件测试不代表已具备自动站立、行走或实际断电停机条件。`/odometry/filtered` 和 `/hexapod/estop` 的输入检查不会因设备缺失而自动关闭。

2026-11-24 的 Jetson 部署目录为 `/home/robot/hexapod_platform_docker/20261124_stage_b`。版本镜像使用 `hexapod-platform:control-20261124` 和最终 `hexapod-platform:physical-20261124-verified`，旧 `hexapod-platform:dryrun` 保留。启动工具时指定 `HEXAPOD_PHYSICAL_IMAGE=hexapod-platform:physical-20261124-verified`。全部测试报告保存在部署目录 `logs/`。合成步态回归使用模型 IK 测试已有的 `[0, -0.35, 0.8]` 屈腿姿态；全零姿态加入速度目标曾触发 IK 拒绝，不将该姿态当作已验证的实机起步姿态。

## 旧 Jetson 参数迁移

旧系统已经包含方向、角度限位、增益和预设姿态。通过目标机上的迁移工具读取 XML/JSON，不导入或运行旧驱动：

```bash
python3 scripts/deployment/import_legacy_config.py \
  --legacy-root /home/robot/dual_side_control \
  --base-config ros2_ws/src/hexapod_can/config/motors.yaml \
  --urdf ros2_ws/src/hexapod_description/urdf/hexapod.urdf.xacro \
  --output-dir config/legacy-import-20261124
```

输出目录必须不存在，避免覆盖现场配置。按左右总线和 CAN ID 映射全部 18 关节，并校验 USB 序列号、反馈 ID、型号、方向记录及参数范围。输出如下：

| 文件 | 内容 |
|---|---|
| `motors.legacy.yaml` | 地址、序列号、旧方向记录，以及电机坐标下的角度和增益上限 |
| `gains.legacy-requested.json` | XML 原始 `init_kp/init_kd`，保留原值 |
| `gains.legacy-bounded.json` | 按旧 `MITDriver.send_command()` 的上下限处理后的增益 |
| `migration.json` | 来源路径与 SHA-256、逐关节对照、两套增益差异、预设角度与弧度，以及未确认项 |

旧 Python 直接发送接口限制 `kp/kd`；其平滑轨迹入口直接写入初始值，未经过同一 Python 限幅。因此两份增益分别保存，推荐后续实机准备使用 bounded 文件。原始文件不是无条件生效的实机运行配置。

新 `operating_limits` 配置由 C++ 解析器实际读取。`position_min_rad/position_max_rad` 为电机固件坐标范围；提供已确认的 `calibration` 后，先转换到 URDF 坐标，再与模型范围取交集。`kp_max/kd_max` 同样作为物理后端的额外上限，越界命令按故障处理。旧增益下限保存在报告中，运行时允许零增益停机与使能坡度。

旧方向记录表示旧逻辑角与电机角之间的符号关系；它与 URDF 正方向的对应仍需证实。旧 `neutral=0,0,0` 预设与固件设零接口没有记录 URDF 零位偏移。导入文件保留这些信息，同时令 `calibration: null` 和 `coordinate_alignment_confirmed: false`，不会默认填入偏移零或自动开放控制；未记录的速度、力矩运行上限也不推断为实测值。`observe-raw` 可以读取此文件，`observe/run` 在对应关系补齐前会拒绝使用它。

本次迁移使用新镜像 `hexapod-platform:physical-20261124-migrated`。旧 verified 镜像与旧控制服务均保留。只有软件配置和镜像迁移，不执行 CAN 控制权交接或电机动作。

## 从当前运行系统核对固件状态

以 `systemctl show hexapod.service -p MainPID` 和 `/proc/<PID>/cmdline` 确认实际入口。本次实际运行的是 `/home/robot/dual_side_control/systemd/hexapod_controller.py`，它使用 `gui/dual_side_driver.py`、`driver_code/src/python/mit_driver.py` 和本机 C++ 驱动；状态辅助模块位于实际入口目录。报告记录入口路径与相关文件散列，不把其他目录的同名副本当作运行入口，也不宣称已对进程内的 Python 字节码做校验。

只被动监听现有反馈：

```bash
python3 scripts/deployment/audit_firmware_feedback.py \
  --config config/legacy-import-20261124/motors.legacy.yaml \
  --output logs/firmware-audit/feedback.json --seconds 2
```

工具按 USB 序列号核对总线，仅调用 CAN 接收接口；记录内核接收时间，排除本机回显、过期帧和异常帧。它不运行旧驱动构造函数，不发送查询、使能、失能、设零或运动报文，不改 CAN 接口与服务。

2026-11-24 的两秒采样收到完整 18 电机新鲜反馈。原报告给出 6 个 `enabled` 解释、12 个 `ambiguous`，该状态结论遗漏了官方故障码 `3/4/5`，现已撤回；采样字节、计数和时间保留。2026-11-26 离线复核得到 18 个 `ambiguous`，这不等于确认 18 台电机有故障。两侧均观察到：

| 命令 ID | 反馈首字节 | 按官方完整 ID 公式得到的 ERR 候选 |
|---|---|---|
| `0x11/0x12/0x13` | `0x11/0x12/0x13` | `0`（失能）、`1`（使能） |
| `0x21/0x22/0x23` | `0x31/0x32/0x33` | `1`（使能）、`3`（输出轴标定异常） |
| `0x31/0x32/0x33` | `0x31/0x32/0x33` | `0`、`1`、`3` |

协议依据为达妙官方仓库的 [J4310 V1.1 使用说明书 V1.3](https://github.com/dmBots/DM-J4310-2EC/blob/master/manual/DM-J4310-2EC%20V1.1%20%E5%87%8F%E9%80%9F%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6%20V1.3%202026-09-14.pdf)，Git blob 为 `a3dd3d5b130a763103d06aefc5e32c15f9f981bd`。第 12 页列出反馈公式与故障码：`3` 为输出轴标定异常、`4` 为传感器输出异常、`5` 为电机编码器标定异常。第 26 页明确建议 CAN_ID 小于十进制 16，以免与报错类型冲突。当前 ID 超出这个建议范围，按位或会丢失部分状态信息；这与 SocketCAN 收发方式无关。该手册证明协议来源，不代表已读取现场每个电机的固件版本。

例如 `0x21 | (1 << 4)` 与 `0x21 | (3 << 4)` 都是 `0x31`，所以不能从这个字节唯一判断使能或故障。若单纯取高四位，该字节会被解释为故障 `3`，也不能在未确认编码时直接据此判定电机有故障。没有足够证据时保留未知状态，不能用“刚刚发过使能命令”代替固件确认。

可离线复核旧报告，原文件保持不变，不读取当前进程、不打开 CAN：

```bash
python3 scripts/deployment/audit_firmware_feedback.py \
  --review-report logs/firmware-audit/feedback.json \
  --output logs/firmware-audit/feedback-official-review-20261126.json
```

新报告保留每项旧解释、样本数、采样时间与原文件 SHA256，并注明所有帧年龄和 `complete_fresh_feedback` 来自原采样，不表示当前仍在线。实际 ID 重编号需要单独进行实机配置和验收；可以让左右两条独立总线分别使用 `1..9`，反馈 Master ID 单独核对。当前不修改电机 ID，不为解除联锁强行认定状态。

原 TCP `get_states.enabled` 来自 C++ 的 `state_shm_data_[i].enable_flag = cmd_enable_flag[i]`，表示驱动命令输出开关。本次读取该标志为全部关闭，同时收到上述原始反馈；两个字段含义不同。后续真实使能/失能验收需要可辨认的状态证据，当前报告的 `encoding_confirmed` 保持 `false`，现有 Docker 启动联锁继续生效。

## 更新协议修正镜像

在已有 migrated 镜像的 Jetson 部署目录中执行；构建和测试均无需 CAN 设备、ROS 外部网络或软件源下载：

```bash
docker image inspect hexapod-platform:physical-20261124-migrated
docker build --network=none --pull=false \
  --build-arg BASE_IMAGE=hexapod-platform:physical-20261124-migrated \
  -f deploy/docker/Dockerfile.config-migration \
  -t hexapod-platform:physical-20261126-protocol .
```

构建文件会重新编译 `hexapod_can` 与 `hexapod_hardware` 并执行相应测试。该命令只构建新标签，不切换服务、不启动实机控制容器。新镜像只有实际构建及测试通过后才能记录为已部署。

镜像构建与 dry-run 回归 → 只读观察 18 关节及丢帧状态 → 台架单关节/单腿 → 有支撑的站立 → 低速 `/cmd_vel`。当前实机初始循环配置为 200 Hz，最终频率由双总线载荷和 Jetson 调度实测决定。
