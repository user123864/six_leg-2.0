# Jetson 无 IMU 台架部署记录

本记录保存 ID 迁移前的软件部署和现场检查。随后两路命令 ID 已修改为 1～9，
全部 18 台取得保存回执并确认失能，原先的状态歧义已消除；当前地址与掉电复测状态
以 [ID 迁移记录](id-migration-2026-12-01.md) 为准。

2026 年 12 月 1 日，通过 SSH 连接 `robot@192.168.31.124`，确认设备为 NVIDIA
Jetson Nano Developer Kit，ARM64，内核 4.9.253-tegra。旧文档地址 `.84` 不可达。
用户确认机身已固定、现场有硬件急停且有人配合；ROS 急停状态采集仍需接入和验收。

## 已部署内容

- 独立目录：`/home/robot/hexapod_platform_docker/20261201_noimu`。
- 最终镜像：`hexapod-platform:bench-20261201-verified`。
- 镜像 ID：`sha256:349fe8a0b12dd9b3fcee78a34d8bb2c560231e50def2208296a892633998ff8c`。
- 原镜像及配置保留。旧控制、独立 CAN 和监控三个 systemd 服务在连接时均为 inactive，
  结束时仍为 inactive。通信排查时仅重建了左路 slcand 连接，随后恢复原 `-s8` 配置；
  右路未重建，两路最终均 UP，左右序列号映射不变。
- 左路按 USB 序列号确认是 `can1`，右路是 `can0`，主机 MTU 16，slcand 速度选择器 `8`。
- 备份：远端 `backup/config-and-host-tools.tar.gz`，以及 `backup/previous-deployment-config/`。

旧宿主服务实际使用的 `systemd/jetson_joint.py`、`jetson_joint_lifecycle.py`
已在确认与备份一致后安装协议修复；没有重启服务。修复覆盖故障码 3/4/5，
歧义反馈不再确认使能，历史使能请求不能放行点动。宿主 Python 3.6 的 8 项回归通过。

新增 ROS 台架入口 `hexapod_bringup/bench.launch.py`，以真实关节反馈执行有限的关节轨迹，
不需要 IMU 或机身里程计，不启动 gait。命令控制器显式选择 bench 模式后仍保留急停和
命令新鲜度检查；默认 locomotion 模式保留原里程计联锁。硬件层反馈、预计力矩、固件
状态和失能确认检查继续生效。运行方法与约束见 [台架说明](04-no-imu-bench.md)。

## 验证结果

| 检查 | 结果与范围 |
|---|---|
| ARM64 构建与 CTest | 4 个包构建成功；15 tests，0 errors/failures/skipped |
| 台架节点 | 7 个场景通过：正常会话结束、急停、关节丢失、急停输入丢失、重复时间戳、目标越限、未标定拒绝 |
| 实际 C++ 控制器 | dry-run 硬件验证 bench 不依赖里程计，命令/急停超时清零，急停锁存；locomotion 缺里程计仍阻止输出 |
| 原实机步态适配器 | 合成输入回归通过；没有装载 CAN 硬件 |
| 默认 dry-run | 原 smoke 回归通过，18 关节回显正常 |
| 本地回归 | 补充只读状态查询后，17 项部署工具、8 项协议生命周期、6 项台架核心检查通过；桌面改动完成语法检查，未在本轮启动 Qt GUI |

最终镜像在 `--network none`、无设备挂载的临时容器中完成上述四组运行验收，退出码均为 0。
全部测试容器已退出，无新控制容器常驻。没有在现场启动 ROS 台架控制或激活硬件。

初次台架检查前六个运行场景通过，第七个未标定场景因保护性零输出触发了过强的
“完全无消息”断言；修正为“arm 前无带增益/力矩输出”后，七场景全部重测通过。
首次记录保留在 `logs/bench-acceptance`，最终完整记录在 `logs/verified-acceptance`。
只读审计原先假定旧服务总在运行，遇到 MainPID=0 会丢弃采样报告；本轮已修复并测试。

## 现场检查与剩余条件

用户确认电机电源已接通、急停已释放后，继续排查。左路适配器连接按原配置重建后，
随后两轮查询均取得全部 18 台的寄存器响应，关键参数复读一致；两路均恢复响应的具体
原因未被隔离证明，不能把恢复唯一归因于左路重建。适配器 V/N/F ASCII 诊断命令没有回复，
不据此判定适配器故障。

| 实际读取项 | 结果 |
|---|---|
| 参数与按需状态 | 18/18 台寄存器查询成功；18/18 台 0xCC 状态刷新有回复 |
| 控制模式 | 全部 CTRL_MODE=1，即 MIT 模式 |
| 地址映射 | ESC_ID、MST_ID 均与当前配置一致 |
| 协议量程 | 全部 PMAX=12.5、VMAX=30、TMAX=10，与当前编解码一致 |
| 软件版本寄存器 ASCII 解读 | 16 台 5017_04；rf_tibia_joint 和 rm_coxa_joint 为 7038_02 |
| 通信超时寄存器 | 全部 TIMEOUT=0，尚不能作为通信看门狗有效的验收证据 |
| 状态解释 | 6 台可解释为失能，12 台有 ID 与状态位重叠歧义，未确认使能或故障 |
| 驱动板硬件版本 | 未确认；当前手册的 0x0D/hw_ver 是保留字段，原值未当作硬件版本 |

持续被动监听仍没有自动状态反馈。官方 SDK 明确说明状态在命令或只读刷新后更新；
因此“无连续反馈”与“查询可通信”需分别记录。只读查询获得的角度属于电机轴坐标，
没有已确认的实物姿态对应，未将其填作 URDF 零位或运行限位。

首次检查发送 18 个参数读取请求；后续两轮发送 198 个寄存器读取、以及 198 个寄存器读取加
18 个状态刷新。累计 432 个只读请求，未发送使能、失能、运动、参数写入或 Flash 保存指令。
原始报告保存在 `logs/motor-parameters-after-left-reopen.json` 与
`logs/motor-parameters-with-state.json`，汇总在配置目录的 `motor-inventory.json`。

进入实物动作前尚需：

1. 核实两种软件版本对应的实际驱动板型号；不据版本差异直接升级固件。
2. 解决反馈状态歧义，必要时逐台确认并调整 CAN_ID；通信超时参数需配置并实测保护效果。
3. 完成全部关节零位、方向和保守运行范围测量，生成真实标定配置；当前模板不包含假定数值。
4. 接入现场急停状态发布，验证信号中断、实际停止及固件确认。
5. 按单关节、单腿顺序进行现场动作验收；无 IMU 台架软件通过不等于自由站立或行走通过。

标定模板：[joint-calibration.csv](../deploy/robot/jetson/bench-20261201/joint-calibration.csv)。
本地下载报告目录：`output/deployment/20261201_noimu/logs/`。
只读状态刷新依据：[达妙官方 SDK](https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py)。
0x0D 保留字段及 TIMEOUT 的 50 微秒计数单位依据项目归档的官方 J4310 V1.1 手册 V1.3。

## 回退

当前没有运行新的硬件控制服务，因此无需切换控制权。若需要恢复旧工具文件，
在远端部署目录、确认旧服务停止后，仅提取备份中的两个工具文件：

```bash
sudo tar -xzf backup/config-and-host-tools.tar.gz -C / \
  home/robot/dual_side_control/systemd/jetson_joint.py \
  home/robot/dual_side_control/systemd/jetson_joint_lifecycle.py
```

该操作不恢复或启动服务，不变更 CAN 配置。原 migrated、verified 及 dry-run 镜像均保留。
