# 软件急停

本阶段按需求仅实现软件急停。用户使用一个停止入口，“全部失能”作为同一入口的别名。
急停比一次失能多出停止锁存、拒绝后续运动和明确复位；底层不再增加另一套 CAN 失能发送器。

```text
SSH 命令 estop.sh stop（或 disable-all）
  → /hexapod_software_estop/stop：锁存停止
  → 50 Hz /hexapod/estop=true
  → 电机命令控制器清零 kp、kd、前馈力矩并锁存
  → 已激活的物理后端停止运动，向 18 台发送现有 FD 失能帧
  → 物理后端核验新鲜 Disabled 反馈；缺失则报错，不宣称成功
```

软件源本身不访问 CAN、不使能、不修改参数，不把软件 ACK 当成电机 ACK。
`motor_disable_confirmed=null` 表示该节点没有确认电机状态，不能解释为“已失能”。
当前控制链未激活时，软件源只维持停止许可，不能控制其他程序自行使能的电机。
旧 `hexapod.service` 必须保持 inactive；旧单电机服务/GUI不属于这条 ROS 停止链，不能与之混用。

## Nano 上的操作

在 `/home/robot/hexapod_platform_docker/20261201_noimu` 执行：

```bash
bash scripts/deployment/estop.sh start
bash scripts/deployment/estop.sh status
bash scripts/deployment/estop.sh stop
```

`disable-all` 是 `stop` 的别名，操作界面可以只保留“急停/全部失能”一个按钮。
停止服务确认后才返回成功；服务不可达或无回复返回非零，状态为未知。
首次启动、容器重启和 Nano 重启后默认锁定。容器设置 `unless-stopped`，随 Docker 自动恢复，
不自动恢复释放许可。独立容器不持有 CAN 设备，也不启动任何运动节点。

准备恢复时，先停止原运动会话并检查现场、反馈和故障，再执行：

```bash
bash scripts/deployment/estop.sh reset
```

`reset` 只释放软件源，既不发送使能，也不重放旧目标。停止锁存已进入的控制器、台架、步态节点
仍需重启/重新配置；真实后端的故障锁存也需按生命周期重新检查，再由操作者明确激活、arm。
应先 reset，再启动新的台架/运动会话，以免启动时的停止状态锁住新控制器。
仍有电机命令发布者时会拒绝复位；发布者退出且静默至少 0.2 s 后才允许复位，
确保旧的 0.1 s 命令缓冲先过期。
标定、坐标与限位检查继续保留；软件急停完成不代表目前已具备运动或行走条件。

本轮节点与物理入口默认使用 ROS_DOMAIN_ID=63、ROS_LOCALHOST_ONLY=1。
主机网络的两个容器共享 IPC，供 Fast DDS 传递本地数据；两端须保持相同域和本地通信设置。
软件源与 GPIO 源只运行一个。发现重复的 `/hexapod/estop` 发布者会停止并拒绝复位，
移除重复源后仍需明确 reset。

## 软件能覆盖的故障

| 情况 | 结果 |
|---|---|
| 发出 stop / disable-all | 锁存停止，经现有控制器与物理后端执行失能 |
| reset 后旧控制程序继续发目标 | 已锁存的控制器不接受恢复，需重建会话 |
| 急停源退出或丢失心跳 | 控制器 0.1 s 新鲜度检查清零，真实后端失能/故障锁存 |
| 控制程序退出、Nano 故障或 CAN 中断 | 电机已配置的名义 100 ms 通信超时提供兜底；本轮未重复实测 |
| SSH/操作者终端断开 | 不等同于急停触发；软件源在 Nano 上继续运行 |
| 软件已停止，但没有电机反馈 | 失能未确认，不能显示为“全部失能成功” |

50 Hz 与超时阈值是软件配置，不是硬实时停止时间保证。该方案依赖 Nano、操作系统和 CAN，
不能提供独立硬件断电功能。失能后关节也不保证保持负载姿态，因此当前测试仍应保持机身支撑。

2026-12-04 新增单电机会话后台后，GUI/SSH 断开会使该会话的 0.5 秒客户端租约过期，
从而停止并锁存软件急停。上表 SSH 说明仅描述独立急停源本身；
单电机后端另外执行该租约保护。运行中或未确认失能时，软件源拒绝复位。

## 验收

`check_software_estop.py` 在 `--network none` 容器内，以真实 C++ 控制器和 dry-run 硬件检查：
默认停止、明确复位后仍不自动恢复、停止后清零、急停源强制退出后的超时保护、重启锁定、
多源冲突和拒绝复位。隔离测试不连接 CAN，也不代表实机带载急停时间或 18 台电机失能的现场验收。

```bash
bash scripts/deployment/validate_bench.sh
```

2026-12-04 已部署至 Nano，镜像为 `hexapod-platform:bench-20261204-software-estop`，
ID 为 `sha256:f60be61c3d7500a9e79dae6c66320575fbe281a26fccd29d42e09b07ceea775a`。
软件急停、台架、控制器、步态与 dry-run 五组隔离回归均通过。
Nano 上的 start、reset、disable-all、status 与跨容器查询均通过，停止状态确实拒绝运动入口放行。
收尾时仅 `hexapod-estop` 容器运行且锁定；旧控制服务、CAN 维护服务和 CAN 健康服务均 inactive。
本轮没有发送 CAN 命令，没有实机使能或运动，也没有进行带载急停验收。
日志保存在部署目录 `logs/20261204_software_estop/`，本地副本在
`output/deployment/20261204_software_estop/logs/`。
