# 整机控制初版安装记录（2026-12-10）

2026-12-13 已部署后续速度更新版，当前地址、镜像、速度和默认时长请以
[运动速度更新记录](motion-speed-update-2026-12-13.md)为准。下文保留初版安装过程。

## 安装状态

Nano：`robot@192.168.31.124`，部署根目录：
`/home/robot/hexapod_platform_docker/20261201_noimu`。

- 新镜像：`hexapod-platform:whole-body-20261210-initial20`。
- 镜像 ID：`sha256:e480c2b814f92af7439baca49a1266d21e841f858bb5a417f3542cc3e735aeee`。
- 新控制容器：`hexapod-single-motor`，CAN 重连恢复后已启动，后台处于 idle。
- 当前配置：`config/coordinates-20261204/motors.bench.yaml`。
- 启动入口：`bash scripts/deployment/single_motor.sh start`，默认使用上述新镜像。
- 旧容器：`hexapod-single-motor-backup-20261210-initial20`，停止且关闭自动重启。
- 原配置及原启动脚本：`output/20261210-initial20/rollback/`。

首次切换时 CAN 重建失败，已自动回滚。之后按用户“先完成软件安装”的指示，
安装新配置、启动脚本并创建新容器，未启动控制进程，未发送使能或运动命令。
原有电机配置行和 CAN 适配器身份配置与安装前一致。

后续重连已完成：停止重新运行的旧 `hexapod.service`，恢复独立 CAN 服务，
重启控制容器重新绑定接口，并仅清除已确认的 0xD 通信超时故障。
18 台均已核实反馈新鲜、状态为正常失能；后台 `idle`、`ready=true`、
`disable_confirmed=true`，软件急停锁定。恢复过程未发送使能或运动命令。
实际回执经 GUI 同一解析器验证通过，证据为
`output/deployment/20261210-can-rebind/restored-status.json`。

## 初版行为

整机页面默认数据组为 18 台电机均使用 Kp=20、Kd=0.5。
可手动选择已有仿真参考数据组；切换数据组使之前的预检令牌失效，不自动执行。

站立电机目标角为六腿分别 coxa=0°、femur=-35°、tibia=110°，
默认平滑过渡 12 秒，从当前反馈姿态开始。保留用户确认的机械范围：
coxa -50°～50°，femur -90°～10°，tibia -10°～130°（2026-12-10 用户确认）。

整机模式参考角速度预算为 1 rad/s，实际反馈速度保护阈值为 2.5 rad/s。
短时力矩预算按 coxa/femur/tibia 分别为 3/6/6 N·m；超过连续 3 N·m
的累计过载预算为 10 秒。这些是整机模式的独立参数，单电机、单腿原预算保留。

站立到位后持续保持；GUI 心跳中断、急停或反馈异常均沿现有链路全部失能。
软件初版开放支撑站立的显式执行入口；实机步行保留单独的放行标志
`walking_enabled: false`，站立与落地承重验收前只支持步行规划预览。
该初版未完成真实承重站立、行走验收，也没有把仿真结果标作实机成功。

## 已完成验证

- 新镜像内 42 项现有后端测试及 9 项整机测试全部通过。
- 本机 68 项 GUI 测试全部通过。
- 既有 C++ 步态测试 344753 项检查通过。
- 使用安装配置，在无网络、无 CAN 的隔离容器中验证 18 关节站立规划、
  步行 IK 和手动数据切换。
- 默认步行规划峰值参考关节速度约 0.950 rad/s，最大 IK 误差约 1e-7 m。
- 镜像、配置及启动脚本的实际安装状态已核对。

本机证据位于 `output/deployment/20261210-initial20/`，包括
`planner-verification.json` 与 `installation-verification.log`。

## 断开故障及重连步骤

右侧 USB-CAN（序列号 `E56E4AD30697345AAA7D438427C50194`）出现 USB 通信错误，
软件复位后内核报枚举失败 `-110/-71`。左侧适配器重新插入后由 ttyACM1
变为 ttyACM2，原 can1 丢失。当时用户暂时无法进行现场插拔，要求先完成软件安装。
之后两路接口恢复，但旧服务占用 CAN 导致新启动入口拒绝运行，已停止旧服务。
再次单独重启 CAN 服务后，Docker 内旧 SocketCAN 连接报 `No such device`，
重启容器后恢复。18 台曾回报 0xD；按既有 watchdog 清理流程，仅针对已确认的
通信超时执行清错和失能，再逐台核验状态 0。未改动电机寄存器或零位。

恢复 USB 连接后，电机动力电源需要接通才能通过启动时的只读寄存器校验。
在 Nano 部署目录运行：

```bash
sudo docker stop -t 5 hexapod-single-motor
sudo systemctl restart hexapod-can.service
# 等待两路 CAN 创建完成，再启动唯一的控制容器。
bash scripts/deployment/single_motor.sh start
bash scripts/deployment/single_motor.sh status
```

CAN 接口重建后，原进程的 SocketCAN 连接会失效；如果先重启了 CAN 服务、
尚未重启控制容器，需要执行 `bash scripts/deployment/single_motor.sh restart`。
`ip` 显示 `UNKNOWN` 不表示该类 SLCAN 接口故障，应同时检查 UP、实时反馈和后台状态。

服务启动会先发送全部失能，并保持软件急停锁定，不自动执行站立。
需要确认 18 台新鲜失能反馈及姿态有效后，在 GUI 中单独预检并显式执行。

本机打开更新后的界面：

```bash
cd /home/lee/six_leg-2.0/six_leg_lzx-2.0
.venv-platform/bin/python -B tools/desktop/hexapod_gui.py --whole-body
```

选择“整机站立 / 行走”页。默认“全零参考”仅预览；实际动作必须选择
“当前实机反馈”，先复位急停、预检，再单独点击执行。
