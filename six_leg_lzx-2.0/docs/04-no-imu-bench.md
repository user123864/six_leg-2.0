# 无 IMU 台架运行与验收

目标是固定机身后的单关节和单腿测试。该入口不运行步态、不发布机身里程计，
也不代表自由站立或行走。控制链为：现场操作 → bench_node → 电机命令控制器 →
标定坐标转换与真实反馈检查 → SocketCAN → 电机。

2026-12-02 已完成两种固件的代表电机通信超时测试，并将 18 台 TIMEOUT=2000
（名义 100 ms）保存及掉电复测。当前软件镜像为 `hexapod-platform:bench-20261202-safety`，
包含默认停止的 GPIO 急停输入节点。2026-12-04 已按需求增加独立的软件急停源，
当前镜像改为 `hexapod-platform:bench-20261204-software-estop`；本阶段不依赖 GPIO 接线。
机械零位和限位尚未确认。
详情见 [当日验收](safety-validation-2026-12-02.md)。

## 配置与启动

先完成 `deploy/robot/jetson/bench-20261201/joint-calibration.csv` 中的现场测量，
并生成全部 18 关节的实际电机配置。配置必须有 `profile.coordinate_alignment_confirmed: true`、
每个电机的 `calibration` 和 `operating_limits`。保留实际确认的协议量程、地址和适配器序列号。
迁移配置仍含 `calibration: null` 时会拒绝运行，不填入默认零位绕过检查。

确认机身支撑。按 [软件急停说明](software-estop.md) 启动软件源、检查状态并明确复位，
再启动台架。`physical.sh` 会检查软件源在线且已复位。该模式没有独立于 Nano/CAN 的断电保证。
新旧控制入口必须互斥，CAN 接口由现场当前的独立维护进程保持。

```bash
export HEXAPOD_BENCH_IMAGE=hexapod-platform:bench-20261204-software-estop
export HEXAPOD_BENCH_JOINT=lf_coxa_joint
bash scripts/deployment/physical.sh bench /path/to/confirmed-motors.yaml
```

启动时硬件保持 inactive，只有状态广播器和台架节点启动。
同一容器 ROS 环境下，先检查 `/hexapod_bench/status`，核实反馈和参数后，
通过 controller_manager 显式激活硬件并加载、激活 motor_command_controller。
硬件激活会先发送失能并要求固件新鲜确认；状态歧义或缺失时激活失败。
之后节点 ready 仍不输出带增益命令，直到调用 `/hexapod_bench/arm`。

```bash
ros2 service call /hexapod_bench/arm std_srvs/srv/SetBool '{data: true}'
```

arm 从实际测量角开始保持选中关节，最多持续 3 秒。`/hexapod_bench/targets`
接收带当前时间戳的 `sensor_msgs/JointState`：name 仅含选中的关节，position 是
URDF 绝对关节角；velocity/effort 留空。拒绝过期目标、未选中关节、超出初始角 ±2°
或超出实测行程的目标。不能把当前角度未知时的固定零角作为目标。

参考速度最多 0.05 rad/s，kp 最大 5、kd 最大 0.2，预计力矩和反馈力矩预算最多 0.5 N·m，
并与配置的更小上限取交集。这些是首轮软件测试预算，仍需实物整定。
其他关节输出零增益、零前馈；物理后端仍要求全部 18 电机的有效反馈及固件状态确认。

反馈、急停状态或命令过期，急停触发，多命令来源，越限，以及 3 秒会话结束都会停止。
台架节点发送零增益停止请求；物理后端执行失能并核验固件反馈。
节点状态仅表示停止请求，不是固件失能确认。会话结束后需重新检查并恢复硬件生命周期、
重启台架节点，不能自动重放动作。正常关闭前也需核对真实失能结果。

## 软件验收

```bash
docker build --network=none --pull=false \
  -f deploy/docker/Dockerfile.software-estop -t hexapod-platform:bench-20261204-software-estop .
HEXAPOD_BENCH_IMAGE=hexapod-platform:bench-20261204-software-estop \
  bash scripts/deployment/validate_bench.sh
```

验收容器使用 `--network none`，不挂载设备。台架节点以合成输入验证显式 arm、
目标范围、会话结束、反馈丢失、重复时间戳、急停及输入超时、未标定拒绝和故障锁存。
真实 C++ 控制器使用 dry-run 硬件，验证 bench 无里程计运行、急停与命令超时清零，
并验证 locomotion 模式仍要求里程计；另回归原步态和 dry-run。

只读参数检查用 `scripts/deployment/read_motor_parameters.py`，默认只发送寄存器读取
`0x33`，记录软件版本原始值、模式、地址、量程及通信超时；加 `--query-state` 会另发
官方 SDK 的只读状态刷新 `0xCC`，记录电机轴位置/速度/力矩与状态解释。两者都不使能、
不写参数或 Flash。`0x0D/hw_ver` 在当前手册中是保留字段，不能作为已确认的硬件版本。
软件寄存器的 ASCII 解读也不能代替驱动板硬件识别。
被动反馈审计使用 `audit_firmware_feedback.py`，完全不发送 CAN 报文。
接口 UP 只证明接口存在，实际电机在线需新鲜反馈或参数响应证明。

部署结果见 `no-imu-deployment-2026-12-01.md`。
