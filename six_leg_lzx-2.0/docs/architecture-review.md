# 六足机器人控制栈架构评审
## —— 以 open-dog-damiao 为参照的移植建议

> 评审对象：`six_leg_lzx-2.0/ros2_ws`（ROS 2 Humble，18×DM4310，双 CAN）
> 参照对象：`open-dog-damiao/src/代码/src`（ROS 1，12×DM6248P，双 CAN-FD）
> 日期：2026-11-07

---

## 0. 结论摘要

1. **参照仓库不是宇树官方代码。** 它是 `qiayuanl/legged_control`（OCS2 NMPC + WBC）的 ROS 1 移植版，把宇树 A1 的硬件层换成了达妙电机。
   宇树官方只有 `unitree_legged_sdk` / `unitree_ros2`，里面没有这套 MPC/WBC 栈。
   `legged_control` 上游已声明停止维护。

2. **值得抄的是"分层与契约"，不是代码本身。** 具体是：混合关节五元组接口、硬件层与算法层解耦、
   模型驱动（URDF/Pinocchio）、实时循环与慢速规划分频、安全层独立、状态估计复用关节运动学。

3. **不要照搬算法栈。** 六足 tripod 步态天然静态稳定（任意时刻至少 3 足支撑），
   四足 trot 才必须靠 MPC/WBC 维持动态平衡。起步阶段上 OCS2 是负收益：
   依赖重（Pinocchio + hpp-fcl + OCS2 + qpOASES）、Jetson Nano 算不动、18 自由度 WBC 的 QP 规模比 12 自由度大 50%、调参周期以月计。

4. **当前工程的三层骨架（can / hardware / controllers）方向完全正确，不需要推倒重来。**
   它比参照仓库更干净：无 ROS 依赖的编解码层、生命周期分离、dry-run/vcan 双模式、契约测试。
   真正缺的是"can 之上、hardware 之下"的三样东西：**电机配置与标定、反馈有效性、关节级控制律**。

5. **一个必须先算清楚的硬约束：两路经典 CAN 在 500 Hz × 18 电机下已经饱和（≈100%）。**
   这不是代码问题，是物理问题。要么降频、要么加总线、要么上 CAN-FD、要么把实时环下沉到 MCU。
   详见 §7.1。

---

## 1. 我读了哪些文件

### 1.1 当前工程（`six_leg_lzx-2.0`）

| 文件 | 作用 | 评价 |
|---|---|---|
| `hexapod_can/src/motor_can_converter.cpp` | MIT 编解码、量程、生命周期帧 | 位域正确，缺状态位与温度解析 |
| `hexapod_can/src/socket_can_interface.cpp` | SocketCAN 同步收发 | `receive` 用 `poll(0)` 非阻塞，正确；`send` 是阻塞写，有 RT 风险 |
| `hexapod_can/src/dual_can_motor_manager.cpp` | 索引↔(总线,ID) 路由 | 纯路由/IO 分离，设计好；无 per-motor 缓存 |
| `hexapod_can/config/motors.yaml` | 18 电机地址表 | 缺 `direction` / `zero_offset` / 电机固件配置 |
| `hexapod_hardware/src/hexapod_system_hardware.cpp` | ros2_control 插件 | 契约钉得死；错误处理过刚（一次失败就 ERROR） |
| `hexapod_controllers/src/motor_command_controller.cpp` | 18 路五元组直通 | 超时清零策略会让机器人"瘫掉" |
| `hexapod_bringup/launch/control.launch.py` | 启动编排 | 缺 IMU、步态、安全、诊断 |
| `hexapod_description/urdf/*.xacro` | 18 关节模型 + 足端 frame | 足端 frame、IMU frame 已就位，很好 |
| `hexapod_description/mujoco/hexapod_dynamic.xml` | 500 Hz 权威物理模型 | 18 力矩执行器，±7 N·m |
| `test/check_*.py`、`test_*.cpp` | 契约测试 | 思路很好，但各自手抄了一份关节表 |

### 1.2 参照仓库（`open-dog-damiao`）

| 文件 | 内容 | 备注 |
|---|---|---|
| `docs/control_architecture_zh.md` | 837 行完整架构说明 | **作者自己已经列出了 P0/P1 缺陷**，含金量最高的一份文档 |
| `legged_hw/src/LeggedHWLoop.cpp` | 自建 500 Hz read→update→write 循环，FIFO 95 | ROS 1 时代 ros_control 没有主循环，必须自己写 |
| `legged_hw/include/legged_hw/LeggedHW.h` | JointState / ImuSensor / HybridJoint / Contact 四接口 | 混合关节接口是核心契约 |
| `legged_examples/.../DmHW.cpp` | 达妙硬件层（12 电机） | **`write()` 开头清零，下行链路被掐断（P0 bug）** |
| `dmbot_serial/.../damiao.cpp` | 达妙协议、寄存器、使能流程 | 构造函数里 `while(!open)` + `enable_all`，析构里 `std::exit`，不能抄 |
| `legged_controllers/src/LeggedController.cpp` | MPC→WBC→关节命令总控 | 12 关节写死 |
| `legged_estimation/src/LinearKalmanFilter.cpp` | 基座位姿/速度 KF | 结构可复用，维度要改 |
| `legged_interface/`、`legged_wbc/` | OCS2 问题定义 + QP WBC | 暂不需要 |
| `legged_controllers/config/dmgo/{task,reference,gait}.info` | MPC/WBC/步态配置 | 参数体系值得学 |

---

## 2. 血统澄清：它对标的是谁、能不能直接抄

```
unitree_legged_sdk (宇树官方)
        │  A1/Go1 硬件层
        ▼
legged_control (qiayuanl, ROS 1 Noetic)          ← 真正的"范式源头"
   ├─ legged_interface : Pinocchio 模型 + OCS2 最优控制问题
   ├─ legged_estimation: 线性 KF
   ├─ legged_wbc       : 加权/分层 QP
   └─ legged_controllers: LeggedController
        │  把 legged_unitree_hw 换成 legged_damiao_hw
        ▼
open-dog-damiao (ROS 1, DM6248P, CAN-FD, 12 DOF)
```

**关键事实：**

- 上游 `legged_control` README 已标注 *"This software is not supported anymore"*，作者转去做新框架。
- 上游作者明确建议用 **11 代 NUC** 跑，NMPC 能到 ~200 Hz。Jetson Nano（4×A57@1.43 GHz，4 GB）是另一个量级。
- 这套栈在真机上"几小时部署完"的前提是：机器人已经是 A1（12 DOF、已知质量惯量、已知足端、宇树底层已封装好）。
  你的六足是 18 DOF、新机械、新模型，前提全部不成立。

**所以：抄架构，不抄算法；抄契约，不抄常量；抄安全思想，不抄它的线程模型。**

### 2.1 明确不能抄的 5 处（都是真实缺陷，不是风格问题）

| # | 位置 | 问题 | 后果 |
|---|---|---|---|
| 1 | `DmHW.cpp:131-137` | `write()` 开头把 12 组 `pos_des/vel_des/kp/kd/ff` 全清零 | 控制器算出的力矩一帧都没下发，电机永远收零 |
| 2 | `damiao.cpp:130-135` | 析构函数里 `disable_all()` 后 `std::exit(EXIT_FAILURE)` | 任何一次正常析构都会杀进程 |
| 3 | `damiao.cpp:108-128` | 构造函数里 `while(!open) sleep(1s)`，然后直接 `enable_all` | 上电时序不可控，总线没起来就使能 |
| 4 | `DmHW.cpp:56-127` | 接触状态恒 false，估计器改用规划接触 | 触地/打滑无法修正（作者自述这是权宜之计） |
| 5 | `legged_damiao_hw.launch` + `load_controller.launch` | 硬件与控制器分两个 launch，只 load 不 start | 实机启动顺序靠人手敲，没有回滚 |

四条 P0/P1 里有三条是"通信/生命周期"问题，不是算法问题——**这恰好说明你当前工程把力气花在 can/hardware 两层是对的**。

---

## 3. 开源范式横评（我建议各抄哪一段）

| 项目 | 类型 | 值得抄的 | 不值得抄的 |
|---|---|---|---|
| [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control) | ROS1 + OCS2 NMPC/WBC | 混合关节五元组、模型驱动、KF 状态估计、步态/摆动轨迹分层、三份 `.info` 配置体系 | 已停维护；ROS1；12 DOF 写死；依赖过重 |
| [enactic/openarm_can](https://github.com/enactic/openarm_can) | 达妙 C++ CAN 库（Apache-2.0） | **电机驱动的工程范式**：`discover`/`monitor` CLI、CAN 与 CAN-FD 双模、总线配置脚本、错帧可见（bus-off 不自动重启） | 面向机械臂，无实时循环 |
| [jia-xie/python-damiao-driver](https://github.com/jia-xie/python-damiao-driver) | 达妙 Python 驱动 + 协议文档 | **协议真相源**：反馈帧状态位（0x0 使能 / 0x8 过压 / 0xB 过温 / 0xD 掉线…）、`0xFB` 清错、`TIMEOUT` 寄存器、寄存器读写流程 | Python 实现，不能进实时环 |
| [ggldnl/Hexapod](https://github.com/ggldnl/Hexapod) | 六足，Raspberry Pi + Servo2040 | **上下位机分工范式**：实时环永不停、消息只更新"期望状态"、500 ms 看门狗、YAML 一次性下发整机描述、仿真直接跑同一份固件核心 | 舵机方案，非 CAN 力矩电机 |
| [TheKureq/HEXAPOD](https://github.com/TheKureq/HEXAPOD) | ROS2 + Python，18 舵机 | 机器人状态机（idle/walk/rotate/body_manipulation）、腿轨迹 + 步态的组织方式 | 学术项目水平，性能与工程性一般 |
| [chvmp/champ](https://github.com/chvmp/champ) | 四足 ROS 框架 | 步态/足端规划与 controller 的拆分方式、`quadruped_controller` 的节点划分 | 四足，且偏"能走"而非"走得稳" |
| 你们自己的 `check_*_contract.py` | 契约测试 | 继续扩展成"跨包一致性测试" | — |

**一句话选型：**
- 通信与电机 → 学 `openarm_can` + `python-damiao-driver` 的协议细节；
- 上下位机分工与看门狗 → 学 `ggldnl/Hexapod`；
- 控制分层与接口 → 学 `legged_control`；
- 算法栈（MPC/WBC）→ 现阶段不引入，最多借鉴它的"摆动轨迹 + 步态时序"两个模块。

---

## 4. 六足 vs 四足：为什么不能照抄控制栈

| 维度 | 四足（参照仓库） | 六足（你的机器人） | 架构含义 |
|---|---|---|---|
| 自由度 | 12 | 18 | WBC 决策变量 42 → 66，QP 规模 +57% |
| 稳定裕度 | trot 时 2 足支撑，动态平衡 | tripod 时 3 足支撑，静态稳定 | **不需要 MPC 就能走** |
| 步态 | trot/pace/bound（动态） | tripod/wave/ripple（准静态） | 时序表 + 摆动轨迹足够 |
| 失效代价 | 摔倒 | 摔倒（更重、更贵） | 安全层权重更高 |
| 计算量 | NUC 跑 200 Hz NMPC | Jetson Nano | 必须砍算法或砍频率 |
| 建模 | 浮动基 + 4 点接触 | 浮动基 + 6 点接触 | Pinocchio 可用，但 MPC 约束翻倍 |

**核心判断：** 六足的"第一版能走"，正确答案是
**机身位姿控制 + 足端轨迹 + 解析 IK + 关节 PD（MIT 五元组）**，
而不是 NMPC。等 tripod 走稳、有了可靠的接触与里程计，再谈 MPC 也不迟；
那时更该考虑的是轻量单刚体 MPC（50–100 Hz）或 VMC/QP 力分配，而不是 OCS2 全质心模型。

---

## 5. 建议的目标架构

```
┌──────────────────────────────────────────────────────────────┐
│ 交互层   /cmd_vel  /joy  /gait_command  /emergency_stop       │  非实时，10–50 Hz
├──────────────────────────────────────────────────────────────┤
│ 步态与规划  hexapod_gait                                      │
│   GaitScheduler(tripod/wave/ripple) → 支撑相/摆动相            │
│   BodyPoseController(高度/roll/pitch/yaw) → 足端目标           │
│   SwingTrajectory(Bezier) + Raibert 落足点                     │
│   LegIK(解析解, 3 DOF) → q_des                                 │
│        ↓ 18×(q_des, dq_des, tau_ff, kp, kd)                   │
├──────────────────────────────────────────────────────────────┤
│ 关节控制  hexapod_controllers                                  │
│   mit_joint_controller: 限幅 / 斜率限制 / 腿长约束 / 软限位     │  ★ 500 Hz（RT）
│   （现有 MotorCommandController 降级为调试用直通口）            │
├──────────────────────────────────────────────────────────────┤
│ 硬件抽象  hexapod_hardware                                     │
│   状态缓存(时间戳/有效性/故障) + 看门狗 + 使能状态机 + 安全闸   │  ★ 500 Hz（RT）
├──────────────────────────────────────────────────────────────┤
│ 总线与协议  hexapod_can                                        │
│   codec(纯函数) / route((总线,ID)↔索引) / transport(SocketCAN) │
├──────────────────────────────────────────────────────────────┤
│ 设备  can0 ── 9×DM4310        can1 ── 9×DM4310                │
└──────────────────────────────────────────────────────────────┘

旁路（非实时）：
  hexapod_estimation  IMU + 腿运动学 → 机身位姿/速度(odom)
  hexapod_safety      监督节点：命令/反馈/IMU 超时、温度、状态位、急停
  hexapod_sim         MuJoCo 实现同一个 hardware_interface
```

### 5.1 关键设计原则（与参照仓库的差异）

1. **步态与 IK 必须进实时环。**
   参照仓库的 `TargetTrajectoriesPublisher` 走话题、10 Hz；六足的摆动相只有 0.2–0.3 s，
   靠话题驱动的 IK 会产生相位抖动。
   → 把 `hexapod_gait` 做成 **controller 插件**（和 `mit_joint_controller` 同进程），
   话题只用于下发"意图"（速度、机身高度、步态类型）。

2. **不要自建硬件主循环。**
   参照仓库的 `LeggedHWLoop` 是 ros_control 的历史包袱；
   `ros2_control_node` 已经提供 `<update_rate>` 的 `read→update→write` 节拍。
   你现在的 `control.launch.py` 已经是对的，保持。

3. **不要为"模仿"引入接收线程。**
   参照仓库每条总线一个接收线程 + 互斥量；你现在在 `read()` 里 `poll(0)` 排空队列，
   在 9 帧/2 ms 的量级下更简单、更确定、无线程同步问题。**这是你比它好的地方，别改回去。**
   只需要补：每电机最后反馈时间戳、有效性、连续错误计数。

4. **命令超时不能清零。**
   现在 `MotorCommandController::update()` 超时后把 5 个接口全写 0（`kp=kd=0`），
   等于瞬间失去所有支撑力矩，机器人会直接趴下。
   应改为分状态策略：站立态 → **保持上一帧位置 + kp/kd**；行走态 → 减速到停；
   故障态 → **阻尼（kp=0, kd=3）** → 再失能。参照仓库急停用的就是 `kd=3` 的纯阻尼。

---

## 6. 三个硬约束的量化核算（先算再写代码）

### 6.1 CAN 带宽：500 Hz × 18 电机在两路经典 CAN 上已经饱和

MIT 帧是 8 字节标准帧。CAN 2.0A 单帧位数：

```
SOF 1 + ID 11 + RTR 1 + IDE 1 + r0 1 + DLC 4 + DATA 64
+ CRC 15 + 界定 1 + ACK 2 + EOF 7 + IFS 3 = 111 bit（未计位填充）
```

DmHW 每收到一条命令回一帧反馈，所以每条总线每周期 = 9 命令 + 9 反馈 = 18 帧。

| 控制频率 | 每总线帧/秒 | 1 Mbit/s 下的总线占用（111 bit/帧） | 结论 |
|---|---|---|---|
| **500 Hz（当前配置）** | 9 000 | **≈ 99.9 %** | 物理不可行（加上位填充会 >100%） |
| 333 Hz | 5 994 | ≈ 66 % | 可跑，余量小 |
| 250 Hz | 4 500 | ≈ 50 % | 推荐下限 |
| 200 Hz | 3 600 | ≈ 40 % | 稳 |
| 125 Hz | 2 250 | ≈ 25 % | 很稳，但摆动相粗糙 |
| CAN-FD 500 Hz（1M/5M） | 9 000 | ≈ 35–40 % | 推荐（若硬件支持） |

**三条出路，按推荐度排序：**

1. **CAN-FD（1 Mbit/s 仲裁 + 5 Mbit/s 数据）。** 达妙较新固件支持，`openarm_can` 也是这个路线；
   参照仓库用 `damiao::canfd` + `CANFD_BRS`。
   但你的 USB-CAN 适配器与内核要支持 FD（参照仓库专门编了 `5.15/gs_usb.ko`，说明它踩过这个坑）。
   Jetson Nano 的 JetPack 内核较老，**必须先实测 `ip -details link show can0` 与 `candump can0,0:0,#FFFFFFFF`**。
2. **降到 250 Hz，或把 18 电机拆成 3 条总线（6/6/6）。**
   250 Hz 对 tripod 步态完全够用（摆动相 0.3 s = 75 个控制周期）。
3. **把实时环下沉到 MCU（STM32H7 + 2×CAN-FD 收发器），Jetson 只发 100–200 Hz 高层命令。**
   这是 `ggldnl/Hexapod` 和几乎所有商业足式机器人的做法，也是根治 USB 抖动与实时性的办法。
   **但你已经有 Jetson + 双 USB-CAN，第一版不必加板子**；把接口设计成"命令帧可序列化"，将来换传输不用改上层。

> 实测方法：`sudo ip -details -statistics link show can0`、`candump -ta can0`、`canbusload can0@1000000`。
> 先测空载 500 Hz 发命令的丢帧率，再决定频率——不要凭感觉。

### 6.2 `send()` 是阻塞写：RT 环里的隐形炸弹

`SocketCanInterface::send()` 用阻塞 `::write()`。默认 `txqueuelen=10`，
一旦总线拥塞或适配器卡顿，第 11 帧开始 `write()` 会阻塞，直接把 500 Hz 循环拖崩。

建议：
- `send()` 改为 `MSG_DONTWAIT`，`EAGAIN` 计为"发送队列满"错误并计数，不阻塞；
- 每周期发完统计 `tx_errors / tx_queue_full / rx_errors / bus_off`，通过 diagnostics 暴露；
- 用 `setsockopt(CAN_RAW_ERR_FILTER)` 打开错误帧接收，才能真正看到 bus-off（现在完全看不到）。

### 6.3 Jetson Nano 的实时性现实

- **版本先核对**：ROS 2 Humble 需要 Ubuntu 22.04；原版 Jetson Nano 的 JetPack 4.x 是 Ubuntu 18.04，
  JetPack 5 只支持 Orin。所以你要么在 20.04 上用 Foxy、要么容器跑 Humble——
  这会直接影响 `ros2_control` 版本与 `hardware_interface` API。
  （如果实际是 Orin Nano，本条忽略。）
- **可做**：`chrt -f 80` 或 `SCHED_FIFO`、`mlockall`、`taskset` 绑核（把 500 Hz 进程绑到 CPU2/3，
  视觉/DDS 留在 CPU0/1）、`ROS_LOCALHOST_ONLY=1`、CycloneDDS 固定线程。
- **不要做**：在 500 Hz 路径上用 Python 节点做 IK/步态；用 `SystemDefaultsQoS`（可靠传输）传 500 Hz 命令，
  应改 `SensorDataQoS`（best-effort、depth 1），否则积压会造成延迟爬升。
- **验收指标**：连续 10 min，`read/write` 周期 jitter 的 99.9 分位 < 0.5 ms，丢帧率 < 0.1%。
  达不到就说明该降频或该上 MCU。

---

## 7. 逐包改进清单

### P0 —— 上真机之前必须做

| # | 位置 | 问题 | 建议 |
|---|---|---|---|
| P0-1 | `hexapod_can` 全局 | **从未配置电机寄存器**。DM 出厂可能是 POS_VEL 模式，MST_ID 也未必等于 `cmd+0x05` | 增加一次性的"电机配置/自检"工具：读 `CTRL_MODE(0x0A)`、`MST_ID(7)`、`ESC_ID(8)`、`TIMEOUT(9)`，必要时写 MIT 模式并 `0xAA` 存 flash。参照 `openarm_can` 的 `discover`/`monitor` |
| P0-2 | `motor_can_converter.cpp:137-160` | 反馈只解 q/dq/tau，**丢弃 `data[0]` 的状态位和 `data[6..7]` 的温度** | 解析 `status = data[0]>>4`，映射 0x0/0x1/0x8/0x9/0xA/0xB/0xC/0xD/0xE；温度进状态缓存，超阈值触发安全 |
| P0-3 | `hexapod_system_hardware.cpp:391-425` | 无 per-motor 时间戳/有效性；某电机掉线后状态**永远保持旧值**，控制器无感 | `MotorState{pos,vel,tau,last_rx,valid,fault}`；`read()` 里超时（建议 20 ms）置 `valid=false` 并上报 |
| P0-4 | `hexapod_system_hardware.cpp:253-281` | `on_activate` 直接连发 18 条使能，不等待反馈确认 | 使能前先要求 18/18 反馈有效；分组使能（每条腿一组，组间 20 ms）；使能后保持 `kp=0,kd=3` 阻尼 0.5 s 再进站立 |
| P0-5 | `motors.yaml` | 缺 `direction`（±1）与 `zero_offset_rad` | 每条腿 3 个关节的方向和零位必须显式建模；参照仓库用 4 组 `directionMotor_*` 硬编码，你要做成配置 |
| P0-6 | `motors.yaml` | `expected_adapter_serial` 被解析但**从未校验** | 打开接口后读 `/sys/class/net/<if>/device/.../serial` 比对，防止左右插反（插反 = 上电即失控） |
| P0-7 | `hexapod_controllers/src/motor_command_controller.cpp:196-212` | 超时把 5 个接口全写 0 | 见 §5.1 第 4 条，改分状态策略；"全零"只允许出现在 INIT |

### P1 —— 走起来之前

| # | 位置 | 问题 | 建议 |
|---|---|---|---|
| P1-1 | `hexapod_system_hardware.cpp:340-353,355-389` | 任一帧收发失败就返回 `ERROR` | 单次错误不该让 controller_manager 停整个硬件；改"连续 N 次 / 持续 T ms 才 ERROR"，中间用 stale 状态 + 限流日志 |
| P1-2 | `hexapod_system_hardware.cpp:283-302` | `on_deactivate` 任一失能失败就 `ERROR` | 失能必须"尽力而为"，逐条记录后仍返回成功，否则你**停不下来** |
| P1-3 | `motor_can_converter.cpp:82-83` | 静默限幅：超范围值被 clamp，无任何信号 | 增加饱和计数器；上层做显式限幅（URDF 限位 ±1.05/±1.57/±2.36 rad，力矩 7 N·m），越界应报错而不是悄悄改 |
| P1-4 | `motor_can_converter.h:32-37` | 生命周期只有 enable/disable/set-zero | 补 `0xFB 清错`；使能/失能改为"发 2–3 次 + 等状态位确认"（参照 `damiao.cpp` 发了 5 次，间隔 2 ms） |
| P1-5 | `hexapod_hardware` 全局 | 18 关节表在 7 处手抄：URDF、`kExpectedJoints`、`canonical_joint_names()`、`motors.yaml`、`joint_order.yaml`、2 个 Python 测试 | `joint_order.yaml` 目前**没有任何 C++ 读它**。改成 CMake 生成头文件 / 运行时读一次，并把契约测试扩成"解析全部副本并逐一比对" |
| P1-6 | 全工程 | 没有 IMU 接口 | 加 `ImuSensorInterface`（或独立 `imu_node` 发 `/imu/data` + 协方差），六足调平与地形补偿必需 |
| P1-7 | `control.launch.py` | 缺 gait/safety/estimation/diagnostics/joy | 按 §5 补齐；spawner 改用 `RegisterEventHandler(OnProcessStart)` 替代固定 60 s 超时 |

### P2 —— 工程化

| # | 建议 |
|---|---|
| P2-1 | `CanFrame` 只有 `id/dlc/data[8]`，无 `is_fd/len/flags`。若要上 CAN-FD，现在就把结构体留出字段，避免后期全链路改类型 |
| P2-2 | 增加 `hexapod_can` 的"黄金帧"测试：固定输入 → 固定 8 字节输出（防止重构改动位域） |
| P2-3 | `MotorCommand` 用 `float` 而接口是 `double`；在硬件层做一次显式量化误差断言（≤ 1 LSB） |
| P2-4 | 日志：RT 线程里禁止 `RCLCPP_*` 直接打印（会分配/阻塞）。用 `RCLCPP_WARN_THROTTLE` + 计数器延迟上报 |
| P2-5 | 所有配置加 `schema_version` 并在加载时校验（`motors.yaml` 已有，`controllers.yaml` 没有） |

---

## 8. 与参照仓库的移植对照表

| 参照仓库 | 你要的对应物 | 处理方式 |
|---|---|---|
| `legged_hw/LeggedHW.h` | `hexapod_hardware` 的 5 命令 + 3 状态接口 | ✅ 已实现，等价于 `HybridJointInterface` |
| `legged_hw/LeggedHWLoop.cpp` | `ros2_control_node` 的 `<update_rate>` | ❌ 不要移植，已有 |
| `DmHW.cpp` read/write | `HexapodSystemHardware::read/write` | ⚠️ 抄"方向系数 + 总线分组"的思路，**别抄它的 write 清零** |
| `damiao.h/.cpp`（`Motor_Control`） | `hexapod_can` 四层 | ⚠️ 抄协议与使能流程，别抄 `while(!open)` / `std::exit` / 线程模型 |
| `socketcan.cpp` | `socket_can_interface.cpp` | ✅ 你现在的更干净（非阻塞、无线程） |
| `LinearKalmanFilter.cpp` | `hexapod_estimation` | ✅ 抄结构（基座位姿/速度 + 足端），维度 12→18，接触 4→6 |
| `SwingTrajectoryPlanner.cpp` | `hexapod_gait` 摆动相 | ✅ 直接借鉴（三次/五次样条 + 抬脚高度 + 落足速度） |
| `SwitchedModelReferenceManager.cpp` | `GaitScheduler` | ⚠️ 只借鉴"在下一个事件点插入新模式"的思路，别用硬编码 trot 模板 |
| `legged_interface` + `legged_wbc` + OCS2 | —— | ❌ 第一阶段不引入 |
| `SafetyChecker.h` | `hexapod_safety` | ✅ 抄"独立监督器 + 请求停止"的结构，检查项扩到关节/温度/通信 |
| `dmgo/{task,reference,gait}.info` | `config/*.yaml` | ✅ 抄"算法不动、参数外置"的配置哲学 |

---

## 9. 里程碑与验收标准

> 原则：每一步都先在 MuJoCo 过，再悬空，再落地；每步都有可量化验收。

| 阶段 | 内容 | 验收标准 |
|---|---|---|
| **M0** 单电机台架 | 真实 CAN：配置寄存器 → 使能 → MIT 正弦跟随 → 读温度/状态位 | 0.5 Hz 正弦跟踪，1 min 无丢帧，温升 < 10 °C |
| **M1** 单腿悬空 | 解析 IK + 单腿三关节联动，机身固定 | 足端画 Φ100 mm 圆，末端误差 < 5 mm |
| **M2** 六足站立 | 机身位姿控制（高度/roll/pitch），kp/kd 由低到高 | 站立 10 min 不塌；jitter 99.9% < 0.5 ms；无过流 |
| **M3** 原地踏步 | tripod 相位 + 摆动轨迹 | 六足交替抬落 100 次，无失步、无足端拖地 |
| **M4** 直线/转向 | 速度指令 → 步幅/相位频率；IMU 姿态补偿 | 直线 1 m 横向偏差 < 5 cm；原地转向 90° 误差 < 5° |
| **M5** 地形 | 台阶/斜坡，足端触地检测（电流阈值或力估计） | 10° 斜坡通过；20 mm 台阶不摔 |
| **M6** 估计与导航 | 腿式里程计 + IMU 融合，输出 `odom` | 5 m 往返里程误差 < 3% |
| **M7**（可选） | 轻量单刚体 MPC 或 VMC/QP 力分配 | 与 M4 基线对比有可量化提升 |

**M0 的详细顺序（最容易翻车的一步）：**
1. 万用表确认 24 V 与 CAN 接线、终端电阻 120 Ω；
2. `ip link set can0 up type can bitrate 1000000`，`candump can0` 看是否有心跳；
3. 单电机、**悬空**、只发 `kp=0,kd=0.5,tau=0` 的阻尼帧，手转输出轴感受阻力；
4. 读寄存器，确认 `CTRL_MODE`、`MST_ID`；
5. 再逐个使能，每加一个测一次温升与电流；
6. 18 个全部通了，才谈"整机"。

---

## 10. 一句话建议

> **把 open-dog-damiao 当作"分层设计的参考书"，不要当作"代码模板"。**
> 你现在的 `hexapod_can → hexapod_hardware → hexapod_controllers` 已经比它干净；
> 真正要补的是：电机配置与标定（P0-1/5/6）、反馈有效性与故障位（P0-2/3/4）、
> 以及"步态 + IK + 关节 PD"这一层控制律（现在只有一个直通口）。
> 至于 MPC/WBC——等 tripod 能稳定走 100 m 再考虑，而且大概率你不需要它。

---

## 11. 参考资料

- [legged_control（范式源头，已停维护）](https://github.com/qiayuanl/legged_control)
- [openarm_can（达妙 C++ CAN 库，Apache-2.0）](https://github.com/enactic/openarm_can)
- [python-damiao-driver 通信协议文档（反馈状态位、寄存器、0xFB 清错）](https://github.com/jia-xie/python-damiao-driver/blob/main/docs/concept/communication-protocol.md)
- [ggldnl/Hexapod（上下位机分工 + 看门狗 + 仿真共用固件）](https://github.com/ggldnl/Hexapod)
- [TheKureq/HEXAPOD（ROS2 六足，状态机组织）](https://github.com/TheKureq/HEXAPOD)
- [chvmp/champ（四足 ROS 框架）](https://github.com/chvmp/champ)
- 参照仓库自带：[`docs/control_architecture_zh.md`](file:///D:/项目/open-dog-damiao/src/代码/src/docs/control_architecture_zh.md)（第 17 节的缺陷清单值得逐条读）
