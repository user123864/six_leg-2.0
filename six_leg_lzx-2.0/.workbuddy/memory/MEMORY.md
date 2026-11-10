# six_leg_lzx-2.0 项目长期记忆

## 项目定位

六足机器人（hexapod）整机工程。ROS 2 Humble 为软件主干，MuJoCo 为权威物理模型，另有强化学习分支。
硬件：18 个 DM4310 电机（每腿 coxa/femur/tibia 三自由度），分左右两路 CAN 总线。

## 关键架构约定

- **18 关节权威顺序**：`lf, lm, lr, rf, rm, rr` 六条腿 × `coxa, femur, tibia`，定义在
  `ros2_ws/src/hexapod_description/config/joint_order.yaml`，是 URDF / MuJoCo / 控制器 / 硬件的单一真相源。
- **模型契约**：`test/check_description_contract.py` 在 `colcon test` 中强制校验 URDF 与 MJCF 的关节顺序、
  上下限位、effort=7 N·m、19 个网格存在、MuJoCo timestep=0.002 s，以及右前腿 femur 的铰链修复未被回退。
- **ROS 与 MuJoCo 零位一致**：URDF 保留 SolidWorks 原始 STL 摆放，靠复用的铰链变换修正 Right-front femur 导出错误。
- **未标定的东西不许挂进 TF**：camera / lidar 的 xacro macro 已写好但故意不实例化，等实测;
  `base_footprint` / `odom` / `map` 属运行时状态估计链路，不进静态模型。
- **分层职责**：gait/controllers → `ros2_control` hardware_interface(`hexapod_hardware`) → `hexapod_can` → SocketCAN。
  `hexapod_can` 内部再分两半：`motor_can_converter`/`motor_bus_config` **刻意不依赖 ROS 2 和 SocketCAN**
  （字节级编解码保持确定性、可独立测试）；`socket_can_interface`/`dual_can_motor_manager` 依赖
  Linux SocketCAN，在 CMakeLists 里用 `if(CMAKE_SYSTEM_NAME STREQUAL "Linux")` 保护，非 Linux 直接跳过。
  仿真侧 `hexapod_sim` 用 MuJoCo 实现同一个 hardware_interface，与真机共用上层代码。

## 电机通信约定

- 协议：MIT 模式。`kp/kd/q/dq/tau` → 标准 11-bit CAN ID + 8 字节数据。
  DM4310 量程：q ±12.5 rad、dq ±30 rad/s、tau ±10 N·m、kp 0~500、kd 0~5。
  位域：q 16 bit、dq 12、kp 12、kd 12、torque 12（共 64 bit）。
- **寻址必须用 (CAN 接口, CAN ID) 二元组**：can0 接左侧 9 个电机，can1 接右侧 9 个，
  两侧复用相同 CAN ID，所以 ID 单独不能唯一确定电机。状态容器不可用 ID 做单键索引。
- 每电机**仍需**缓存（尚未实现，见进度段）：实际位置/速度/力矩、最后反馈时间戳、
  掉线标志、数据有效性。原因：控制环路与异步反馈不同步，
  且 MIT 协议靠持续发命令换取持续回传，read() 拿到的多数是"上一次的值"。

## 开发环境约束

- 工作区在 Windows D 盘，但 ROS 2 Humble 命令（`colcon build/test`、`ros2 launch`、
  `source /opt/ros/humble/setup.bash`）只能在 Linux 下执行。需 WSL2 / 双系统 / Docker。
- `hexapod_description` 的 CMakeLists 中有 `find_program(XACRO_EXECUTABLE xacro REQUIRED)`，
  且 colcon 默认开启 BUILD_TESTING —— 缺 xacro 会在 cmake 配置阶段就让 build 失败。
  前置必须跑 `rosdep install --from-paths src --ignore-src -r -y`。

## hexapod_can 已实现（2026-10-04 补齐）

四个可分别链接的库目标，依赖方向单向：
`motor_can_converter` ← `motor_bus_config` ← `socket_can_interface` ← `dual_can_motor_manager`。

- `motor_can_converter`：MIT 命令编码 + 反馈解码（无 ROS / 无 SocketCAN 依赖）。
- `motor_bus_config`：`yaml-cpp` 加载并校验 `config/motors.yaml`。
- `socket_can_interface`：单条 Linux CAN 接口的同步收发与超时，**不建后台线程**。
- `dual_can_motor_manager`：把配置、编解码、两条 SocketCAN 接口接起来。
  纯路由方法 `encode_command()` / `decode_feedback()` 不需要打开接口，便于单元测试；
  `send_command()` / `receive_feedback()` 才做真实 I/O。**管理器刻意不创建线程**，
  留给 `hexapod_hardware` 按总线分别管理接收线程。

`config/motors.yaml` 是 18 个电机的地址表：index 0~8 在 left/can0，index 9~17 在 right/can1，
两总线复用同一组 ID（左右各 0x11/0x12/0x13/0x21/0x22/0x23/0x31/0x32/0x33），
规则 `feedback_id = command_id + 0x05`。另记录两个 USB-CAN 适配器的
`expected_adapter_serial`，用于防止左右插反。

生命周期命令：enable/disable/set_zero 生成末字节 `0xFC`/`0xFD`/`0xFE`、前 7 字节全 `0xFF`。

## hexapod_hardware 已落地（2026-10-04，安全骨架阶段）

`HexapodSystemHardware : hardware_interface::SystemInterface`，插件名
`hexapod_hardware/HexapodSystemHardware`（见 `hexapod_hardware_plugins.xml`）。
当前**只允许 `dry_run=true`**：不开 CAN、不使能电机、不发控制帧，只钉死 ROS 侧契约。

- 18 关节按项目统一顺序；每关节导出 `position/velocity/effort` 3 个状态接口
  （共 54 个）与 `position/velocity/effort/kp/kd` 5 个命令接口（共 90 个）。
- 生命周期：`on_init` → `on_configure`（读 URDF、建接口，不碰硬件）→ `on_activate`
  （才开总线、使能电机）→ `read/update/write` 循环 → `on_deactivate`（先失能再停发再关总线）。
- `read()`/`write()` 现阶段只验证生命周期调用，不访问硬件。
  后续才接入 `hexapod_can::DualCanMotorManager`，并单独设计接收线程、反馈超时、失能策略。

## 当前进度（截至 2026-10-04）

`hexapod_description`（模型+契约）与 `hexapod_can`（协议+总线+管理）均已完备；
`hexapod_hardware` 已实现 ros2_control 插件骨架（dry_run，未接 CAN）。
其余 9 个 ROS 包（bringup/controllers/estimation/gait/interfaces/model/safety/sim/tools）、
`learning/hexapod_rl` 全部子目录、docs/scripts/deploy/tools 仍为空占位。
**注意：`hexapod_bringup` 为空，意味着目前还没有能真正 `ros2 launch` 起控制栈的入口。**

`hexapod_can` 剩余待补（README 自述）：双总线接收线程的启停与实时调度策略、发送超时、
丢帧计数与错误统计。**状态缓存（最后反馈时间戳 / 掉线标志 / 数据有效性）仍未落地**
——目前 `receive_feedback()` 是即收即解码，没有 per-motor 缓存层。

下一步方向：由 `hexapod_hardware` 实现 `ros2_control` 的 `read()`/`write()`，
按 `joint_order.yaml` 的顺序把 18 组命令/反馈接到管理器上。
`package.xml` 中 maintainer email 与 license 仍是 TODO 占位。
