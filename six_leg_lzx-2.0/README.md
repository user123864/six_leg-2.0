# 六足机器人控制工程：当前实现与后续计划

更新日期：2026-12-22

本工程基于 ROS 2 Humble，目标是让同一套机器人模型、步态、安全检查和控制算法用于 MuJoCo 仿真与六足实物机器人。控制核心主要使用 C++17，数学库为 Eigen，机器人模型使用 Pinocchio；Python 用于启动、离线仿真和测试，Xacro/XML、YAML、JSON 用于模型和配置。

**当前进度：基础模型、步态、安全核心及离线 MuJoCo 闭环已有实现；ROS 控制入口和虚拟硬件链路已有代码；IMU 已整理通用接口、H30 驱动及 ROS 适配包，实机约 200 Hz 原始数据已接通，安装标定与控制接入待完成。完整状态估计、WBC、MPC、ROS–MuJoCo 运行桥接以及实物控制闭环尚未完成。**

本文以当前源代码为准。原有 `read.me.ppt` 是早期结构设计参考，不代表其中功能均已实现。

## 当前代码入口

| 用途 | 入口与当前状态 |
|---|---|
| Jetson 部署与整机诊断 | [Docker 实机入口](deploy/docker/physical.md)、[无 IMU 台架入口](docs/04-no-imu-bench.md)、[软件急停](docs/software-estop.md) |
| 桌面控制台 | [控制台说明](docs/02-windows-dryrun-console.md)、[单关节调试](docs/single-motor-validation-2026-12-04.md)、[单腿 IK](docs/single-leg-console.md) |
| 整机姿态和四方向轨迹 | [整机控制](docs/whole-body-deployment-2026-12-10.md)、[前后左右轨迹预览](docs/four-direction-walking-2026-12-13.md)。实机步行待落地验收 |
| IMU 采集 | [H30 独立采集](docs/imu-runtime-2026-12-13.md)。已验证约 200 Hz 原始数据，机身安装标定待完成 |
| 穆乔科仿真 | [模型与运行说明](ros2_ws/src/hexapod_description/mujoco/README.md) |

现场标定与电机配置位于 `deploy/robot/jetson/`。本地采集、构建输出和临时文件保存在 `output/`、`logs/`、`tmp/` 等目录。

## 1. 目录与模块分工

`ros2_ws` 中的 ws 是 workspace，即 ROS 工作空间。主要开发目录是 `ros2_ws/src`；`build`、`install`、`log` 是构建、安装和日志产物，修改代码应回到源文件。

| 模块 | 负责什么 | 当前状态 |
|---|---|---|
| hexapod_description | 机器人几何、质量惯量、关节、坐标系、URDF/MJCF | 已有模型、配置与一致性检查 |
| hexapod_model | 正逆运动学、雅可比、刚体动力学 | C++ 核心已实现并做离线验证 |
| hexapod_gait | 站立、单腿抬起、三角步态、足端参考与计划接触 | 核心和离线闭环已实现，尚未接入 ROS 步态运行入口 |
| hexapod_controllers | 接收完整电机命令并写入 ros2_control | 已有电机命令控制器；高层 WBC/MPC 尚未实现 |
| hexapod_safety | 命令、反馈、IMU、急停及故障状态机 | 核心已实现；ROS 控制器目前只接入命令检查 |
| hexapod_estimation | 传感器接口及后续状态估计 | IMU 缓存、有效性、安装旋转；状态融合待实现 |
| hexapod_estimation_ros | H30 的 ROS 适配与启动 | 独立采集已运行；安装标定与控制接入待完成 |
| hexapod_hardware | ros2_control 与底层电机通信的适配 | 已有 dry-run 和 vcan 路径；真实 CAN 接口仍被限制 |
| hexapod_can | 电机 MIT 协议编解码、地址路由与 SocketCAN | 已有协议与传输代码、单元及 vcan 集成测试工具 |
| hexapod_interfaces | ROS 电机命令消息定义 | 已实现 |
| hexapod_bringup | ROS 节点、控制器和硬件插件的启动编排 | 已有 dry-run/vcan 启动配置 |
| hexapod_sim | 后续集中管理仿真运行与桥接 | 目前仅有预留目录，尚无可构建仿真包 |
| hexapod_tools | 后续调试、标定、记录和回放工具 | 目前仅有预留目录，尚无可运行工具包 |
| tools/dm4310_single | Linux DM-J4310 最小协议驱动 | SDK 1.1.0 / SocketCAN；读取、MIT 五参数、使能/失能实机验证通过；[使用说明](tools/dm4310_single/README.md)。定位算法另存为试验功能，尚未验收 |

三个容易混淆的模块：
- model 回答“关节和足端怎样对应、当前动力学是什么”。
- gait 回答“哪条腿何时支撑、足端目标怎样变化”。
- controllers 回答“如何根据目标与反馈生成并执行电机命令”。当前控制器主要完成命令接收和转发，高层控制仍待补充。

## 2. 已实现的内容

### 2.1 机器人描述与统一约定

- 统一六条腿顺序为 LF、LM、LR、RF、RM、RR，每条腿依次为 coxa、femur、tibia，共 18 个关节。
- 统一使用米、弧度、秒、千克和 N·m。
- 保留 19 个 STL 网格、足端坐标系和 IMU 描述；已修正右前腿 femur 的导出变换与惯性对应问题。
- 提供 URDF/MJCF 的关节顺序、限位、几何与部分惯性一致性检查。
- 相机和雷达安装宏为预留内容，尚未实例化。

入口：[description 说明](ros2_ws/src/hexapod_description/README.md)、[关节顺序](ros2_ws/src/hexapod_description/config/joint_order.yaml)。

### 2.2 model 模型库

已实现实际 URDF 上的六腿正运动学、带初值与关节限位的数值逆运动学、单腿雅可比、浮动基座运动学、接触雅可比及 Jdot·v，以及质量矩阵、非线性项、重力项、质心和总质量。

逆运动学调用方必须检查收敛状态；局部求解失败不能直接解释为目标在全局不可达。当前离线桥接包含迭代 IK，尚未证明其适合实机 500 Hz 实时运行。

RobotState 中的机身位置使用世界坐标，姿态将机体向量旋转到世界坐标，机身线速度与角速度使用机体坐标。MuJoCo 的浮动基座线速度需要进行相应坐标转换。

入口：[model 说明](ros2_ws/src/hexapod_model/README.md)。

### 2.3 gait 步态库

已实现站立、平滑单腿抬起、两组三角步态，以及速度命令滤波和启停过渡。三角分组为 LF/LR/RM 与 LM/RF/RR，输出各足端在机体坐标系下的位置、速度和计划接触状态。

**计划接触表示步态安排，不等于实际已经接触地面。** 目前尚无面向实物的接触观测与打滑处理。

入口：[gait 说明](ros2_ws/src/hexapod_gait/README.md)。

### 2.4 safety 安全核心

已实现整帧命令检查、逐电机反馈有效性与超时、IMU 有效性与倾角、通信故障、急停、单调时钟检查，以及故障锁存、显式复位和重新使能。也会检查 MIT 控制下的预计总力矩：

```text
预计力矩 = kp × (目标位置 - 反馈位置)
         + kd × (目标速度 - 反馈速度)
         + 前馈力矩
```

ROS 电机控制器目前只调用命令合法性与限位检查。完整 SafetySupervisor 已用于离线闭环，但其反馈、IMU、急停、操作员复位和硬件失能路径尚未完整接入 ROS。

停止决策会输出零命令及失能请求；零命令本身不等于执行了 CAN 失能、切断电源或保持站立。后续运行适配层需要执行并确认失能结果。

默认超时 100 ms、倾角阈值 45° 等属于当前软件配置，后续需根据设备与测试结果确认。

入口：[safety 说明](ros2_ws/src/hexapod_safety/README.md)。

### 2.5 陀螺仪/IMU 接口

按当前阶段要求，只完成接口：
- 接收传感器坐标系下的三轴角速度，单位 rad/s。
- 可选接收比力（加速度计输出）和姿态，不提供的字段保持为空。
- 保存真实接收时间和可选采样时间，检查过期、乱序、重复、非法坐标系与异常值。
- 安装旋转和位置默认未标定；安装旋转确定后可转换角速度到机体坐标系。

角速度的坐标转换只需要安装朝向，不需要平移位置；安装位置预留给后续加速度杆臂补偿。当前接口不读取模型中的占位安装变换，不假定实物安装位置。

H30 厂商驱动、ROS 订阅适配与统一启动配置已归入主工程，详见 [IMU 代码整理](docs/imu-code-inventory-2026-12-13.md)。实机原始数据采集约 200 Hz，见 [采集记录](docs/imu-runtime-2026-12-13.md)。安装标定、姿态融合、机身速度或位置估计尚待完成；MuJoCo IMU 也尚未接入该接口。

入口：[IMU 接口说明](ros2_ws/src/hexapod_estimation/README.md)、[接口头文件](ros2_ws/src/hexapod_estimation/include/hexapod_estimation/imu_interface.hpp)。

### 2.6 ROS 电机命令、硬件与 CAN

电机命令使用关节名称寻址，每帧要求 18 个关节各出现一次，包含位置、速度、前馈力矩、kp、kd。控制器拒绝缺失、重复、未知、非有限或越界数据，并在未收到有效命令、超时及停用时输出零命令。

硬件插件导出 54 个状态接口和 90 个命令接口：
- 默认 dry-run：位置、速度、力矩命令直接回显为状态，不运行物理动力学，不发送 CAN。
- vcan：通过双总线管理器收发编码后的电机帧；当前硬件插件仅允许 vcanN 名称，拒绝 can0/can1 等真实接口。

CAN 层已包含五个 MIT 控制量的量化打包、反馈解码、18 个电机的双总线地址表、使能/失能/设零帧，以及 Linux SocketCAN 收发和路由。底层传输能力不代表实物整机链路已经完成。

尚需在 hardware 中补充并验证电机方向、机械零位等映射、逐电机真实接收时间与通信状态、异常失能和接收线程/调度策略。

入口：[controllers](ros2_ws/src/hexapod_controllers/README.md)、[hardware](ros2_ws/src/hexapod_hardware/README.md)、[CAN](ros2_ws/src/hexapod_can/README.md)、[bringup](ros2_ws/src/hexapod_bringup/README.md)。

## 3. 当前的 MuJoCo 仿真结构

模型位于 [hexapod_dynamic.xml](ros2_ws/src/hexapod_description/mujoco/hexapod_dynamic.xml)，包含浮动基座、18 个关节与力矩执行器、六个足端碰撞球、关节传感器及 IMU；物理步长为 0.002 s，即 500 Hz。

目前有两条独立运行路径：

```text
ROS 控制路径：
外部 18 电机命令 → MotorCommandController（命令检查）
  → ros2_control 硬件插件 → dry-run 回显 / 虚拟 CAN
  → joint_state_broadcaster

离线动力学闭环：
MuJoCo 关节与机身真值 → C++ 离线桥接
  → gait 足端参考 → model IK/雅可比/动力学
  → 准静态支撑力前馈 + MIT PD → SafetySupervisor
  → MuJoCo 力矩执行器 → 下一步反馈
```

离线入口为 [validate_mujoco.py](ros2_ws/src/hexapod_gait/tools/validate_mujoco.py)，C++ 桥接为 [gait_offline_bridge.cpp](ros2_ws/src/hexapod_gait/tools/gait_offline_bridge.cpp)。已有站立、单腿抬起、慢走、急停、反馈过期、非法命令及 IK 失败等回归场景，检查跟踪、抬脚、前进、机身高度与倾角、零输出和故障锁存。

当前离线仿真不显示窗口，不经过 ROS 节点或 CAN 编解码，直接使用仿真真值；其前馈只是基础控制基线，尚未实现 WBC 或 MPC。已有慢走验证范围是理想平地，不能据此认定复杂地形或实物行走已验证。

模型中的 imu_site/imu_link 保留现有仿真安装变换，不能视为实物安装标定结果。

## 4. 电机参数目前怎样设置

每个关节都有独立的位置、速度和前馈力矩；预计总力矩还取决于各自的跟踪误差，因此不同电机的力矩并不相同。

离线仿真的 kp/kd 可通过 [offline_gains.json](ros2_ws/src/hexapod_gait/config/offline_gains.json) 按 18 个关节分别配置。默认 kp=60、kd=1.5 是保留的仿真回归基线，已有不同关节增益的传递验证，尚未完成逐关节实物整定。

CAN 协议支持的表示范围与机器人控制限制分开：例如当前协议力矩量程为 ±10 N·m，模型和离线安全控制采用 ±7 N·m。协议能编码某个数值，不代表控制器允许使用它。

后续根据关节类型、负载、运动阶段、跟踪误差和实测振动进行整定；若引入支撑/摆动增益切换，还需验证切换连续性和力矩峰值。

## 5. 还没实现的内容与实施顺序

以下是后续方案，尚未作为功能落地。本轮只整理文档，不自动开始这些开发。

| 阶段 | 要实现什么 | 实施方式与验收条件 |
|---|---|---|
| 1：整理仿真运行入口 | 可视化、统一配置、日志与回放 | 将现有模型和离线桥接整理到 hexapod_sim，保留无窗口回归；增加查看器，统一增益、初始姿态和场景配置。验收：同一配置可运行站立、抬腿、慢走，输出可重复的结果与故障记录。 |
| 2：接入传感器接口 | MuJoCo IMU 与关节反馈适配 | 先将仿真原始 IMU 数据送入现有接口，保留采样/接收时间和坐标系；实物安装确定后补驱动和安装标定。验收：不借用机身真值填充传感器字段，能检测延迟、重复、丢帧与过期。 |
| 3：完成状态估计 | 为 RobotState 提供估计姿态和速度 | 先做 IMU 姿态与零偏处理，再结合可信支撑足运动学约束估计机身速度；计划接触与实际观测分开保存，标记有效性和可信度。用 MuJoCo 真值仅作对照，测试站立、抬腿、慢走及噪声、延迟、丢帧。误差和失效阈值需在实现时明确并记录。 |
| 4：实现基础 WBC | 根据状态与机身/足端目标求关节命令 | 复用 model 的动力学和接触雅可比，先做站立机身姿态/高度控制，再加入摆动足任务；用约束优化处理支撑接触、摩擦和力矩边界，并设计求解失败后的安全路径。验收：记录跟踪误差、约束残差、峰值力矩和求解耗时，失败时停止输出控制需求。 |
| 5：接入 ROS 运行闭环 | 统一仿真、估计、步态、控制和安全 | 明确状态快照、时间域与更新顺序；在 hexapod_sim 中实现 MuJoCo 运行适配，可通过 ros2_control 仿真硬件插件交换状态和命令，并补时钟/暂停策略、启动文件和集成测试。将完整 SafetySupervisor 接入反馈、IMU、急停、复位和硬件失能。 |
| 6：实物适配与分级验证 | 逐步完成真实机器人控制 | 确认电机零位/方向、IMU 安装、CAN 地址与反馈协议；补逐电机时间戳、通信故障和失能闭环。在 Ubuntu 验证 vcan 与 ROS 后，按单电机、单腿、支撑架站立、低速行走逐步验收，再评估开放真实 CAN。 |
| 7：按需求增加 MPC | 预测机身运动、接触力或落足参考 | 在估计与 WBC 稳定后，先判断现有控制对速度、扰动和地形的不足；确有需要时增加较低频 MPC，再由 WBC 跟踪其参考。验收需与基础控制比较，并记录预测误差、稳定性、计算预算和超时退化行为。 |

建议的长期分工是：gait 提供步态时序与足端参考，MPC（可选）提供预测参考，WBC 根据估计状态分配关节控制，safety 在最终输出前统一检查。MPC 的引入不应阻碍基础站立和慢走闭环的建立。

状态估计的边界：单独使用陀螺仪不能得到可靠的绝对位置，航向也会漂移；仅靠 IMU 和支撑足约束无法保证长期无漂移的全局定位。若后续需要全局位置或长期航向约束，再评估视觉、激光、外部定位等观测。当前没有完成这些功能。

## 6. 当前如何构建和验证

### 6.1 Windows：独立核心与离线仿真

model、safety、gait、estimation 均提供独立 CMake 构建路径。需要 C++17 编译器和 CMake；model 还需要 Eigen、Pinocchio，gait/IMU 需要 Eigen，相关测试需要 Python、xacro、PyYAML；离线仿真还需要 NumPy 与兼容的 MuJoCo（现有说明使用 3.3.x）。

例如，在项目根目录打开 PowerShell，先确保 CMake、编译器和 Eigen 可被找到：

```powershell
cmake -S ros2_ws/src/hexapod_estimation -B out/imu
cmake --build out/imu --config Release
ctest --test-dir out/imu -C Release --output-on-failure
```

依赖不在默认搜索路径时，需要设置 CMAKE_PREFIX_PATH。其他核心库的具体配置及 MuJoCo 比对开关见各模块 README。

离线步态仿真需先构建/安装 model 和 safety，并让 CMake 能找到它们，再为 gait 开启 HEXAPOD_GAIT_BUILD_OFFLINE=ON。构建得到桥接可执行文件后，在项目根目录运行：

```powershell
$bridge = "桥接程序的实际绝对路径/gait_offline_bridge.exe"
python ros2_ws/src/hexapod_gait/tools/validate_mujoco.py --bridge $bridge --description ros2_ws/src/hexapod_description --scenario all
```

$bridge 必须替换为本机实际构建结果。可选场景为 all、stand、lift、walk、faults；可用 --gains 指定另一份完整的逐关节增益 JSON 文件。

### 6.2 Ubuntu / ROS 2 Humble：运行层验证

以下是目标环境中的构建与默认 dry-run 启动步骤，不是 Windows 下已经执行通过的 ROS 验证记录：

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
colcon test
colcon test-result --verbose
ros2 launch hexapod_bringup control.launch.py
```

构建前还需确保 Pinocchio 及相关 CMake 依赖可被找到。默认启动不发送真实 CAN；vcan 的准备和集成测试命令见 CAN/hardware/bringup 各模块 README。control.launch.py 当前不会启动 MuJoCo，也不会自动运行 gait、状态估计或 WBC。

### 6.3 已有验证与尚待验证的区别

已有开发验证包括：模型运动学/动力学单元检查及 MuJoCo 对照、安全核心故障注入、步态单元检查、平地离线动力学闭环，以及逐关节增益传递。最新 IMU 接口在 Windows 下通过 GCC、MSVC 的 26 项检查及独立工程链接验证。

当前 Windows 环境没有完成最新整套 ROS 2 节点、控制器加载和 SocketCAN 运行验证；已有 ROS 测试源码和旧构建产物不能替代当前源码的重新构建与集成测试。实物电机、IMU 和整机行走尚待设备联调。500 Hz 是配置目标和仿真步长，目标计算机的控制耗时、抖动、内存分配和超时处理仍需实测。

## 7. 接下来优先处理什么

保持当前 IMU 接口范围，安装未确定时不填入假定标定值。下一步建议先整理可观察、可回归的 MuJoCo 运行入口，并把仿真 IMU 接到现有数据接口；随后按“状态估计 → 基础 WBC → ROS 整体闭环 → 实物分级验证”推进，MPC 根据后续性能需求决定是否加入。

软件平台、GUI、Docker 与后续 RL 的目录安排、协作接口及阶段验收见 [软件平台与部署实施方案](docs/software-platform-and-rl-integration-plan.md)。该文档为开发计划，其中拟新增模块尚未实现。

首次连接 Jetson 时，先运行 [部署环境只读检查](scripts/deployment/README.md)，确认设备型号、系统、ROS 和 Docker；该检查入口不启动电机控制。

Jetson Nano 的 ARM64 容器已通过 dry-run 验收。已配置的 Windows 电脑可运行 `.\platform.ps1` 打开操作界面。[部署验收](docs/01-jetson-dryrun-deployment.md) · [Windows 控制台用法](docs/02-windows-dryrun-console.md)

从按钮追到 Jetson 和 ROS，或核对平台改动及修改后的验证步骤，见 [软件平台与 Jetson 部署导读](docs/03-platform-code-walkthrough.md)。
