# Ubuntu / ROS 2 Humble dry-run 验证记录

本轮以 `ros2_ws/src` 的当前源码为准。未使用旧 `build`、`install`、`log`。
验证产物统一位于 `ros2_ws/validation/dryrun_20261114_01/`，下文记为 `$run`。

## 环境与源码保护

- Ubuntu 22.04.5 LTS，x86_64，ROS 2 Humble。
- GCC 11.4.0，Python 3.10.12，controller_manager 2.53.1。
- rosdep 0.26.0，colcon-core 0.20.1，colcon-ros 0.5.0。
- `git status --short` 返回 128：当前目录及父目录没有有效 Git 仓库，父目录的 `.git` 为空。无法据此识别用户原有修改。
- 修改前保存 `source-before.tar.gz`，包含源代码与配置，排除 meshes 和 Python 缓存。仅对本轮涉及文件作增量编辑，未重置或覆盖其他源码。
- `source-changes.diff`、`source-changes.json` 记录相对本轮开始时源码快照的变化。
- 新增 `validation/COLCON_IGNORE`，避免验证目录参与后续包发现。
- 目标依赖闭包共 7 包：can、interfaces、hardware、description、safety、controllers、bringup；不需要构建 model/gait 或安装 Pinocchio。

## 实际构建与测试命令

工作目录：`/home/ubuntu2204/six_leg-2.0/six_leg_lzx-2.0/ros2_ws`。

```bash
source /opt/ros/humble/setup.bash
run="$PWD/validation/dryrun_20261114_01"

colcon list --base-paths src --packages-up-to hexapod_bringup
rosdep check --from-paths src/hexapod_bringup src/hexapod_hardware \
  src/hexapod_controllers src/hexapod_safety src/hexapod_can \
  src/hexapod_interfaces src/hexapod_description --ignore-src

colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_bringup \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  --event-handlers console_direct+

source "$run/install/setup.bash"
export ROS_LOG_DIR="$run/ros_logs"
colcon --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_bringup --return-code-on-test-failure \
  --event-handlers console_direct+
colcon test-result --test-result-base "$run/build" --verbose
```

rosdep 检查通过，无需安装目标链路依赖。7 包构建成功，耗时约 6 分 16 秒。
`colcon test` 返回 0，耗时约 4 分 31 秒；最终汇总为 **11 tests, 0 errors,
0 failures, 0 skipped**。各包测试数为 can 5、hardware 1、description 1、safety 2、
controllers 1、bringup 1；interfaces 没有注册测试。日志见 `test.log`、`test-result.log`。

现有测试覆盖：CAN 编解码、地址与路由、SocketCAN 错误处理、硬件接口及回显、
拒绝真实 CAN 名称、描述一致性、安全状态机及限位、命令解析和启动配置。
其中安全核心输出 `Safety supervisor passed 3521 checks`。

## 默认启动与实际话题结果

实际先执行了有时限的默认启动：

```bash
timeout --signal=INT --kill-after=5 15 \
  ros2 launch hexapod_bringup control.launch.py
```

硬件和两个控制器均激活。退出码 124 来自人为设置的 15 秒观察时限，日志显示收到 SIGINT 后关闭。

直接执行下面 4 条 CLI 命令均返回 1，原因是执行沙箱禁止本地 daemon socket：

```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo --once /joint_states
```

继续根据启动日志发现：Fast DDS 的本地共享内存通信仍可使用。于是把默认启动和所有客户端放在同一次执行中，未更改系统网络权限、已安装 ROS 文件或项目运行参数：

```bash
python3 "$run/run_runtime.py"
```

该辅助脚本调用的实际客户端命令为：

```bash
python3 src/hexapod_bringup/test/check_dry_run_chain.py \
  --output "$run/dry-run-topic-results.json"
python3 "$run/direct_control.py" list_hardware_components
python3 "$run/direct_control.py" list_hardware_interfaces
python3 "$run/direct_control.py" list_controllers
ros2 topic echo --once --no-daemon /joint_states sensor_msgs/msg/JointState
```

五项均返回 0。`direct_control.py` 调用本机已安装的 ros2controlcli 原有 verb，
通过 `NodeStrategy` 支持的 `no_daemon=True` 使用直接节点。
此 Humble 安装的 control 命令没有暴露对应 CLI 参数，因此保留辅助脚本用于复现。

| 验证项 | 实际结果 |
|---|---|
| 硬件 | HexapodSystem，插件 HexapodSystemHardware，active |
| 控制器 | motor_command_controller 和 joint_state_broadcaster 均 active |
| 命令接口 | 90 个，全部 available、claimed |
| 状态接口 | 54 个 |
| /joint_states | 18 个唯一关节，名称集合与实时 URDF 一致 |
| 完整命令 | 按逆序发送 18 个关节，每个只出现一次；按名称比较全部通过 |
| 回显 | 位置、速度、力矩的最大绝对误差均为 0 |
| 超时 | 单帧命令停止发送后，18 个关节的三组状态全部归零 |
| 非法命令 | 重复名称、位置越界、负 kp 分别被拒绝，三组状态全部归零 |
| 非法命令与超时区分 | 每次先观察到合法非零回显，再发送非法帧，要求在前一合法发布后 80 ms 内观察到零值，早于默认 100 ms 超时 |

命令取值按当前 URDF 中的关节顺序，以零起始索引 i 生成：
位置 `0.01*(i+1)` rad、速度 `-0.02*(i+1)` rad/s、力矩 `0.03*(i+1)` N·m，
kp=`1+i`、kd=`0.1+0.01*i`。已逐项检查符合当前 URDF 限位。
命令列表逆序发送，所有结果按关节名比较。

`dry-run-topic-results.json` 保存 9 项成功检查及实际 JointState 时间戳、18 关节三组数值。
`launch-with-clients.log` 包含对应三次非法命令拒绝日志。
`runtime-commands.json` 保存客户端参数和退出码；`runtime-summary.json` 保存接口数量汇总。

首次辅助脚本收尾时向整个进程组发 SIGINT，与 launch 的信号转发重复，出现节点 -2 退出及
SIGTERM 升级日志。已把辅助脚本改为只通知 launch，由 launch 关闭子进程，并重新运行验收。
首次记录保存在 `runtime-first/`，当前 `runtime-commands.json` 还记录 `launch_shutdown` 退出码。

收尾复测的 9 项话题检查和三项控制查询仍通过，但未显式指定消息类型的 topic echo 一次
因发现尚未完成而返回 `Could not determine the type for the passed topic`。该次记录在
`runtime-second/`。辅助命令改为显式指定 `sensor_msgs/msg/JointState`，并让辅助脚本在任何
子检查失败时返回非零值，再进行最终复测。
最终复测的五项客户端命令与 `launch_shutdown` 均返回 0，两个常驻节点均记录
`process has finished cleanly`；9 项话题检查再次全部通过。

日志仍含 UDP/getifaddrs 权限错误和 FIFO 调度权限告警。本轮本地共享内存链路通过，
不能据此声称网络 DDS 或目标 500 Hz 的实时性能已经验证。

## 本轮修改

| 文件 | 修改原因 |
|---|---|
| `ros2_ws/src/hexapod_bringup/README.md` | 原构建命令使用 packages-select，遗漏 can、safety，干净环境可能依赖旧产物；改为 packages-up-to，补独立目录和话题验收步骤，修正 mandatory dry-run 表述 |
| `ros2_ws/src/hexapod_bringup/package.xml` | 为手动 ROS 话题验收声明 hexapod_interfaces、rclpy、rcl_interfaces、sensor_msgs、std_msgs 测试依赖 |
| `ros2_ws/src/hexapod_bringup/test/check_dry_run_chain.py` | 增加本轮已实际运行通过的完整命令、超时和非法命令话题验收脚本 |

当前 C++ 控制链路无需修改即可构建并通过上述运行检查。没有修改 IMU、状态估计、步态、
WBC、MPC、仿真桥接或真实 CAN 接口限制。手动话题测试不注册为普通 colcon 测试，避免要求
单元测试时已运行整个 ROS 图。

## 普通 Ubuntu 终端复现

在干净终端 source Humble，按前述命令构建和测试；如需重新证明全量干净构建，
把 `$run` 改为一个尚未使用的目录。使用本轮已有安装时：

```bash
cd /home/ubuntu2204/six_leg-2.0/six_leg_lzx-2.0/ros2_ws
source /opt/ros/humble/setup.bash
run="$PWD/validation/dryrun_20261114_01"
source "$run/install/setup.bash"
export ROS_LOG_DIR="$run/ros_logs"
ros2 launch hexapod_bringup control.launch.py
```

第二个普通 Ubuntu 终端执行同样的 cd、source 和 run 设置后：

```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo --once /joint_states
python3 src/hexapod_bringup/test/check_dry_run_chain.py \
  --output "$run/dry-run-topic-results-local.json"
```

验收期间保持命令话题只有此脚本一个发布者。若继续使用相同受限执行环境，可以运行
`python3 "$run/run_runtime.py"` 重现本轮共享内存检查。

## 未执行的 vcan 集成测试

`/sys/class/net` 仅见 ens33 和 lo，没有 vcan0、vcan1；`ip -details link show type vcan`
被沙箱以 `Cannot open netlink socket: Operation not permitted` 拒绝。
本轮未创建接口，未运行三项需要虚拟总线的工具；普通 CAN 单元测试已执行。

需要在具备 vcan 内核模块和网络管理权限的 Ubuntu 终端准备：

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link add dev vcan1 type vcan
sudo ip link set dev vcan0 up
sudo ip link set dev vcan1 up
```

若接口已存在，省略 add。source 本轮安装后执行：

```bash
motor_config="$run/install/hexapod_can/share/hexapod_can/config/motors.yaml"
ros2 run hexapod_can socket_can_vcan_test vcan0 vcan1
ros2 run hexapod_can dual_can_motor_manager_vcan_test "$motor_config" vcan0 vcan1
ros2 run hexapod_hardware hexapod_hardware_vcan_test "$motor_config" vcan0 vcan1
```

这些测试只使用虚拟 CAN；硬件插件拒绝 can0/can1 等真实接口的限制保持不变。
