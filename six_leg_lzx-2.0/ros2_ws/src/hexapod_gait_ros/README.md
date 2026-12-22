# hexapod_gait_ros

默认 MuJoCo 步态入口：

`/cmd_vel → TripodGait → JointSpaceControl → MotorCommandController → MuJoCo → /joint_states`

`physical_gait.launch.py` 使用同一套 C++ 步态计算，实机输入为关节反馈、`/odometry/filtered` 和 `/hexapod/estop`。下文各项验证针对 MuJoCo 入口。实机配置与验收顺序见 [Humble 实机容器](../../../deploy/docker/physical.md)。

2026-11-14 实测通过站立、0.008 m/s 慢走约 6 秒（实际前移 3.95 cm）、平滑停步，以及速度中断、两类反馈中断和不可达足端目标的故障验收。完整数据和命令见 [验收报告](../../../docs/gait-ros-validation-2026-11-14.md)。

## 构建和启动

Ubuntu 22.04 / Humble，需要 Pinocchio（本机 4.0.0）、Eigen、nlohmann-json3-dev，以及匹配的 MuJoCo C SDK（本机 3.11.0）。C++ 运行不需要 Python MuJoCo；离线回归需要 Python MuJoCo、NumPy、xacro。保留系统 NumPy，以免破坏 ROS / Pinocchio ABI。

```bash
cd /path/to/six_leg_lzx-2.0/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
run="$PWD/validation/gait_local_01"  # 每次全新验证换目录
sdk="$PWD/../third_party/mujoco-3.11.0/mujoco"
mkdir -p "$run"
touch validation/COLCON_IGNORE
colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_gait_ros --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DHEXAPOD_GAIT_BUILD_OFFLINE=ON -DHEXAPOD_GAIT_BUILD_MODEL_CONTROL=ON \
  -DMUJOCO_ROOT="$sdk"
source "$run/install/setup.bash"
ros2 launch hexapod_gait_ros mujoco_gait.launch.py
```

新终端 source 同一 install，持续发送（终止发布会触发平滑停步）：

```bash
ros2 topic pub -r 25 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.008}, angular: {z: 0.0}}'
# 显式平滑停步：停止上面的发布，再发送
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

不能与单关节验收/其他电机命令发布者同时运行。只接受 MuJoCo 硬件描述，启动入口固定使用 MuJoCo；默认 bringup dry-run 和 CAN 限制保留。

## 状态、单位和时间

- `/cmd_vel`：机体系平面 `linear.x/y`（m/s）、`angular.z`（rad/s）。其余分量须为零；非法值请求平滑停步。250 ms 未接收速度后送零目标给原有三阶滤波，持续计算新的站立/过渡命令。
- `/joint_states`：必须恰有 18 个唯一规范关节，位置 rad、速度 rad/s、effort 为实际 MuJoCo `actuator_force`（N·m）。按名字重排，重复/旧时间戳不刷新看门狗。
- `/hexapod_sim/base_state`：`SimBaseState`，世界系 `world` 机身位置 m；姿态为 base_link→world 的单位四元数；线速度和角速度均在 base_link（m/s、rad/s）。MuJoCo 世界系自由基座线速度先乘 `Rᵀ`，角速度直接使用机体系值。此消息是真值，不是 IMU；不订阅 IMU。
- 消息 header 使用控制器 ROS 系统时间（`use_sim_time=false`）；`simulation_time` 单独保存 MuJoCo 物理秒。没有发布 `/clock`。关节/机身只使用新时间戳，输入对时间戳相差须不超过 10 ms；源时间和本机接收时间均检查新鲜度。
- controller_manager 请求 500 Hz，每次 write 推进一次 2 ms 物理步。步态 timer 请求 2 ms，以真值物理时间差推进滤波/步态。调度丢样时在不超过 100 ms 新鲜度预算内把参考更新分成 ≤2 ms 子步，使用最新实际状态只计算一帧命令，不回放旧帧。此设置不保证硬实时或物理时间等于墙钟。
- 任一反馈超过 100 ms、仿真时间停滞/倒退、无效状态、IK 失败或生成命令越限：锁定故障，停止发布，必须重启步态节点。等待新反馈时也不重复上一帧。MotorCommandController 原有 100 ms 命令超时使全部实际执行器力矩归零；机身可能落下，位置/速度不归零。

## 共用计算和配置

`hexapod_gait::JointSpaceControl` 与 `gait_offline_bridge` 共用站立足点计算、带种子/限位 IK、阻尼雅可比速度解、重力/竖向支撑力前馈以及 `config/offline_gains.json` 的逐关节 kp/kd。离线原协议和安全回归保留。

沿用离线平地慢走参数：0.5 Hz、支撑比 0.65、8 mm 足端参考抬高、0.12 s 三阶滤波。计划支撑分组 LF/LR/RM 与 LM/RF/RR；它不是实际接触测量。前馈只做准静态竖向分配，不是 WBC/MPC。

`/hexapod_gait/status` 发布状态、激活量、计划接触、IK 残差和明确故障原因。参数 `gains_file`、`state_timeout_sec`、`cmd_vel_timeout_sec` 只在启动时读取。故障注入默认禁用；验收可启用 `enable_test_faults:=true` 并通过 `test_ik_offset_x` 把 LF 目标实际移到不可达位置（不是伪造求解状态）。

## 自动验收

保持没有其他 ROS 控制图运行，source 同一 install 后：

```bash
python3 src/hexapod_gait_ros/tools/run_gait_validation.py --output-dir "$run/gait-runtime"
python3 src/hexapod_sim/tools/run_ros_validation.py --mode all --output-dir "$run/regression"
colcon --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_gait_ros --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base "$run/build" --verbose
```

五个场景 nominal / velocity_loss / joint_loss / base_loss / ik_failure 分开启动。
测试中只对步态节点重映射真实反馈的 relay，以中断该消费者的输入；仿真继续运行，原始反馈仍用于核验实际零力矩。每个目录保存 launch/check 日志、result.json、trajectory/commands/status.jsonl、实际 robot.urdf。runner 的 commands.json 保存子命令与退出码。

可选：`python3 src/hexapod_gait_ros/tools/plot_gait.py "$run/gait-runtime/nominal"` 输出 CSV、PNG 和每关节站立误差/力矩统计；需要 matplotlib/Python MuJoCo。足端曲线用记录的实际姿态和关节做 FK 重建，不是目标轨迹，也不是接触力测量。

IMU、状态估计、完整安全监督、WBC/MPC、GUI 和实物联调尚未接入本入口。
