# ROS 2 Humble / MuJoCo 基础步态闭环验收（2026-11-14）

本轮已经实际观察到站立、机身前移和平滑回到站立，基础步态闭环通过。这里的通过仅指本报告中的 MuJoCo 平地慢走工况。

## 环境与保留现场

工程实际路径 `/home/ubuntu2204/six_leg-2.0/six_leg_lzx-2.0`，工作空间 `ros2_ws`。Ubuntu 22.04.5、ROS 2 Humble、ros2_control 2.53.1、Pinocchio 4.0.0、nlohmann-json3-dev 3.10.5、本项目本地 MuJoCo 3.11.0 SDK。用户安装 Pinocchio 后已经核验其头文件、CMake 配置和 Python 模块；本机编译和运行使用这些实际依赖。

当前目录没有 `.git` 元数据，`git status --short` 返回“不是 git 仓库”。未重置/覆盖已有工作。开始时源码快照保存在 `ros2_ws/validation/gait_ros_20261114_01/source-before.tar.gz`，本轮相对快照的源码差异见同目录 `source-changes.diff`、`source-changes.json`。没有复用常规 build/install/log 或上一轮验证目录。

本轮所有验证位于 `ros2_ws/validation/gait_ros_20261114_01`，下文简记 `$run`。Python MuJoCo 的依赖从本机 pip 缓存离线安装到 `third_party/python-runtime`（日志 `python-deps.log`）；没有替换系统 NumPy 1.21.5。C++ 仿真不导入 Python MuJoCo。

## 实现及改动文件

- 新增 `hexapod_gait/include/hexapod_gait/joint_space_control.hpp`、`src/joint_space_control.cpp`，把原离线桥中的站立足点、种子/限位 IK、阻尼雅可比速度、重力和竖向支撑力前馈提取为共用小接口。`tools/gait_offline_bridge.cpp` 改用共用实现，保留原离线协议、故障注入、安全核心和逐关节配置。CMake/package.xml 增加导出/依赖，rosdep 键修正为 `nlohmann-json-dev`（CMake 库名仍是 nlohmann_json）。独立 CMake 配置的共用库导出也补充模型/安全依赖查找；已构建、安装并用独立下游程序成功加载 18 个增益（`standalone.log`）。
- 新增 `hexapod_gait_ros` 包：`src/gait_node.cpp`、`launch/mujoco_gait.launch.py`、CMake/package.xml/README。订阅平面速度和按名字校验的 18 关节实际反馈，复用已有 TripodGait、JointSpaceControl 和 offline_gains.json，发布完整五字段电机命令给已有 MotorCommandController。
- `hexapod_interfaces` 新增 `SimBaseState.msg` 和 `GaitStatus.msg`，修改 CMake/package.xml；不改原电机命令协议。
- `hexapod_sim` 的硬件 read 可选发布机身真值；修改 CMake/package.xml、`src/mujoco_system_hardware.cpp`、`launch/mujoco.launch.py`。沿用原 MIT 力矩计算、2 ms mj_step 和实际 actuator_force 回传。
- `hexapod_description/urdf/hexapod.urdf.xacro`、`urdf/hexapod.ros2_control.xacro` 与 `hexapod_bringup/launch/control.launch.py` 透传默认关闭的 `publish_base_truth`。步态启动入口显式打开。原 dry-run、vcan 和真实 CAN 限制保留。
- 新增 `hexapod_gait_ros/tools/check_gait.py`、`run_gait_validation.py` 和 `plot_gait.py`：分别用于真实话题/故障验收、启动/检查/关闭、记录的实际状态 FK/绘图。更新根 read.me 和相关 README。

详细坐标和时间契约见 [包 README](../ros2_ws/src/hexapod_gait_ros/README.md)：pose 是世界位置和 base→world 姿态，线/角速度均在机体系；真值单独发布，未包装为 IMU。消息 header 用 ROS 系统时间，simulation_time 用物理秒；本轮不用 `/clock`。

500 Hz 是请求更新频率，每次硬件 write 推进固定 2 ms。ROS 节点以新反馈的物理时间差推进步态；调度丢样时在 100 ms 新鲜度预算内按 ≤2 ms 子步推进参考，使用最新实际反馈只生成一帧命令。实际运行存在调度抖动，不构成硬实时保证。

速度 250 ms 未刷新时原有滤波收到零目标，平滑退回站立。关节或机身状态 100 ms 未刷新、IK/命令校验失败则停发并锁定故障；等待新状态时不重发旧命令。已有控制器在最后有效命令后 100 ms 零输出。无需 IMU、驱动或标定。

## 实际命令

以下是在工程工作空间内执行的命令；完整子进程启动/验收命令和退出码也保存在各 runner 的 commands.json。

```bash
cd /home/ubuntu2204/six_leg-2.0/six_leg_lzx-2.0/ros2_ws
source /opt/ros/humble/setup.bash
run="$PWD/validation/gait_ros_20261114_01"
sdk="$PWD/../third_party/mujoco-3.11.0/mujoco"
export PYTHONPATH="$PWD/../third_party/mujoco-3.11.0:$PWD/../third_party/python-runtime:$PYTHONPATH"
export MUJOCO_GL=disable
export CMAKE_BUILD_PARALLEL_LEVEL=1
rosdep check --from-paths src --ignore-src
colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_gait_ros --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DHEXAPOD_GAIT_BUILD_OFFLINE=ON -DHEXAPOD_GAIT_BUILD_MODEL_CONTROL=ON \
  -DMUJOCO_ROOT="$sdk"
source "$run/install/setup.bash"
python3 src/hexapod_gait/tools/validate_mujoco.py \
  --bridge "$run/install/hexapod_gait/lib/hexapod_gait/gait_offline_bridge" \
  --description "$run/install/hexapod_description/share/hexapod_description"
python3 src/hexapod_gait_ros/tools/run_gait_validation.py \
  --output-dir "$run/ros-substep" --cases nominal
python3 src/hexapod_gait_ros/tools/run_gait_validation.py \
  --output-dir "$run/runtime" --cases velocity_loss joint_loss base_loss ik_failure
python3 src/hexapod_gait_ros/tools/run_gait_validation.py \
  --output-dir "$run/acceptance"
python3 src/hexapod_sim/tools/run_ros_validation.py \
  --mode all --output-dir "$run/regression"
```

初次完整构建 11 包通过；最终增量构建 3 包通过（`build-final.log`）。17 项现有测试全部通过，0 errors / 0 failures / 0 skipped（`tests.log`、`test-result.log`），含离线步态/非均匀增益回归；对调度间隔处理的修正后执行 `cmake --build "$run/build/hexapod_gait_ros" -j1` 和 `cmake --install "$run/build/hexapod_gait_ros"`，再进行上述通过的所有话题验收。

本环境默认 `colcon ... test --packages-up-to hexapod_gait_ros --executor sequential --return-code-on-test-failure` 在接口包生成命令环境时挂起，已中断（exit 130；`tests-threaded-interrupted.log`）。堆栈定位到默认 ThreadedChildWatcher 的子进程退出等待，shell 已结束但 asyncio wait 未返回；同一 shell/ctest 直接执行正常。以下命令仅对这一调用切换 watcher，不修改系统 Python/colcon：

```bash
python3 -c 'import asyncio; asyncio.set_child_watcher(asyncio.SafeChildWatcher()); from colcon_core.command import main; raise SystemExit(main())' \
  --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_gait_ros --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base "$run/build" --verbose
```

Ubuntu 普通终端可先用正常 colcon test；仅在复现同类挂起时使用上述等价调用。构建 stderr 中有 Boost python310 头文件探测和全局 CMake 参数未使用警告，不是编译错误。

## 实测轨迹

最终五个工况全部通过，启动和检查进程均返回 0，记录在 `acceptance/`（完整命令在 `acceptance/commands.json`）。正常/速度中断/IK 场景直接使用正式反馈话题；只有相应状态中断测试重映射被中断的输入。正常工况记录 `acceptance/nominal/`：启动等待完整新鲜反馈→站立 1 秒→0.008 m/s 前进 6 个物理秒→持续零速度 5 秒。

| 观察量 | 实测 |
|---|---:|
| 关节命令/反馈 | 18 个唯一规范名；每帧完整命令 |
| 站立机身高度 | 0.13197–0.13844 m |
| 站立最大倾角 | 0.3846° |
| 站立最大关节跟踪误差 | 0.01711 rad |
| 站立最大实际执行器力矩 | 2.8087 N·m |
| 6 秒慢走实际前移 | **0.03955 m** |
| 慢走最大倾角 | 0.7240° |
| 正常全程最大跟踪误差 | 0.02283 rad |
| 正常全程最大实际力矩 | 4.5194 N·m（范围 ±7） |
| 两组计划摆动 | LM/RF/RR → LF/LR/RM，交替 6 段 |
| 发零到状态精确回站立 | 约 3.496 个物理秒（三阶滤波收敛到阈值） |
| 停步激活量相邻样本最大变化 | 0.00902 |
| 结束前半秒实际 x 漂移 | 0.000000561 m |

[实际轨迹图](../ros2_ws/validation/gait_ros_20261114_01/acceptance/nominal/trajectory.png) 包括实际机身 x/高度、实际足端重建高度、18 关节跟踪误差及实际执行器力矩。足端曲线用记录的实际 base/q 在同一 MuJoCo 模型上 mj_forward 重建；有 ROS 采样时差，不把计划接触或 FK 曲线当接触传感器。各足在慢走中有抬起响应；最低点轻微负值来自软接触穿透。

每关节的站立最大/RMS 误差和实际力矩范围保存在 `trajectory-analysis.json`，采样 CSV 在 `trajectory.csv`；原始约 500 Hz 消息序列在 `trajectory.jsonl`、`commands.jsonl`、`status.jsonl`。CSV/图为约 125 Hz 下采样，不替换原记录。

## 故障实测

故障前均确认存在非零实际 actuator_force；反馈故障只中断步态消费者的真实数据 relay，仿真和原始 /joint_states 继续运行。不是停止仿真后把无数据视为零。

| 场景 | 实测行为 | 最后一帧命令到实际零力矩 |
|---|---|---:|
| 速度发布中断 | 250 ms 速度看门狗请求平滑停步；两组三角交替、前移 0.03954 m 后回站立；末半秒漂移 2.91 µm | 继续站立控制，力矩不要求归零 |
| 关节反馈中断 | `joint_feedback_timeout`，停发并锁定；实际 18 力矩均 0 | 102.4 ms |
| 机身真值中断 | `base_state_timeout`，停发并锁定；实际 18 力矩均 0 | 102.4 ms |
| 逆解失败 | 启用测试开关后把 LF 足目标 x 加 2 m；真实 IK 返回残差 1.819552 m，停发并锁定；实际 18 力矩均 0 | 103.2 ms |

各故障的 result.json 保存注入/故障/最后命令/零力矩墙钟时间，并继续观察约 250 ms 验证零力矩不恢复。反馈中断后因缺少新鲜输入对，节点即不再产生命令，故控制器超时和节点报告 100 ms 反馈故障的时刻相近，不能理解为故障报告后再等待 100 ms。

故障不要求关节位置/速度归零，也没有把目标力矩当反馈。实际力矩来自插件的 `data->actuator_force`。

## 原路径回归及首次失败记录

- 离线 validate_mujoco.py 全工况：stand/lift/walk 通过，原慢走前移约 0.0410 m；急停、反馈超时、越限/IK、非法命令的零输出及锁定通过。`offline.log` 和 colcon 中的 gait_mujoco/offline_joint_gains 保存回归。
- 单关节 ROS–MuJoCo：两个控制器 active、仿真硬件 active、90 命令接口/54 状态接口；完整规范 18 名反馈。只改变 lf_coxa_joint +0.08 rad，实际响应 0.06994 rad；停止发布后实际全部力矩 0。`regression/mujoco/result.json`、joint_states.csv、launch.log。
- 默认 dry-run：原 check_dry_run_chain.py 的 9 项检查通过，包括 18 关节命名回显、超时、重复名、位置越限、负增益零输出。`regression/dry-run/result.json`。
- 首次 gait 正常运行实际站立/慢走后遇到 28 ms 消息/调度间隔，触发原 20 ms `simulation_update_gap`，该次失败保留在 `ros-first/nominal/`。修正为新鲜度预算内子步推进参考后，正常和四个异常场景全部重测通过。
- 首次 rosdep check 的 nlohmann_json 键不能解析；改成 nlohmann-json-dev 后全 src 检查通过。局部只选几个包的诊断曾因没列出 hexapod_safety 而报工作区键缺失，全 src 的最终命令消除了这一诊断误报。
- 早期 `ros-substep`/`runtime` 验收中正常场景也使用测试 relay；检查结束写文件期间 relay 停止，触发了预期的清理期反馈故障。最终 runner 改为正常场景直接消费正式话题，并在 `acceptance/` 将五场景全部复测通过，正常场景无反馈故障日志。
- 最终 velocity_loss 场景检查已经通过后，关闭时 ros2_control_node 在 SIGINT 后 5 秒仍未退出，launch 升级 SIGTERM 后退出 0。保留该日志，不把正常控制验收通过等同于本机优雅关闭时限通过；未修改系统 DDS/信号处理。
- 本机沙箱禁止 UDP socket/getifaddrs，因此默认 DDS 日志会打印权限错误；同次启动/验收用 Fast DDS 本地共享内存，确实收到消息并完成全部断言。普通 ros2 CLI daemon 跨执行环境查询不作为本轮通过依据。

## 复现启动与未执行项

在已构建的 Ubuntu 终端 source 本轮 install，然后：

```bash
ros2 launch hexapod_gait_ros mujoco_gait.launch.py
# 另一个终端 source 同一环境，持续 25 Hz 发送；约 6 秒后 Ctrl-C
ros2 topic pub -r 25 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.008}}'
# 停止上面的发布后发零；继续观察 /hexapod_gait/status 和 /joint_states
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

所有本轮指定场景均有实际记录，无剩余 MuJoCo 功能依赖阻塞。完整命令在包 README；复跑请更换 validation 目录，且保持无其他电机命令发布者。未执行 GUI、实物 CAN/联调、IMU 接入/标定、状态估计、完整安全监督、WBC/MPC；没有将仿真通过扩展为这些能力通过。
