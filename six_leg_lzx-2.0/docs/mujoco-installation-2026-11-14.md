# MuJoCo 安装与 ROS 最小闭环最终验证

**状态：已安装，最小闭环验收通过。** 上一阶段的 SDK 缺失阻塞已解除。

## 安装结果

已从本机 pip HTTP 二进制缓存找到完整的 MuJoCo **3.11.0** CPython 3.10 / Linux x86_64 wheel，
离线安装到工程目录：

```text
six_leg_lzx-2.0/third_party/mujoco-3.11.0/mujoco/
  include/mujoco/mujoco.h
  libmujoco.so.3.11.0
```

缓存包 SHA-256 为
`39b813755f4b09b75a0ccaec0e1e37d313bc7c9ca1be94203a9aae3b7829cae0`，
与 [PyPI 3.11.0 发行页](https://pypi.org/project/mujoco/3.11.0/) 中相同文件的校验值一致。
完整性、版本、来源记录在 `sdk-provenance.json`。

本轮直接联网安装 3.3.7 仍失败，后续离线安装成功。没有修改系统 Python 或系统库目录。
当前 C++ headless 路径只使用 wheel 内的 SDK，不导入 Python MuJoCo，不需要其 GUI 扩展依赖。
SDK 和插件的动态链接检查均无缺失库；插件安装 RUNPATH 指向上述 SDK。

## 本轮修复

- `hexapod_sim/src/mujoco_system_hardware.cpp`：保留旧 3.3.x 分支，增加实际安装的
  3.11.0 支持。新 API 区分 actuator ID、control address 和 force-output address，
  分别验证单输入/单输出、唯一地址，并按对应地址读写。
- `hexapod_sim/test/test_mujoco_hardware.cpp`：物理对照程序使用新 SDK 的实际控制/输出地址。
- `hexapod_sim/cmake/FindMuJoCo.cmake`：更新版本提示，将找到的版本化共享库正确写入 CMake cache。
- 更新模块 README 与根 read.me 的安装路径、版本和验收状态。

保持原 MotorCommandController、dry-run/vcan 硬件逻辑、模型参数、IMU 和真实 CAN 限制。
修改前的 src 快照及本轮差异保存在验证目录，不依赖不可用的 Git 元数据。

## 实测结果

全部产物位于 `ros2_ws/validation/mujoco_install_20261114_01/`，下文记作 `$run`。
本轮使用全新的 build、install、log，未复用上一轮构建产物。

| 验证 | 结果 |
|---|---|
| SDK C++ 预检 | 版本 3.11.0；真实模型加载及关节运动通过 |
| 构建 | 8 包成功，约 4 分 32 秒 |
| colcon 测试 | **13 tests, 0 errors, 0 failures, 0 skipped** |
| 新增 C++ 物理对照测试 | 全 18 关节位置、速度、力矩与直接 MuJoCo 积分一致；零力矩、非法输入及接口检查通过 |
| MuJoCo 硬件与控制器 | HexapodSystem 和两个控制器均 active |
| 接口与反馈 | 90 命令接口全部认领，54 状态接口；18 个唯一规范关节名 |
| 位置响应 | 仅 LF coxa 目标增加 0.08 rad，实际响应约 **0.06998 rad** |
| 跟踪误差 | 有明确动态误差；本场景最大绝对误差约 0.07968 rad |
| 停止发布前 | 最后 150 ms 内，18 路执行器最大绝对力矩约 **2.37983 N·m** |
| 超时后 | 全部执行器实际力矩 **0 N·m**，位置未重置为零 |
| 零力矩观测时间 | 距最后一帧发布约 **103.35 ms** |
| 记录 | 953 帧 JointState，17154 行关节反馈数据 |
| 默认 dry-run | 原有 9 项话题验收再次通过 |
| 关闭 | 两个模式的启动、检查、关闭进程返回值均为 0 |

力矩来自 MuJoCo 的 `actuator_force`，不是目标或前馈字段的回显。
103.35 ms 是本次墙钟观测，包含控制更新和话题接收延迟，不代表最坏情况时延保证。

![关节响应与执行器力矩](../ros2_ws/validation/mujoco_install_20261114_01/mujoco-response.png)

原始数据：`runtime/mujoco/commands.json`、`runtime/mujoco/joint_states.csv` 和
`runtime/mujoco/result.json`。汇总指标为 `observed-metrics.json`，图另存 PDF。
完整构建/测试日志为 `build.log`、`test.log`、`test-result.log`。
每种模式的 launch/check 日志和返回码均在 `runtime/` 下。

MuJoCo 模式两个常驻节点正常退出。dry-run 首次收尾时 controller_manager 超过 launch 的
5 秒 SIGINT 等待，日志记录升级 SIGTERM，随后该节点正常退出，launch/check 仍均返回 0。
这不影响已完成的关节回显与超时检查；保留原始日志，不将该告警抹去。

构建中既有 7 包提示未使用传入的 MUJOCO_ROOT 等参数，这是将统一 CMake 参数交给整个依赖闭包产生的提示。
MuJoCo 包实际找到正确 SDK 并编译链接成功。测试中的非法命令错误日志来自预期故障注入。

## 立即启动

所需 SDK 与插件已经安装，无需重新安装依赖：

```bash
cd /home/ubuntu2204/six_leg-2.0/six_leg_lzx-2.0/ros2_ws
source /opt/ros/humble/setup.bash
source validation/mujoco_install_20261114_01/install/setup.bash
ros2 launch hexapod_sim mujoco.launch.py
```

本次为 headless 仿真，没有 GUI。configure 恢复 stand，首次非零增益或前馈命令后开始物理步进；
开始后超时只清零执行器力矩，物理继续推进。默认 dry-run 入口仍为
`ros2 launch hexapod_bringup control.launch.py`。

## 实际安装、构建和验收命令

离线安装使用的是已保存的 wheel：

```bash
python3 -m pip install --no-index --no-deps --no-cache-dir \
  --target "$PWD/../third_party/mujoco-3.11.0" \
  validation/mujoco_install_20261114_01/mujoco-3.11.0-cp310-cp310-manylinux_2_27_x86_64.manylinux_2_28_x86_64.whl
```

本轮构建与验证：

```bash
source /opt/ros/humble/setup.bash
run="$PWD/validation/mujoco_install_20261114_01"
sdk="$PWD/../third_party/mujoco-3.11.0/mujoco"
colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_sim --cmake-args -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DMUJOCO_ROOT="$sdk"
source "$run/install/setup.bash"
export ROS_LOG_DIR="$run/ros_logs"
colcon --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_sim --return-code-on-test-failure
colcon test-result --test-result-base "$run/build" --verbose
python3 src/hexapod_sim/tools/run_ros_validation.py --mode all --output-dir "$run/runtime"
```

库查找缓存修复后还对 hexapod_sim 执行了 CMake configure/build/install，记录在
`reconfigure.log`。若要重做全量干净构建，把 run 换为尚未使用的目录即可。

## 范围

本轮确认最小 ROS–MuJoCo 控制闭环和默认 dry-run 回归通过。尚未开展完整步态 ROS 入口、
IMU 接入、状态估计、完整安全监控、WBC/MPC、GUI 或实物 CAN 联调。
保留原始模型和 ±7 N·m 限幅，未以本轮结果声称完整机器人控制栈或实时性能已验证。
