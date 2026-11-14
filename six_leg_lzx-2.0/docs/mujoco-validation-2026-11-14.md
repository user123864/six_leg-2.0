# ROS 2 Humble–MuJoCo 最小闭环：实现与本轮验证

> 后续阶段已从本地缓存安装 MuJoCo 3.11.0，完成插件构建、物理对照测试及 ROS 关节运动/超时力矩验收。
> 最新结果见 [安装与最终验证报告](mujoco-installation-2026-11-14.md)。下文保留此前缺 SDK 时的历史记录。

**本轮闭环状态：未通过验收。** 新插件源码已落盘，但本机缺少 MuJoCo C SDK，
尚未编译和链接该插件，也未实际观察到 MuJoCo 关节运动及超时后的执行器力矩归零。
不能用 dry-run 回显或源码检查代替这两项验收。

## 改动范围

- 新建 `ros2_ws/src/hexapod_sim` ROS 2 包：CMake/SDK 查找、插件声明、
  `MujocoSystemHardware`、显式 `mujoco.launch.py`、测试、话题记录和运行脚本。
- `hexapod_description/urdf/hexapod.urdf.xacro` 与 `hexapod.ros2_control.xacro`
  增加 `hardware_plugin` 选择，默认仍为原硬件插件。
- `hexapod_bringup/launch/control.launch.py` 转交该参数。MuJoCo 入口包含这个
  现有启动文件，因此复用原 MotorCommandController、500 Hz 配置和状态发布器。
- 根 `read.me` 与 bringup/description README 补充入口及状态说明。
- 未修改 MotorCommandController、原硬件插件、CAN 限制、IMU 或其他控制算法。

当前目录无有效 Git 元数据，`git status --short` 返回 128。本轮修改前的 src 快照在
`ros2_ws/validation/mujoco_20261114_01/source-before.tar.gz`，排除 meshes 与 Python 缓存。
相对该快照的 18 个源文件新增/改动记录见 `source-changes.json` 和 `source-changes.diff`。
根 read.me 前置新增状态说明并更新 sim 模块表格行，保留其余内容。
上一轮源码修改及验证目录均保留。

## 插件行为与反馈定义

资源通过 ament 索引定位已安装的 `hexapod_description`，加载既有
`mujoco/hexapod_dynamic.xml`，网格仍由 XML 的相对 meshdir 解析。

初始化校验：18 个规范关节顺序、90/54 个命令/状态接口、按名称查找的唯一
MuJoCo joint/actuator、传动对应、单位 gear、直接力矩电机、关节位置限位、
关节与执行器 ±7 N·m 范围、stand keyframe、浮动基座维数、2 ms 步长。

`read -> controller update -> write` 中，write 用当前 MuJoCo 的 qpos/qvel 计算：

```text
tau = kp*(q_des-q) + kd*(dq_des-dq) + tau_ff
```

检查命令有限值及既有安全限位，将总力矩限幅至 [-7, 7] N·m，调用一次 mj_step。
下一次 read 输出实际 qpos/qvel 和 `mjData::actuator_force`。后者是最近物理步的
执行器输出力；已验证的单位 gear 使其对应关节电机力矩，不包含接触、重力及被动力，
也不把前馈值或目标值当作反馈。

每个控制更新推进固定 0.002 s，不随实测墙钟周期抖动改变步长。launch 使用墙钟，
没有 `/clock`、查看器、后台物理线程或补步循环。机器过载时仿真时间可能落后于墙钟；
本轮不宣称完成 500 Hz 实时性能验证。

configure 恢复 stand。启动阶段等待首次非零 kp/kd/前馈命令，再开始物理步进，
以避免控制器发现期间自由下落。开始后，超时不会暂停或重置物理；原控制器将五字段
清零，插件继续推进零执行器力矩下的被动运动。位置、速度不要求归零。
非法数值、计算异常、MuJoCo 数值警告会明确返回错误并清零控制，须重新 configure。
这不构成完整安全监督器。

接口定义核对了本机 Humble hardware_interface 2.53.1 的 system_interface.hpp；
MuJoCo 部分参考 [3.3.7 API](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html)
和 [mjmodel.h](https://github.com/google-deepmind/mujoco/blob/3.3.7/include/mujoco/mjmodel.h)。
参考 API 不等于已在本机通过插件编译。

## 实际环境与构建

Ubuntu 22.04.5、x86_64、ROS 2 Humble。所有操作使用独立目录：

```bash
cd /home/ubuntu2204/six_leg-2.0/six_leg_lzx-2.0/ros2_ws
source /opt/ros/humble/setup.bash
run="$PWD/validation/mujoco_20261114_01"

colcon list --base-paths src --packages-up-to hexapod_sim
rosdep check --from-paths src/hexapod_sim src/hexapod_bringup \
  src/hexapod_hardware src/hexapod_controllers src/hexapod_safety \
  src/hexapod_can src/hexapod_interfaces src/hexapod_description --ignore-src

colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_sim \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

rosdep 声明的 ROS/系统依赖检查通过。单独安装的 MuJoCo SDK 由 CMake 检查，
不包含在这次 rosdep 成功结论内。本机未找到 MuJoCo Python 包、共享库或头文件。

构建返回 1，耗时约 7 分 42 秒：既有 7 包成功，hexapod_sim 配置失败：

```text
Could NOT find MuJoCo (missing: MuJoCo_INCLUDE_DIR MuJoCo_LIBRARY)
Install MuJoCo 3.3.x SDK and set -DMUJOCO_ROOT=/absolute/sdk/path.
```

这发生在编译新插件之前。日志见 `$run/build.log` 和 `$run/log/latest_build/hexapod_sim/`。
未使用上一轮或旧工作空间的构建/安装产物。

实际尝试了 pip 获取依赖：

```bash
python3 -m pip download --only-binary=:all: --no-deps --no-cache-dir \
  --retries 0 --timeout 8 --dest "$run/deps" mujoco==3.3.7
curl -I --max-time 8 https://pypi.org/simple/mujoco/
```

pip 返回 1，未得到可用文件；使用显式 PyPI 索引/isolated 模式也未成功。
curl 返回 7（Couldn't connect to server）。各次日志为 `dependency-*.log` 和
`network-probe.log`。没有伪造 SDK 或使用替代物理结果。

## 已执行的检查

```bash
source "$run/install/setup.bash"
export ROS_LOG_DIR="$run/ros_logs"
colcon --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_bringup --return-code-on-test-failure
colcon test-result --test-result-base "$run/build" --verbose

python3 src/hexapod_sim/test/check_sim_description.py \
  --description src/hexapod_description
python3 src/hexapod_sim/tools/run_ros_validation.py \
  --mode all --output-dir "$run/runtime"
```

本轮新增的 SDK 独立描述检查通过 default、vcan、MuJoCo 三种插件选择，均为
18 个唯一关节、90 命令接口、54 状态接口；Python 脚本语法和命令帮助检查通过。
已有 colcon 测试的最终汇总见 `$run/test.log`、`$run/test-result.log`。
本轮实际返回 0：**11 tests, 0 errors, 0 failures, 0 skipped**，7 包测试调度耗时
约 5 分 31 秒。此汇总仅覆盖既有 bringup 依赖闭包，不包含无法构建的新 MuJoCo 测试。

运行脚本整体返回 1，分别记录了：

| 模式 | 实际结果 |
|---|---|
| MuJoCo 启动 | `ros2 launch hexapod_sim mujoco.launch.py` 返回 1；包因构建失败尚未安装，Package not found |
| MuJoCo 话题验收 | 未执行，result.json 的 status 为 not_run；没有运动/力矩样本 |
| 默认 dry-run | 9 项话题检查通过，check_exit=0、launch_exit=0 |
| dry-run 回归内容 | 18 关节按名匹配，完整命令三字段回显、超时及三种非法命令归零 |
| 新 C++ 物理对照测试 | 未执行，依赖真实 MuJoCo SDK 和已构建插件 |

日志和结果位于 `$run/runtime/{mujoco,dry-run}/`，进程参数及返回码在
`$run/runtime/commands.json`。dry-run 两个常驻节点均记录正常退出。

## 补齐 SDK 后的具体步骤

在可联网的普通 Ubuntu 终端中，可以取得包含 C 库的
[官方 MuJoCo 3.3.7 wheel](https://pypi.org/project/mujoco/3.3.7/)，只解包到项目目录。
插件不需要导入 Python MuJoCo，因此这个用途可省略 wheel 的 Python/GUI 依赖：

```bash
cd /home/ubuntu2204/six_leg-2.0/six_leg_lzx-2.0/ros2_ws
source /opt/ros/humble/setup.bash
python3 -m pip install --only-binary=:all: --no-deps \
  --target "$PWD/../third_party/mujoco-3.3.7" mujoco==3.3.7
sdk="$PWD/../third_party/mujoco-3.3.7/mujoco"
ls "$sdk/include/mujoco/mujoco.h" "$sdk/libmujoco.so.3.3.7"

# 选择新的独立目录，重新进行完整构建和测试。
run="$PWD/validation/mujoco_sdk_01"
mkdir -p "$run"
touch validation/COLCON_IGNORE
colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_sim --cmake-args -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DMUJOCO_ROOT="$sdk"
source "$run/install/setup.bash"
colcon --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_sim --return-code-on-test-failure
colcon test-result --test-result-base "$run/build" --verbose
python3 src/hexapod_sim/tools/run_ros_validation.py \
  --mode all --output-dir "$run/runtime"
```

也可直接用官方 C SDK，将 MUJOCO_ROOT 指向含 include/ 和 lib/ 的目录。
插件安装 RPATH 指向该 SDK 的库目录，运行时需保留它。

单独启动入口为 `ros2 launch hexapod_sim mujoco.launch.py`。第二终端 source 同一安装后：

```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo --once /joint_states sensor_msgs/msg/JointState
python3 src/hexapod_sim/tools/check_mujoco_chain.py --output-dir "$run/mujoco-topics"
```

脚本要求独占命令话题，按逆序关节名持续发送完整命令，仅将 lf_coxa_joint 目标增加
0.08 rad。成功时 commands.json 为命令时间序列，joint_states.csv 为全部关节的实际
位置、速度及执行器力矩，result.json 为响应、跟踪误差和超时力矩检查。
只有实际关节响应与先非零后归零的执行器力矩都通过，才可将本轮闭环改标为通过。

本轮未实现步态 ROS 入口、IMU 接入、完整安全监控、WBC、MPC、GUI 或实物 CAN 联调。
