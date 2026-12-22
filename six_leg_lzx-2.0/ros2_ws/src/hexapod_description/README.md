# hexapod_description

The optional Xacro argument `hardware_plugin` defaults to
`hexapod_hardware/HexapodSystemHardware`. The explicit
`hexapod_sim/mujoco.launch.py` entry selects `hexapod_sim/MujocoSystemHardware`
while retaining the same named joint/interface contract. The simulation plugin
loads this package's installed `mujoco/hexapod_dynamic.xml` and meshes; see
[hexapod_sim](../hexapod_sim/README.md).

ROS 2 Humble description package for the six-legged robot.

## Contents

- `urdf/hexapod.urdf.xacro`: canonical ROS robot description;
- `urdf/hexapod.ros2_control.xacro`: 18-joint `ros2_control` hardware contract;
- `meshes/`: the 19 original STL visual/collision meshes;
- `mujoco/hexapod_dynamic.xml`: authoritative 500 Hz MuJoCo model;
- `config/joint_order.yaml`: shared 18-joint and frame-name contract;
- `launch/display.launch.py`: robot-state publisher, joint-state publisher and
  RViz model inspection;
- `test/check_description_contract.py`: URDF/MJCF/mesh consistency checks.

## 普通 URDF 导出与直接加载

项目已经包含 MuJoCo XML：`mujoco/hexapod_dynamic.xml`；ROS 源模型是
`urdf/hexapod.urdf.xacro`。需要普通 `.urdf` 时，直接展开这份规范源模型，
无需从 MJCF 反向转换。导出工具同时复制既有 MJCF 和全部网格，保持相对路径。

在项目根目录执行（Python 环境需要 `xacro`，无需安装 ROS）：

```bash
python3 scripts/development/export_robot_model.py
# 可选：环境中安装 mujoco 后，实际编译检查 URDF 和 MJCF：
python3 scripts/development/export_robot_model.py --validate-mujoco \
  --output-dir output/models/hexapod-validated
```

默认输出 `output/models/hexapod/`：

- `hexapod.urdf`：普通 URDF，18 个转动关节、6 个足端坐标系和 IMU 坐标系；
- `meshes/`：19 个 STL，URDF 通过相对路径引用；
- `mujoco/hexapod_dynamic.xml`：原 MuJoCo 模型，仍通过 `../meshes/` 引用网格；
- `manifest.json`：源文件和输出文件 SHA-256、关节顺序、验证结果。

请整体复制输出目录。导出工具拒绝覆盖既有目录；重新导出时选择新目录。
普通 URDF 去除了 `ros2_control` 扩展，便于模型查看器或运动学库导入，
在 MuJoCo 中直接导入时为固定基座、无执行器。运行原有浮动基座动力学、
地面接触、18 路执行器及仿真传感器，应加载 XML；ROS 控制启动继续使用源 Xacro。
模型导出不会完成实物电机的机械零位、正方向或 IMU 安装标定。

## Model decisions

The original SolidWorks URDF is retained geometrically, with its package URI
changed to `package://hexapod_description`. The known right-front femur export
error is corrected using the same recovered hinge transform already used by
the existing MuJoCo conversion pipeline. This makes the ROS and MuJoCo zero
pose and hinge motion agree while keeping the original STL placement. The RF
femur center of mass and principal inertia frame follow the authoritative
MuJoCo model as well, so the model library and simulator share its dynamics.

`imu_link` and six foot frames are part of the canonical TF tree. Camera and
lidar Xacro macros are reserved but intentionally not instantiated until their
mounting transforms have been measured and calibrated.

`base_footprint`, `odom` and `map` are not fixed model links. They belong to the
runtime state-estimation/navigation TF chain.

The `ros2_control` description binds all 18 joints to
`hexapod_hardware/HexapodSystemHardware`. Each joint exports position, velocity
and effort state interfaces plus position, velocity, effort, `kp` and `kd`
command interfaces. The default `hardware_dry_run:=true` setting is deliberate:
the hardware plugin performs no CAN transmission. Setting it to `false` is
currently accepted only with `hardware_left_can_interface:=vcanN` and
`hardware_right_can_interface:=vcanN`; physical CAN interface names remain
blocked by the hardware plugin.

## Build and inspect

```bash
source /opt/ros/humble/setup.bash
cd ~/six_leg_lzx-2.0/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select hexapod_description
source install/setup.bash
ros2 launch hexapod_description display.launch.py
```

Run the model contract test with:

```bash
colcon test --packages-select hexapod_description
colcon test-result --verbose
```
