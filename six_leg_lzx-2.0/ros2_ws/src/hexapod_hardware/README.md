# hexapod_hardware

`hexapod_hardware` 是六足机器人面向 ROS 2 Humble `ros2_control` 的硬件插件。

## 当前阶段：dry-run 与虚拟 CAN

默认参数 `dry_run=true` 不会打开 CAN 接口、使能电机或发送控制帧。插件也支持
`dry_run=false` 的虚拟 CAN 集成模式，但代码强制左右接口名称必须匹配 `vcanN`；
`can0`、`can1` 等真实接口会在初始化阶段被拒绝。

硬件契约为：

- 18 个关节必须按项目统一顺序出现；
- 每个关节导出 `position`、`velocity`、`effort` 三个状态接口；
- 每个关节导出 `position`、`velocity`、`effort`、`kp`、`kd` 五个命令接口；
- 总计导出 54 个状态接口和 90 个命令接口；
- 插件名称为 `hexapod_hardware/HexapodSystemHardware`。

dry-run 的 `write()` 会把 position、velocity 和 effort 命令回显到对应状态
接口。虚拟 CAN 模式通过 `hexapod_can::DualCanMotorManager` 完成：

- `on_configure()` 打开两条 vcan 接口；
- `on_activate()` 向18个电机发送使能帧；
- `write()` 将90个命令接口编码为18个 MIT CAN 帧；
- `read()` 非阻塞接收两条总线上的反馈并更新54个状态接口；
- `on_deactivate()` 向18个电机发送失能帧；
- `on_cleanup()` 关闭 vcan 接口。

真实 SocketCAN 接口、反馈超时和实体电机使能仍未开放。

## 构建与测试

```bash
colcon build --packages-select hexapod_hardware
colcon test --packages-select hexapod_hardware
colcon test-result --verbose
```

虚拟 CAN 桥接测试：

```bash
ros2 run hexapod_hardware hexapod_hardware_vcan_test \
  "$(ros2 pkg prefix hexapod_can)/share/hexapod_can/config/motors.yaml" \
  vcan0 vcan1
```
