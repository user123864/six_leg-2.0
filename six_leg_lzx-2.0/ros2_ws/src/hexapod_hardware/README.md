# hexapod_hardware

`hexapod_hardware` 是六足机器人面向 ROS 2 Humble `ros2_control` 的硬件插件。

## 后端

`dry_run=true` 提供命令回显。`dry_run=false` 时，默认 `can_mode=virtual`
只接受 `vcanN`。显式 `can_mode=read_only` 被动读取实机反馈，
`can_mode=physical` 允许通过生命周期显式激活实机后端。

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

实机模式需要完整的 18 关节标定文件。被动模式的激活、更新和退出均无 CAN
发送。实机模式使用每个电机的 CAN 接收时间检查反馈，结合速度、位置、力矩和
预测力矩检查决定输出，在故障时发送失能帧。容器中的激活和宿主接口交接见
[Humble 实机容器](../../../deploy/docker/physical.md)。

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
