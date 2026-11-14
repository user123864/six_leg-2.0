# 本台 DM-J4310 CAN FD 5 Mbps 迁移记录 · 2026-11-10

已由 Linux 完成配置修改、保存参数一次，并在用户给电机断电重启后验证成功。不需要 Windows；未升级/刷写电机或适配器固件。

| 项目 | 原配置 | 当前已验证配置 |
| --- | --- | --- |
| 帧格式 | 经典 CAN | CAN FD，控制/反馈使用 BRS |
| 仲裁速率 | 1 Mbps | 1 Mbps |
| 数据段速率 | 同经典 CAN 1 Mbps | 5 Mbps |
| 电机 CAN_BR（RID 35 / 0x23） | 4 | 9，断电重启后仍为 9 |
| 电机 CAN ID / 反馈 ID | 1 / 6 | 1 / 6 |
| CTRL_MODE | MIT=1 | MIT=1 |
| PMAX / VMAX / TMAX | 12.5 / 30 / 10 | 未改变 |
| TIMEOUT | RAM 2000（100 ms） | 保存后重启读回 2000 |
| 最终状态 | 失能 | 状态 0，失能 |

电机版本寄存器原始数据为 ASCII `5017`、子版本 ASCII `4`；适配器为 USB2CANFD `app v1.0.0.5`，SDK 1.1.0 的低延迟实验副本。此记录仅针对当前这台电机与适配器。

## 实现与验证

- 增加显式 `--canfd`；MIT/lifecycle 控制帧发送 FD+BRS，保留原来的 8 字节编码，接收并记录 FD/BRS 元数据。
- 本机实测确认 **0x7FF 配置/状态查询请求仍须发送经典 CAN**，电机应答为 FD+BRS。最初把配置请求也发成 FD 后未收到响应，工具按设计停止且没有保存 Flash；抓取原始帧后修正，才继续验证和保存。
- 电机在写 CAN_BR 的应答之后立即应用新速率：先在旧链路确认写应答，再切适配器，在新链路核对 CAN_BR=9、状态 0 与实际 FD 应答，最后保存一次。不会在新链路未验证时写 Flash。
- 保存参数使用 AA/01，一次操作会保存当前 RAM 参数（含 TIMEOUT=2000），不是上传固件镜像。保存后读回成功；用户断电重启后再次读回成功，验证了持久化。
- 为 SDK 的 18 字节 packed-by-value 结构增加 C++ ABI 桥接，调用已加载 SDK 的函数地址，不重复加载另一份 SDK。代码在 `native/baud_bridge.cpp`，已编译 ABI 自测通过。
- 配置工具不会使能、设零或自动清故障。UI 会同时核对适配器模式和电机 CAN_BR；经典/FD 模式不匹配时拒绝启动，不复用错误模式的旧服务。

完成的实机验证：

1. 适配器 FD 1M/5M 设置、读回及原模式恢复。
2. CAN_BR=9 新链路真实 FD 应答。
3. 失能下发送一帧零增益、零前馈的 FD MIT 指令，收到状态 0 的 FD+BRS 反馈；未发送使能。
4. 参数保存一次，用户电机断电重启后，读回 CAN_BR=9、TIMEOUT=2000、MIT=1、ID 1/6、状态 0，收到 12 帧 FD 应答。
5. 新链路只读时序：200 Hz 请求 1571 次，记录 1571 帧；主机到达间隔中位数 5.309 ms、本轮最大 7.127 ms。记录均为 FD+BRS。
6. 共 118 项 unittest 通过，覆盖 FD/BRS 编码、经典配置请求、接收过滤、错误读回不保存、无 FD 应答不保存、保存不重复、模式不匹配拒绝和历史回归。

本次是通信与掉电保存验证，未进行 5 Mbps 下的转动验收。此前 ENVIRONMENT_TEST_20261110.md 中的运动重复性测试是在经典 CAN 下完成的，不能直接当作 FD 运动验收。ROS `ros2_ws` 的 C++ 通信层仍是经典 CAN；这次改的是单电机 Linux 工具及本台电机，不代表 ROS 整机 FD 链路已实现。

## 当前启动方式

```bash
cd /home/lee/six_leg-2.0/six_leg_lzx-2.0/tools/dm4310_single
python3 ui_server.py --canfd --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so
```

浏览器打开 http://127.0.0.1:8765 ，旧页面 Ctrl+F5 刷新。设备栏应显示 `CAN FD · 仲裁 1 Mbps / 数据 5 Mbps`。连接后须显示已失能。

独立命令行必须先在 UI 断开适配器，且把公共选项放在子命令前：

```bash
python3 dm4310.py --canfd state
python3 dm4310.py --canfd read CAN_BR
python3 canfd_setup.py --canfd --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so probe
python3 checks/environment_readonly.py --canfd --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so
```

若 USB 适配器重新上电后回到经典模式，UI 会报模式不匹配。此时退出/断开界面，执行下列命令仅设置适配器（不发电机配置或使能），再按上面的 `--canfd` 启动：

```bash
python3 canfd_setup.py --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so adapter-5m
```

该命令用于适配器当前确为经典 CAN 的情况；已经是 FD 模式时无需重复执行。不要再次运行 prepare-5m 或 save-5m，本台迁移和参数保存已完成。

## 证据

- [初始版本与速率只读查询](logs/canfd_capability_probe_20261110_192736_451490.json)
- [原始 FD 配置应答抓取](logs/canfd_raw_config_probe_20261110.json)
- [零增益失能 FD MIT 验证](logs/canfd_neutral_disabled_validation_20261110.json)
- [保存记录](logs/canfd_setup_20261110_195755_096502.json)
- [断电重启后的验证](logs/canfd_setup_20261110_195921_301810.json)
- [FD 只读时序](logs/environment_readonly_20261110_200124_997427.json)

协议与流程参照 [OpenArm 实际改速率实现](https://github.com/enactic/openarm_can/blob/main/setup/cli/commands/change_motor_baudrate_commands.cpp)、[参数保存实现](https://github.com/enactic/openarm_can/blob/main/setup/cli/commands/param_io.cpp)及 [达妙官方 USB2CANFD 例程](https://github.com/dmBots/motor-sdk/tree/main/Python%E4%BE%8B%E7%A8%8B/u2canfd)。实际帧类型和生效时机以本台抓取记录为准。
