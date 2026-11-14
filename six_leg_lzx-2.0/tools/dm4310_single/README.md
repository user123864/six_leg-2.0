# DM-J4310 Linux 最小协议驱动

当前这台电机已于 2026-11-10 从经典 CAN 迁移并保存为 **CAN FD：仲裁 1 Mbps、数据 5 Mbps**，掉电重启已验证。使用时添加 `--canfd`。详情见 [迁移记录](CANFD_MIGRATION_20261110.md)。

## 点击操作的控制界面

```bash
python3 ui_server.py --canfd --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so
```

打开 [本机电机控制台](http://127.0.0.1:8765)，可调 MIT 的位置、速度、Kp、Kd 和力矩，默认每次 1 秒，结束自动失能。
新增独立「轨迹跟踪」模式，支持五次多项式预览、位置/速度参考、误差曲线和 CSV。已通过默认 +0.03 rad / 3 s 小幅实测，终点误差约 0.00292 rad，确认失能。
手动模式已通过真实电机的正反转和手动停止测试，详见 [UI 使用说明及实测记录](UI.md)。

## 已完成的前置环境验收

2026-11-10 完成 SDK/USB/CAN 检查、只读时序 A/B、通信超时故障恢复、停止保护及三组低幅正反向重复测试。
已提供独立的低延迟实验 SDK 副本，并修正发送调度和旧反馈排序；未覆盖原厂库、未刷固件。
当前会话的控制台使用实验副本，顶部标注「低延迟实验 SDK」。普通默认启动和 CLI 仍指向原厂库。
验收数据、实验副本来源与启动/回退命令见 [前置环境验收报告](ENVIRONMENT_TEST_20261110.md)。

## 命令行和 Python 协议接口

入口 **`dm4310.py`**。只做达妙 MIT 协议收发、状态解析、参数读回和使能/失能确认。
MIT 的 `position / velocity / kp / kd / torque` 原样量化后发送，PD 在电机内部执行。
不包含轨迹规划、惯量模型、摩擦前馈、积分、到位判据或之前定位试验的速度限制。

运行时仅依赖 Python 标准库、`protocol.py`、`transport.py` 及附带的 SDK。
不导入 `main.py`、`driver.py` 或 `control.py`，不需要定位配置 JSON。

## 使用

```bash
cd /home/lee/six_leg-2.0/six_leg_lzx-2.0/tools/dm4310_single

# 读取状态 / 通信参数 / 单个寄存器
python3 dm4310.py --canfd state
python3 dm4310.py --canfd params
python3 dm4310.py --canfd read CTRL_MODE

# 使能测试：五个 MIT 量均设为零，持续 0.5 秒，然后失能
python3 dm4310.py --canfd enable --seconds 0.5

# 独立失能，等待状态码 0 确认
python3 dm4310.py --canfd disable

# 显式清故障后确认失能；不使能、不设零。先在 UI 断开适配器
python3 dm4310.py --canfd clear-error

# 直接发送 MIT 五参数。此例为零增益、零力矩指令，持续 1 秒后失能
python3 dm4310.py --canfd mit --position 0 --velocity 0 --kp 0 --kd 0 --torque 0 --seconds 1

# 离线查看编码，不打开硬件、不发送
python3 dm4310.py --canfd pack --position 0 --velocity 0 --kp 100 --kd 1 --torque 0
```

默认电机 ID `0x01`、反馈 ID `0x06`、USB2CANFD SDK 后端、默认不加 --canfd 时为经典 CAN 1 Mbps；本台当前需 --canfd。
公共选项放在子命令前：

```bash
python3 dm4310.py --canfd --id 0x01 --feedback-id 0x06 state
python3 dm4310.py --backend socketcan --interface can0 state
```

`mit` 会使能，按默认 200 Hz 重复同一指令，到指定时间或中断后失能。
`--hz` 可指定发送频率；成功只表示协议收发和失能确认完成，不判断是否到位。
`enable` 子命令是短时往返测试，结束时也会失能。

位置单位 rad、速度 rad/s、力矩 N·m，均为输出轴侧。
`--position` 是绝对目标；也可用 `--delta`，把当前读到的位置加上相对位移作为恒定目标，二者不能同时用。
Kp 大于零时必须显式给出位置目标。位置目标、增益和力矩由调用者选择；
协议量程 ±12.5 rad / ±30 rad/s / ±10 N·m 不代表允许的连续工作范围。

工具不会自动写电机配置。需要设置易失通信超时时，显式执行：

```bash
python3 dm4310.py --canfd timeout 2000
```

2000 个 50 μs 周期对应 100 ms；写完读回确认，不保存 Flash。
有通信超时保护时，持续使能需要应用持续发送指令。
量化协议无法精确表示某些零值；零指令附近的微小解码偏差是编码分辨率造成的。

## Python 接口

```python
from dm4310 import DM4310
from transport import USB2CANFD

bus = USB2CANFD(canfd=True)
motor = DM4310(bus, motor_id=1, feedback_id=6)
try:
    print(motor.get_state())
    # 一秒零增益、零力矩指令，返回前确认失能
    print(motor.run_mit(position=0, velocity=0, kp=0, kd=0, torque=0, seconds=1))
finally:
    bus.close()
```

应用自己维护发送循环时，使用 `motor.enable()`、`motor.send_mit(...)`、`motor.receive()`；
在 `finally` 中调用 `motor.disable()` 再关闭总线。
`send_mit()` 只发送一帧，不自动使能、不叠加控制项。

协议关键帧：

| 操作 | CAN ID / 载荷 |
| --- | --- |
| MIT 控制 | 电机 ID；P16、V12、Kp12、Kd12、T12，共 8 字节 |
| 使能 / 失能 | 电机 ID；七个 `FF` 加 `FC` / `FD` |
| 查询状态 | `0x7FF`；`ID_L ID_H CC 00 00 00 00 00` |
| 读取寄存器 | `0x7FF`；`ID_L ID_H 33 RID 00 00 00 00` |

## 验证与环境

2026-11-09 在当前 Linux、USB2CANFD `app v1.0.0.5` 和 SDK 1.1.0 上验证：

- 参数和状态读取成功。
- 零增益/零力矩指令使能 0.5 秒，发送 99 条持续指令，收到状态 `1 → 0`。
- 测试前后位置读数相同：2.2760738537 rad；最后状态为失能。
- 四个实际 CLI 调用均退出码 0。记录见 `logs/minimal_protocol_validation_20261109.json`。

最小工具有 10 项协议/退出路径测试；连同历史工具、界面后台、启动检查、轨迹、故障恢复及反馈排序共 118 项：

```bash
python3 -m unittest discover -s tests -v
```

USB 权限规则是 `70-damiao-usb.rules`，SDK 来源及依赖见 [sdk/README.md](sdk/README.md)。
SDK 1.1.0 在关闭时仍会打印 `libusb_transfer_cancelled or error`；当前测试退出码为 0，无断言崩溃。
原厂 SDK 约 100 ms 的反馈批处理不妨碍协议发送本身；上位机反馈闭环需另行评估。
本地实验副本通过了毫秒级交付及小幅基线验证，范围与限制见环境验收报告。

之前 `main.py` 的定位算法和失败试验保留在 [CONTROL_EXPERIMENTS.md](CONTROL_EXPERIMENTS.md)，
其试验参数尚未通过实机定位验收。基本协议工具已经完成上述实机验证。
