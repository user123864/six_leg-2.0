# DM-J4310 定位控制试验与历史记录

基本协议工具现为 `dm4310.py`，见 [README.md](README.md)。本文记录 `main.py` 的控制试验，
其中的轨迹、前馈、积分和保护判据不属于最小协议驱动，也不是使用协议工具的前置条件。

**当前实机状态（2026-11-09）：通信和保护停机已验证，平稳定位尚未验收。
默认、诊断、积分三份配置分别发生速度保护或到位超时，暂停按这些参数进行运动试验。
此前离线测试通过不代表实机通过。当前继续使用 `probe` / `timing` 做只读排查。**

根据用户提供的《DM-J4310 电机信息与前馈反馈控制方案总结》（2026-11-09）实现。
适用于**固定的空载裸轴、小角度定位**。独立运行，不依赖 ROS 2、不更改现有整机控制器。
使用 Python 3.10+ 标准库；当前 Ubuntu x86_64 / Python 3.12.3 已完成离线验证。

## 快速使用

```bash
cd /home/lee/six_leg-2.0/six_leg_lzx-2.0/tools/dm4310_single

# 无硬件检查 / 轨迹计算 / 软件模型验证
python3 main.py doctor
python3 main.py plan --delta 0.02
python3 main.py simulate --delta 0.02
python3 main.py simulate --delta -0.03

# 连接并给电机供电后：只读查询，不使能、不改电机参数
python3 main.py probe

# 以下为运动接口示例；当前参数未验收，暂停实机执行
python3 main.py move --delta 0.02
python3 main.py move --delta -0.02

# 独立失能；必须收到状态码 0 才报告成功
python3 main.py disable

# 只读测量反馈到达时序；要求电机已经失能
python3 main.py timing --seconds 3 --request-hz 100
```

`--delta` 是相对程序启动时读到的位置的输出轴位移，单位 rad；`0.02 rad ≈ 1.146°`。
不会把历史位置 1.766041 rad 当作当前位置，也不会设零。无子命令时只显示用法。
`move` 完成或异常退出均进入失能流程；失能以后不再保持位置。

公共选项放在子命令之前，例如：

```bash
python3 main.py --config calibrated_drive_config.json move --delta 0.02 --duration 4
python3 main.py --backend socketcan --interface can0 probe
```

## USB2CANFD：附件中的适配器

默认 `--backend usb`，直接调用 **DM Device SDK 1.1.0**，不经过普通串口或 SocketCAN。
已附官方 Linux x86_64 的 `libdm_device.so`，通过 `ctypes` 调用，无需 pip 包或 C++ 编译器。
需要系统 `libusb-1.0.so.0` 和与 SDK 兼容的 C++ 运行库；`doctor` 会检查实际加载结果。
SDK 原始头文件、下载来源及校验值见 [sdk/README.md](sdk/README.md)。

1. 适配器应为单路 USB2CANFD，VID/PID `34b7:6877`，接入 **USB SDK 模式**。
   附件中 UART 标签/COM12/921600 波特率不表示可用普通串口直接替代 SDK。
2. 接好 CAN_H、CAN_L、信号参考地，并按实际总线配置终端电阻；电机使用适配的独立电源。
3. 通过达妙工具将适配器仲裁段设为 **1 Mbps**。本程序读回并核对波特率；不匹配就退出。
   始终发送标准 11-bit、8 字节**经典 CAN**帧，不发送 CAN FD/BRS 帧。
4. 关闭占用适配器的其他上位机。多适配器时必须明确 `--device-index`，不自动选择第一台。
5. 若普通用户无权打开设备，可以安装本目录提供的限定 VID/PID 的 udev 规则：

```bash
sudo install -m 0644 70-damiao-usb.rules /etc/udev/rules.d/70-damiao-usb.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=usb --attr-match=idVendor=34b7 --attr-match=idProduct=6877
# 拔插适配器后重试；TAG=uaccess 适用于本地登录的桌面会话
lsusb -d 34b7:6877
python3 main.py probe
```

规则文件只是随程序提供，开发过程中没有修改系统设备权限。
规则使用 `70-` 前缀，确保在系统 `73-seat-late.rules` 执行 `uaccess` 前添加设备标签。
历史固件 `app v1.0.0.5` 的实机兼容性仍需连接后验证。
官方当前 2.x SDK 与 1.1.0 不兼容，不能将 `libdmcan.so` 当成本程序的 `libdm_device.so` 使用。
如果适配器已经升级至 2.x，需要对应版本的传输适配，不能仅改文件名。
其他 CPU 架构可从官方历史 SDK 取得同版本库后通过 `--sdk /绝对路径/libdm_device.so` 指定。

## SocketCAN：已有 Linux CAN 网卡时

适用于内核已支持的 CAN 适配器。**USB SDK 模式的 USB2CANFD 不会自动生成 can0**，
本程序不刷写适配器固件。已有 CAN 网卡时，先由用户配置链路：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
python3 main.py --backend socketcan --interface can0 probe
python3 main.py --backend socketcan --interface can0 move --delta 0.02
```

SocketCAN 的位速率由系统配置，本程序不修改网络接口。

## 控制与保护

上位机按默认 200 Hz 计算五次轨迹及前馈，然后发送：

```text
MIT(position=q_d, velocity=dq_d, kp=12, kd=1, effort=tau_ff)
tau_ff = J*ddq_d + B*dq_d + 0.14*s + 0.04*s² + G*sin(q_d+phase) + load
s = tanh(dq_d / 0.003)
```

位置、速度 PD 在电机内部执行，上位机不重复添加同一组 PD 力矩。
前馈字段限幅 ±0.2 N·m；重力补偿和额外负载补偿默认均为 0。
`J=0.00172567`、`B=0.0268747` 是附件中的候选输出轴参数，未辨识。

五次曲线起止速度、加速度为零；自动时长由精确极值同时满足速度、加速度、加加速度约束。
可以指定更长的 `--duration`；过短的时长在打开硬件之前被拒绝。
0.02 rad 默认时长约 2.289 s，0.03 rad 约 2.813 s。

| 项目 | 默认值与处理 |
| --- | --- |
| CAN 电机 ID / 反馈 ID | `0x01` / `0x06`，分别配置，不推导 |
| 启动配置核对 | `CTRL_MODE=1`、ID、`PMAX=12.5`、`VMAX=30`、`TMAX=10`；不匹配拒绝使能 |
| TIMEOUT | 启动运动前读回；必要时仅写 RAM 为 2000（100 ms），再次读回确认 |
| 参考速度 / 加速度 / 加加速度 | 0.02 rad/s / 0.03 rad/s² / 0.1 rad/s³ |
| 实际相对行程 / 实际速度 | 0.06 rad / 0.2 rad/s，达到边界则失能 |
| MOS / 线圈温度 | 任一达到 50 ℃ 则失能 |
| 力矩监测 | 反馈力矩或估算的 FF+PD 超过约 0.4 N·m 则失能 |
| 状态码 | 0=失能、1=使能，其余按异常处理；不自动清错 |
| 上位机反馈失联 | 默认 250 ms，以容纳附件中约 100 ms 的批量反馈；超时失能 |
| 控制调度停顿 | 超过 50 ms 退出，不突发补发漏掉的周期 |
| 到位与保持 | 位置误差 ≤0.005 rad 且速度 ≤0.02 rad/s，连续 0.5+0.5 s；期间偏离则重新计时 |
| 到位等待上限 | 轨迹结束后最多 5.5 s，之后失能并报错 |
| 停止 | 完成、越限、异常、Ctrl+C、SIGTERM 均尝试重复失能；没有新失能反馈就报告失败 |

启动顺序：先失能并确认 → 读回配置 → 设置并核对易失 TIMEOUT → 获取当前静止位置
→ 在当前位置使能 → 执行轨迹 → 到位保持 → 失能并确认。
不修改 Flash、驱动 PI、控制模式、ID、编码范围或编码器零点。

**0.4 N·m 是上位机监测预算，不是驱动器内部总力矩硬限幅。** 内部 PD、通信延迟和反馈量化
使瞬时真实力矩无法由此保证。参考加速度约束也不保证实际加速度受限。
上位机使用接收时间检测失联，不能从 SDK 批量回传证明每个样本的真实采样年龄。
TIMEOUT 寄存器读回不等于断通信保护已经实测；首次实机联调仍需验证该功能及链路延迟。
Linux/Python 200 Hz 为目标频率，不是实时性保证；突然断电、SIGKILL 或 USB 拔出时无法保证软件失能确认。
实际运动试验使用附件所述固定空载条件并保持硬件停机手段可用；此配置未验证负载、全范围运动或六足整机运行。

## 输出与测试

`move` / `simulate` 默认在 `logs/` 中生成 CSV，可用 `--log 路径.csv` 指定新文件。
记录期望位置/速度/加速度、前馈、反馈、估算力矩、接收年龄、温度和状态。
同时保存同名 `.report.json`：包含实际使用的配置、阶段、最近 64 条反馈原始字节、
触发异常的反馈及最后发送的 MIT 指令、停机后的失能确认。异常样本在保护检查前保留，
避免 CSV 因先触发异常而遗漏故障帧。报告在停机流程之后写盘；退出失败时也会打印报告路径和失能结果。
成功结果中的 `final_state` 是**失能前**的到位反馈，`disabled_confirmed` 是随后独立收到的失能确认。
异常退出码为 1；用户中断且停机流程成功时为 130。已有日志不会被覆盖。

```bash
python3 -m unittest discover -s tests -v
```

46 项测试包含协议已知字节向量、轨迹极值、摩擦方向、参数错误拒绝使能、TIMEOUT 写入失败、
历史 PD 配置的 100 ms 反馈模拟定位、失联、调度停顿、过温、中断、失能确认、SDK ABI/关闭、SocketCAN、故障报告、限速积分、抗饱和、位置窗口、只读时序采集、真实故障帧回放，以及积分模式在批量反馈时拒绝使能/运行中反馈变慢时停机。
`simulate` 是简化的软件动力学模型，用于验证流程和异常处理，不是实机性能证明。

2026-11-09 初次开发时未连接适配器，完成了离线验证。同日连接 `34b7:6877` 并配置 udev 后，
已通过 SDK 读回电机配置和状态，适配器报告 `app v1.0.0.5`。当前没有 SocketCAN 网卡。

实机发现并修复了退出崩溃：SDK 1.1.0 下先调用 `dmcan_device_close`，再调用
`dmcan_context_destroy`，会在上下文析构的 `libusb_release_interface` 中触发互斥锁断言。
现改为先注销接收回调、关闭适配器 CAN 通道，再由上下文统一释放设备；不再重复调用设备关闭。
关闭时保留 Python 回调对象直到 SDK 析构完成，并使关闭操作可重复调用。

修复后，连续 **5 次实机只读 `probe` 均退出码 0**，读回状态均为失能、TIMEOUT 均保持 0。
原始结果保存在 `logs/usb_close_validation_20261109.json`。未发送实机使能或运动命令，运动与断通信保护仍待验收。
该版本 SDK 在关闭时仍会向 stderr 打印数行 `libusb_transfer_cancelled or error`；
本次测试中这些行与取消 USB 接收传输同时出现，程序随后正常退出。
判断此退出问题是否修复，应同时检查是否出现 `Assertion` / `Aborted` 及退出码（`echo $?` 应为 0），
不能将上述打印推广为其他场景中的错误都可忽略。

### 首次实机运动的速度保护记录与诊断配置

2026-11-09 用户在固定空载、输出轴自由转动条件下运行默认 `move --delta 0.02`，
约运动 1.3 s 后触发实际速度保护，未完成到位验收。原始 CSV 为
`logs/move_20261109_202435_319676.csv`，共 261 个指令周期。
日志中的反馈约每 100 ms 更新；最后已记录速度 0.021978 rad/s、反馈力矩 0.246642 N·m。
**这些值不是触发保护的那一帧**：原代码在记录 CSV 前执行保护，丢失了超限样本。
现已补充上述 JSON 报告，并在速度错误中显示实际测得值和阈值。
之后只读探测确认状态 0、TIMEOUT=2000；不能据失能后的最终位置推断准确的保护触发位置或速度。
静摩擦释放、前馈与反馈力矩叠加是待排查因素，尚不能确定为根因。

新增 `diagnostic_drive_config.json` 是**待实机验证的诊断候选**，不替换附件的历史配置。
它保持内部 Kp/Kd=12/1、实际速度保护 0.2 rad/s；降低参考速度至 0.005 rad/s、
参考加速度至 0.01 rad/s²、加加速度至 0.03 rad/s³、前馈预算至 0.12 N·m、
总力矩监测预算至 0.3 N·m。建议的单次诊断行程为 0.01 rad，参考时长 3.75 s：

```bash
# 离线检查，不使能
python3 main.py --config diagnostic_drive_config.json plan --delta 0.01
python3 main.py --config diagnostic_drive_config.json simulate --delta 0.01

# 用户现场保持固定空载条件时，单次采集诊断数据；会实际运动
python3 main.py --config diagnostic_drive_config.json move --delta 0.01
echo $?
```

该候选仅通过离线模型和配置检查，降低参考量与前馈不保证实际峰值速度一定降低。
若再次触发保护或不到位，保留生成的 `.report.json` 分析，不提高速度保护阈值反复尝试。

### 到位超时记录与受限积分微调候选

同日用户运行上述诊断配置 `move --delta 0.01`，约 9.25 s 后到位/保持超时并确认失能。
`logs/move_20261109_203112_792255.report.json` 表明实际位移约 0.003052 rad，
最终误差约 0.006948 rad（0.398°），超过 0.005 rad 容差。
3.75 s 后参考速度和模型前馈均归零，随后位置基本不变，反馈力矩约 0.0659 N·m。
这说明该设置没有消除残差，与残余阻力/静摩擦未得到充分补偿一致；单凭本次数据不能完成精确摩擦辨识。
末段 64 个样本的位置跨度仅约 0.0003815 rad，但原始速度读数最大绝对值为 0.03663 rad/s，
也可能反复打断基于单帧速度的保持计时。分析见 `logs/arrival_timeout_analysis_20261109.json`。

新增 `integral_drive_config.json`，仅在显式选用该配置时启用以下候选：

- 保留电机内部 PD=12/1；上位机 effort 字段为模型前馈加慢速误差积分，不重复加入 PD。
- 积分增益 2 N·m/(rad·s)，积分幅值上限 0.16 N·m，变化率上限 0.01 N·m/s，误差死区 0.002 rad。
  只在新反馈到达时按经过的时间更新，不把同一测量重复积分；高速、失联及补偿饱和时暂停累积，允许反向退饱和。
- **模型前馈与积分之和**限幅 0.16 N·m，不是两个分项各允许 0.16 N·m；总力矩监测预算保持 0.3 N·m。
  这些仍是上位机约束，不是电机内部总力矩硬限幅。
- 积分每次运动从 0 开始，不写入电机寄存器、不保存辨识参数。
- 到位和启动前静止判定使用 0.3 s 位置窗口的 `(最大位置-最小位置)/时间跨度`，阈值仍为 0.02 rad/s。
  到位位置误差仍须逐样本满足 0.005 rad 容差并持续保持 1 s。
  原始速度逐帧 0.2 rad/s 的保护保持不变；窗口量不是瞬时速度的真实上界，不能替代保护。
- 到位等待上限增至轨迹结束后 20.5 s，以允许缓慢补偿；参考速度/加速度/加加速度沿用诊断配置。

历史配置中的 `integral_gain` 默认为 0、`settle_window` 默认为 0，仍使用原有控制与到位判据。
新配置后来在用户实机试验中再次触发速度保护，**未通过验收，已撤回试转推荐**。

早期离线回归在 100 ms 反馈和人为静摩擦阈值 +0.24/-0.18 N·m 下通过，
但随后的实机失败证明该简化模型不足以预测真实的启动速度峰值。
当前离线回归使用快速反馈验证积分功能；100 ms 批处理链路现在会被新增的积分模式前置条件拒绝。
这组摩擦阈值仅用于软件压力测试，不是本电机的辨识结果。
可复现的离线命令为：

```bash
python3 main.py --config integral_drive_config.json simulate --delta 0.01 --breakaway 0.24 0.18
```

当前暂停积分候选的实机试转，先使用下节的只读 `timing` 工具排查链路。

参考轨迹仍为 3.75 s；之后可能继续微调，完整运行允许约 24.25 s（另加启动和失能确认）。
超时、越限、不到位仍按失败处理并失能，不放宽验收误差来获得成功结果。
CSV 追加 `model_ff_Nm`、`integral_trim_Nm` 两列；报告包含积分值、暂停原因、窗口速度及所有已处理反馈的速度/力矩峰值。

### 积分实机失败与只读时序排查

用户报告 `logs/move_20261109_204329_203489.report.json`：
约 16.06 s 时，积分已升至 0.135908 N·m；此前位置仅前进约 0.001526 rad，
反馈力矩约 0.217～0.222 N·m。最后一批原始状态显示位置连续前进，同时速度从低值升至
0.080586、0.168498、0.227106 rad/s，触发 0.2 rad/s 保护后确认失能。
这与静摩擦释放后的运动尖峰一致，不能按单纯速度噪声忽略；该证据仍不等于完成摩擦/阻尼的独立辨识。
没有提高速度阈值、到位容差或总力矩监测预算来绕过失败。

现增加积分模式专用的反馈条件 `integral_feedback_gap_limit=0.02 s`：
启动前用失能状态查询检查到达间隔，批量反馈间隔超限就拒绝使能；运动中接收年龄超限则停机。
这是当前试验失败后的保守使用边界，不是低于 20 ms 就必然稳定的证明。
积分配置需要先解决当前链路批处理问题；不要把该边界调高来继续原试验。

新增 `timing` 子命令，仅发送 `0x7FF / 0xCC` 状态查询，不发送电机使能、运动或寄存器写入：

```bash
python3 main.py timing --seconds 3 --request-hz 100
```

实机只读采集结果：290 个请求收到 290 帧，约 10 帧一组，组起点间隔中位数 **0.100224 s**，
最长到达空隙约 **0.100740 s**，所有状态均为失能。
原始文件为 `logs/timing_20261109_204809_643768.json`。
这是主机端到达时序，不是单程延迟、逐请求 RTT 或精确样本年龄。
SDK 原始时间戳也已保留，未假定它的单位、时基或连续性；软件保护仍使用主机单调时钟。

后续应优先解决反馈批处理，再在受限条件下辨识静摩擦释放和内部阻尼。
已核对当前 SDK 1.1.0 没有 `dmcan_device_set_send_profile` 导出；
[官方 2.1.0 使用说明](https://gitee.com/kit-miao/dm-device-sdk/blob/master/C%26C%2B%2B/USAGE.md)
提供延迟优先的发送档位，但不能据此保证它一定消除本机的接收批处理。
[官方升级说明](https://gitee.com/kit-miao/dm-device-sdk/blob/master/C%26C%2B%2B/UPDATE.md)
要求单路适配器固件 V2.0.0 及以上、构建标识至少 `d64e840`，接口与现有 1.1.0 不兼容。
本次没有更换运行库、刷写固件或自动重试运动；迁移或原生 SocketCAN 路线仍需单独评估与验证。

## 文件

- `main.py`：命令行、日志、信号处理。
- `driver.py`：参数读回、使能/失能确认、运动循环。
- `protocol.py`：MIT 编码、状态与寄存器解析。
- `transport.py`：SDK 1.1.0 / SocketCAN 后端。
- `control.py`：配置、轨迹、前馈、保护条件。
- `calibrated_drive_config.json`：附件参数及明确补充的监测参数。
- `diagnostic_drive_config.json`：首次速度保护后准备的较低参考速度/前馈诊断候选，未实机验收。
- `integral_drive_config.json`：受限积分/位置窗口候选，实机速度保护未通过，当前反馈前置条件会拒绝 100 ms 批量链路。
- `diagnostics.py`：只读状态请求和到达时序分析。
- `simulation.py` / `tests/`：离线模型与测试。

协议寄存器与打包方式核对自[达妙官方示例](https://github.com/dmBots/usb2canfd/blob/main/SDK/legacy/Python/damiao.py)。
SDK 历史版本见[官方 DM Device SDK](https://gitee.com/kit-miao/dm-device-sdk)。
