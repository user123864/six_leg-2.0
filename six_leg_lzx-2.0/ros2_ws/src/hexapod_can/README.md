# hexapod_can

`hexapod_can` 是六足机器人电机 CAN 协议与总线通信层。协议编解码与
Linux SocketCAN 传输被拆成两个独立库：

```text
kp + kd + q + dq + tau -> CAN ID + DLC + 8-byte DATA
CAN feedback DATA -> q + dq + tau
```

```text
CanFrame <-> socket_can_interface <-> can0 / can1
```

## 当前已实现

- DM4310 命令量程与标准 11-bit CAN ID 检查；
- 五个控制量的有限值检查、限幅、量化和 8 字节打包；
- MIT 反馈中的位置、速度和力矩解码；
- 18 个关节的双 CAN 总线地址表及一致性测试；
- 独立的 Linux SocketCAN 打开、关闭、发送、接收和超时接口；
- YAML 地址加载、命令路由和反馈 ID 到关节索引的双总线管理；
- 电机使能、失能和设置零点生命周期命令；
- 非法配置、空指针和过短反馈帧检查；
- 独立 C++ 测试与使用示例；
- 可分别链接的协议、配置、SocketCAN 和双总线管理库目标。

## 当前量程

- `kp`: 0 ~ 500，12 bit
- `kd`: 0 ~ 5，12 bit
- `q`: -12.5 ~ 12.5 rad，16 bit
- `dq`: -30 ~ 30 rad/s，12 bit
- `tau`: -10 ~ 10 N·m，12 bit

## 电机地址配置

地址表位于 `config/motors.yaml`。左侧 9 个电机使用 `can0`，右侧 9 个
电机使用 `can1`；两个接口是独立总线，因此允许使用相同的一组 CAN ID。

命令 ID（ESC_ID）和反馈 ID（MST_ID）是独立参数。当前每条总线的命令 ID
使用 1～9，反馈 ID 保留原来的 0x16/17/18、0x26/27/28、0x36/37/38。
命令 ID 小于 16，避免与反馈首字节中的状态位重叠。

配置显式列出 18 个关节及其命令、反馈 ID。校验关节顺序、总线、地址范围、
同一总线内各类地址唯一且命令与反馈地址不交叉，保留 0x7FF 给参数服务。

## 后续在本包补充

- 双总线接收线程的启动、停止与实时调度策略；
- 发送超时、丢帧、错误状态和统计信息。

机械零位、方向和 `ros2_control` 接口不属于本包，放在
`hexapod_hardware` 中；本包只保存 CAN 总线与电机地址的对应关系。

## 双 CAN 电机管理

`MotorBusConfig` 使用 `yaml-cpp` 读取并再次校验 `motors.yaml`，包括 18 个索引、
左右接口、同一总线内的重复地址、命令/反馈地址交叉及保留地址。

`DualCanMotorManager` 把配置、MIT 编解码和两条 SocketCAN 接口连接起来：

```text
motor_index + kp/kd/q/dq/tau
  -> 查找 bus + command_id
  -> MIT 编码
  -> can0 或 can1

can0/can1 + feedback_id + payload
  -> 查找 motor_index
  -> 解码 position/velocity/torque
```

纯路由方法 `encode_command()` 和 `decode_feedback()` 不要求打开 CAN 接口，便于
单元测试；`send_command()` 和 `receive_feedback()` 才执行真实 SocketCAN I/O。
管理器不会自行创建线程，后续由 `hexapod_hardware` 为左右总线分别管理接收线程。

### 电机生命周期命令

管理器提供三个按电机索引调用的接口：

```cpp
manager.enable_motor(motor_index, &error);
manager.disable_motor(motor_index, &error);
manager.set_zero_position(motor_index, &error);
```

它们分别生成末字节为 `0xFC`、`0xFD`、`0xFE` 的 8 字节协议帧，前 7
字节均为 `0xFF`。管理器只发送单个电机命令，不包含批量循环、重试或延时；
整机安全顺序由后续 `hexapod_hardware` 负责。

## SocketCAN 接口

`SocketCanInterface` 只承担一条 Linux CAN 接口的同步收发，不创建后台线程、
不打印日志，也不解析电机协议。这样上层可以自行决定实时线程、错误处理和
ROS 2 日志策略。

```cpp
#include "hexapod_can/socket_can_interface.h"

hexapod_can::SocketCanInterface can;
std::string error;
if (can.open("can0", &error)) {
  can.send(frame, &error);
  const auto result = can.receive(std::chrono::milliseconds{10});
}
```

## 使用

```cpp
#include "hexapod_can/motor_can_converter.h"

const auto motor = motor_can::MotorCanConverter::dm4310(0x11);
const auto frame = motor.encode(kp, kd, q, dq, tau);
```

在 ROS 2 Humble 工作空间中：

```bash
colcon build --packages-select hexapod_can
colcon test --packages-select hexapod_can
colcon test-result --verbose
```

如需构建独立示例：

```bash
colcon build --packages-select hexapod_can \
  --cmake-args -DHEXAPOD_CAN_BUILD_EXAMPLES=ON
```

## 双 vcan 闭环测试

这个测试会在 `vcan0`、`vcan1` 上分别进行真实的 SocketCAN 发送和接收，
同时检查左右两条虚拟总线不会串线。它是需要手动准备网络接口的集成测试，
因此不会加入普通 `colcon test`。

先在 Ubuntu 中创建两条虚拟 CAN 总线：

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link add dev vcan1 type vcan
sudo ip link set dev vcan0 up
sudo ip link set dev vcan1 up
ip -details link show vcan0
ip -details link show vcan1
```

如果接口已经存在，只需执行两条 `ip link set ... up`。构建并加载工作空间后运行：

```bash
ros2 run hexapod_can socket_can_vcan_test vcan0 vcan1
```

测试使用两个独立 SocketCAN 实例访问同一条虚拟总线，不依赖真实 CAN 适配器
或电机。成功时会输出两条总线的发送、接收和隔离检查均通过。

### 电机管理层端到端测试

完成基础 SocketCAN 闭环后，可以继续验证从电机索引到反馈解码的完整链路：

```bash
ros2 run hexapod_can dual_can_motor_manager_vcan_test \
  "$(ros2 pkg prefix hexapod_can)/share/hexapod_can/config/motors.yaml" \
  vcan0 vcan1
```

该工具会检查：

- 电机索引 0 从 `vcan0` 以命令 ID `0x01` 发出；
- 电机索引 9 从 `vcan1` 以命令 ID `0x01` 发出；
- `vcan0` 上的反馈 ID `0x16` 映射回索引 0；
- `vcan1` 上的反馈 ID `0x16` 映射回索引 9；
- 使能、失能和设置零点帧的命令字与总线路由正确；
- 两条总线的命令和反馈均不会串线。

成功时会输出 `Dual CAN motor manager vcan integration passed`。
