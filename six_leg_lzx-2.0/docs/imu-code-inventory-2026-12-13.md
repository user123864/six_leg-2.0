# IMU 新增代码整理（2026-12-13）

后续更新：独立采集已启动并读到约 200 Hz 的真实数据，见
[IMU 实际采集记录](imu-runtime-2026-12-13.md)。下文记录此前的源码整理阶段。

本次先整理代码，不启动 IMU，不修改电机容器、CAN、急停或步行放行标志。

## 已归入主工程的文件

Nano 上已有 `/home/robot/h30_imu_integration/h30_src`，其中包含 H30 驱动和适配包。
此前主工程只有 `hexapod_estimation` 核心接口，缺少这份 ROS 适配层及其三个依赖。
本次按职责收纳，并保留主工程原有核心接口实现。

| 部分 | 主工程位置 | 作用与链路位置 | 当前边界 |
|---|---|---|---|
| 串口库 | `ros2_ws/src/third_party/serial` | USB 串口通信依赖 | 从源码构建，排除原预编译 `.so` |
| 厂商消息 | `ros2_ws/src/third_party/yesense_interface` | 定义厂商 ROS 数据结构 | 包含加速度、角速度、四元数等消息 |
| 厂商驱动 | `ros2_ws/src/third_party/yesense_std_ros2` | 串口协议解码 → `/imu/data_raw` | 保留已有 SDK 和其本地改动，不重新实现协议 |
| ROS 适配 | `ros2_ws/src/hexapod_estimation_ros/src/h30_imu_bridge_node.cpp` | `/imu/data_raw` → `ImuInterface` | 校验帧名、接收时间和字段；提供状态与标定后角速度 |
| 通用核心 | `ros2_ws/src/hexapod_estimation` | 缓存、超时、有效性检查与安装旋转 | 不做串口 I/O，不做姿态融合 |
| 统一配置 | `ros2_ws/src/hexapod_estimation_ros/config/h30_imu.yaml` | 同时配置厂商节点与适配节点 | 460800、`imu_sensor`、100 ms；安装未标定 |
| 启动入口 | `ros2_ws/src/hexapod_estimation_ros/launch/h30_imu.launch.py` | 启动厂商串口节点与适配节点 | 不启动 gait、CAN 或电机控制 |
| 构建入口 | `ros2_ws/src/hexapod_estimation_ros/scripts/build_serial_arm64.sh` | colcon 构建完整 IMU 依赖链 | 修正旧源码路径；去除复制 `.so` 和全局 ldconfig 的步骤 |
| 设备检查 | `ros2_ws/src/hexapod_estimation_ros/scripts/check_h30_runtime.py` | 串口别名、可执行文件架构、可选话题检查 | 支持当前第三方源码目录、静态 serial 库及 Nano Python 3.6 |
| udev | `ros2_ws/src/hexapod_estimation_ros/rules/`、`scripts/setup_udev.sh` | 可选 `/dev/wheeltec_IMU` 别名 | 未安装；修正安装后查找路径，不再全局触发设备重探测 |
| 模型坐标 | `ros2_ws/src/hexapod_description/urdf/sensors/imu.xacro` | URDF 的 `imu_link` | 模型占位变换，不代表实物安装标定 |
| 保护核心 | `ros2_ws/src/hexapod_safety` | IMU 超时、姿态合法性与倾角检查 | 有算法与测试，尚未接入当前 GUI 的 Python 整机控制链 |

数据流：

```text
IMU → USB 串口 → yesense_node_publisher → /imu/data_raw
    → h30_imu_bridge → ImuInterface
                    ├─ /h30_imu_bridge/status
                    └─ /h30_imu_bridge/gyro_in_base（安装旋转标定后）

后续待接：机身姿态 / 腿运动学融合 → 状态估计 → 调平与行走控制
```

`gyro_in_base` 是角速度，不能直接当作姿态角或里程计。
当前适配节点没有向控制器输出机身姿态，也没有发布 `/odometry/filtered`。

## 为什么插上设备后还不能直接用于行走

当前 GUI 经 SSH/RPC 驱动独立的 Python CAN 会话；单电机、单腿和整机入口
均不订阅 IMU。`hexapod_hardware` 中的 `require_imu=false` 属于另一条
ROS 硬件插件路径，改成 true 不能替当前 GUI 补出传感器输入。
`hexapod_gait_ros` 的实机入口依赖 `/odometry/filtered`，也不能用原始 IMU
话题或固定零速度、固定位置的假里程计代替。

恢复需要依次完成设备数据读取、实际输出字段确认、安装轴向标定、数据新鲜度检查，
再接入姿态保护或状态估计。当前 `use_orientation=false`、`mount_calibrated=false`
保留原值；不能在未确认时填入单位安装旋转并声称标定完成。
厂商示例的 `gyro_link` 与项目统一的 `imu_sensor` 不同，使用统一启动入口避免混用。

## 本次 Nano 只读检查

- SSH：`robot@192.168.31.85`。
- 新增 USB：`1a86:55d4`，序列号 `5B0B029167`，内核识别为 `/dev/ttyACM2`。
- 稳定设备路径：`/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029167-if00`。
- `/dev/wheeltec_IMU` 尚不存在；USB 转串口芯片身份本身不能证明 IMU 型号及协议。
- 当前运行 ROS 图未发现 `/imu/data_raw`；未发现 H30/Yesense 运行进程。
- 旧 `hexapod-estop` 容器的可写层存在已编译 IMU 工作区，但没有作为独立 IMU 服务启动。
  本次没有把 IMU 进程挂入急停容器，也没有修改这个容器。
- 旧 `serial_to_udp.py` 默认写死 `/dev/ttyACM3`，与本次枚举不符；作为历史备份保留，
  不纳入默认启动。未来独立 IMU 容器宜直接映射稳定设备路径，避免双驱动占用串口。

原始源码归档与 SHA256 清单位于 `output/deployment/20261213-imu-audit/`。
第三方源码未从网络更新；来源说明见 `ros2_ws/src/third_party/README.md`。

## 构建及后续入口

在 ROS 2 Humble 环境（Nano 当前使用 Docker）中，仅构建：

```bash
cd /absolute/path/to/six_leg_lzx-2.0/ros2_ws
bash src/hexapod_estimation_ros/scripts/build_serial_arm64.sh "$PWD"
```

下面是后续设备接入时的启动入口，本次没有执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch hexapod_estimation_ros h30_imu.launch.py \
  serial_port:=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029167-if00
```

容器内需先映射相应设备；不要直接在 Nano 宿主机的旧 Python/ROS 环境执行 Humble 节点。
仅接原始传感器数据不需要更改电机 ID、零位、Kp/Kd、机械限位或 CAN 速度。

## 本次验证结果

- Nano 的独立 ARM64 容器内，`serial`、`yesense_interface`、`yesense_std_ros2`、
  `hexapod_estimation`、`hexapod_estimation_ros` 共 5 个包构建通过。
- `imu_interface` 与 `imu_bridge_contract` 两项 CTest 均通过。
- Python 脚本语法、Nano Python 3.6 兼容语法及 Shell 语法检查通过。
- 检查容器使用 `--network none`，不映射串口、CAN 或运行目录；未启动 IMU 节点。
  构建使用原有 ROS 镜像，没有安装新依赖或更改现有控制容器。
- 厂商代码的既有编译警告保留，没有为通过检查而修改厂商协议实现。

构建日志与源码清单：`output/deployment/20261213-imu-audit/`。
这是源码整理与编译验证；真实数据输出、安装标定和控制链接入尚未验收。
