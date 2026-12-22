# hexapod_estimation_ros

H30 惯导在 `six_leg-2.0` 框架内的 ROS 2 适配层。命名沿用框架惯例
（`hexapod_gait` → `hexapod_gait_ros`）：核心库 `hexapod_estimation` 保持
"不做 I/O"的数据边界，本包负责把设备数据送进这个边界。

## 分层位置

```text
H30 (USB / Yesense 私有协议, 460800)
  └─ yesense_std_ros2           厂商 SDK，解串口协议，发 /imu/data_raw
       └─ h30_imu_bridge        本包：单位/字段/时钟/坐标系适配
            └─ ImuInterface     hexapod_estimation 的缓存与有效性边界
                 ├─ ~/status         缓存状态（含 stale / no_data）
                 └─ ~/gyro_in_base  仅在安装旋转标定后输出
```

本包**不打开串口**、不解析私有协议、不做姿态融合、不估机身速度位置。
这些分别属于厂商 SDK 和后续状态估计阶段。

## 遵守的接口契约

- `angular_velocity` 已是 rad/s、`linear_acceleration` 已是 m/s²
  （厂商 SDK 已把 deg/s 除以 57.2957795），这里不再重复换算。
- `received_ns` 用 `std::chrono::steady_clock`，是**真实接收时刻**；
  `measured_ns` 保持为空。SDK 的 `header.stamp` 是发布时的 ROS 时钟，
  既不是采样时刻，也不与单调时钟同域，不能拿来伪造采样时间。
- 可选字段 `specific_force` / `orientation` 只在设备确实提供时填入。
  四元数未开启输出时 SDK 发 `(0,0,0,0)`，必须丢弃而不是交给
  `submit()`（否则返回 `invalid_orientation`）。
- `ImuMount` 默认**未标定**，不从 URDF 的 `imu_link` 占位变换推断安装姿态。
- `submit()` 的每个返回状态都显式处理；被拒绝的样本不会污染上次缓存。
  `read()` 只判断新鲜度，不刷新接收时间。

## 参数（config/h30_imu.yaml）

| 参数 | 默认 | 说明 |
|---|---|---|
| `imu_topic` | `/imu/data_raw` | 与 SDK 的 `imu_topic_ros` 保持一致 |
| `sensor_frame` | `imu_sensor` | 与 SDK 的 `frame_id`、ImuConfig 一致 |
| `base_frame` | `base_link` | `~/gyro_in_base` 的 header.frame_id |
| `timeout_ms` | 100 | 与 `hexapod_safety` 的 100 ms 规则一致 |
| `status_hz` | 10.0 | `~/status` 与缓存巡检频率 |
| `use_specific_force` | true | 是否填 `ImuSample::specific_force` |
| `use_orientation` | false | 需先用上位机开启四元数输出再打开 |
| `mount_calibrated` | false | 安装旋转是否已实测标定 |
| `sensor_to_base_quaternion` | `[0,0,0,1]` | `[x,y,z,w]`；仅标定后生效 |
| `mount_position_known` / `mount_position_in_base` | false / `[0,0,0]` | 预留杆臂补偿 |

厂商节点参数段 `yesense_pub` 也在同一文件里：`serial_port=/dev/wheeltec_IMU`、
`baud_rate=460800`、`driver_type=ros_serial`。
**`utc_to_all_headers` 必须保持 false**：为 true 时 SDK 不写 `header.frame_id`
且把 UTC 时间塞进 `header.stamp`，会直接破坏 frame 校验。

## 话题

| 话题 | 类型 | 说明 |
|---|---|---|
| 订阅 `/imu/data_raw` | `sensor_msgs/msg/Imu` | 厂商 SDK 输出 |
| 发布 `~/status` | `std_msgs/msg/String` | `key=value` 状态串：`status/submit/gyro_in_base/mount/received/accepted/rejected/orientation_skipped/age_ms` |
| 发布 `~/gyro_in_base` | `geometry_msgs/msg/Vector3Stamped` | 仅 `mount_calibrated=true` 且样本被接受时 |

## 构建与运行

```bash
source /opt/ros/humble/setup.bash
cd ~/six_leg_lzx-2.0/ros2_ws
colcon build --packages-up-to hexapod_estimation_ros
source install/setup.bash
colcon test --packages-select hexapod_estimation hexapod_estimation_ros
ros2 launch hexapod_estimation_ros h30_imu.launch.py
```

主工程已收纳依赖源码：`../third_party/serial`、`yesense_interface`、
`yesense_std_ros2`。构建时使用本机编译的 serial 包，不使用厂商 x86-64 二进制：

```bash
bash src/hexapod_estimation_ros/scripts/build_serial_arm64.sh "$PWD"
```

上述脚本只构建，不启动任何节点；历史文件名保留，实际也支持 x86-64 开发机。
udev 规则安装、Docker 设备映射和安装姿态标定属于后续设备接入步骤，
本次代码归档没有在 Nano 上执行这些动作。
完整代码清单和接入状态见 [IMU 整理记录](../../../docs/imu-code-inventory-2026-12-13.md)。

## 测试与接入状态

`test/test_imu_bridge_contract.py` 是静态契约检查（不需要 ROS 运行时），
校验 frame/topic 一致性、时钟与可选字段约束、未标定默认值、udev 规则。
运行期链路检查用 `scripts/check_h30_runtime.py --topic`。

截至本次整理，当前 GUI 的 Python CAN 会话没有 IMU 订阅，桥接节点也没有发布
机身姿态或里程计。`~/gyro_in_base` 仅表示角速度；该输出可用并不代表整机调平
或姿态闭环已经接通。实机型号、输出字段及安装方向仍需在下一步接入中确认。

后续实际采集已接通，约 200 Hz 的角速度、加速度及有效原始四元数可读。
独立 Docker 的管理与观察入口为主工程 `scripts/deployment/imu.sh`；
实测记录见 [IMU 实际采集](../../../docs/imu-runtime-2026-12-13.md)。
安装姿态仍未标定，数据尚未接入整机控制。
