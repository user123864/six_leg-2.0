# IMU 实际采集（2026-12-13）

已在 Nano `192.168.31.85` 启动独立容器 `hexapod-imu`。
串口稳定路径为 `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029167-if00`，
映射到容器内 `/dev/hexapod_imu`；波特率 460800。
使用 H30/Yesense 原有串口驱动和 `h30_imu_bridge`，未更改设备固件参数。
电机、CAN、急停服务未重启，整机步行放行标志未修改。

## 真实读取结果

5 秒观察收到 1000 条样本，接收速率约 **200.08 Hz**，最大接收间隔 **16.50 ms**。
全部样本角速度、加速度有限，帧名均为 `imu_sensor`，没有重复或倒退的 ROS 消息时间戳。
桥接状态为 `ready`、`submit=ready`，拒绝计数为 0。
这是本次短时观察结果，不代表长期链路或所有负载条件已经验收。

| 数据 | 一次采样示例（X / Y / Z） | 坐标与单位 |
|---|---|---|
| 角速度 | 0.00322 / -0.00104 / -0.00364 | 传感器系，rad/s |
| 加速度计比力 | 0.01120 / 0.19676 / -9.69529 | 传感器系，m/s²，含重力响应 |
| 原始四元数 | 0.96451 / -0.26386 / -0.00224 / 0.00917 | x / y / z / w，1000 条均为有效单位四元数 |
| 由原始四元数换算的欧拉角 | 178.92 / -0.03 / -30.60 | roll / pitch / yaw，度，传感器相对设备参考系 |

姿态值没有补偿实物安装方向，不能把上述 roll 直接解释为机器人机身倾角。
桥接配置仍为 `mount_calibrated=false`、`use_orientation=false`；观察工具直接读取
`/imu/data_raw` 的实际四元数并换算欧拉角，没有假定安装旋转。
`/h30_imu_bridge/gyro_in_base` 虽已注册话题，但安装标定前不会发布有效的机身角速度。
本次没有生成里程计或将原始数据接入 GUI 的电机控制闭环。

## Nano 上的操作命令

```bash
cd /home/robot/hexapod_platform_docker/20261201_noimu
bash scripts/deployment/imu.sh status
bash scripts/deployment/imu.sh read
```

`read` 默认观察 5 秒，以 JSON 显示频率、数据新鲜度、角速度、加速度、原始姿态与桥接状态。
其他命令：

```bash
bash scripts/deployment/imu.sh logs
bash scripts/deployment/imu.sh stop
bash scripts/deployment/imu.sh start
bash scripts/deployment/imu.sh restart
```

上述命令只管理 `hexapod-imu`。停止采集不会停止电机或触发软件急停；
当前电机控制会话尚未依赖 IMU。IMU 拔插后若设备映射失效，使用 `restart` 重建容器。
串口由驱动独占使用，观察数据时使用 `read` 订阅 ROS，不另外打开串口。

容器采用 `unless-stopped` 重启策略；显式 stop 后不会因 Nano 重启而自动恢复。
本次复用已经 ARM64 验证过的安装目录
`output/20261213-imu-codecheck/install`，只读挂载为 `/imu_ws/install`。
这份目录和 `scripts/deployment/imu_read.py` 是采集服务的运行依赖，需保留。
没有重新编译或改写正在运行的电机镜像。

本地真实读取记录：`output/deployment/20261213-imu-live/readback.json`。
