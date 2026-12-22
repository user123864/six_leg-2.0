# 用户确认的名义零位、方向与机械行程

`motors.bench.yaml` 基于已完成掉电验证的低 ID 配置，保留 CAN 地址、USB 序列号、
协议量程和固件看门狗记录。

18 台均登记电机零位 0；方向依据用户约定与 MuJoCo 离线几何核对。
电机坐标限位：coxa [-50,50]°、femur [-90,+10]°、tibia [0,130]°。
映射后 RF femur 模型范围为 [-10,90]°，其余 femur 为 [-90,+10]°，tibia 均为 [-130,0]°。

2026-12-05 对照旧版实际发送前的限幅，增益预算调整为 kp<=20、kd<=2。
默认参考 coxa Kp/Kd=20/0.5，femur/tibia=20/0.8。限速仍为 0.05 rad/s、限矩为 3 N·m（2026-12-05 用户调整）。
XML 初始 Kp 25～45 会被旧版 Python 发送函数限至 20；这些参考值尚需当前装配负载实测。
可用在固定机身的既有单关节/单腿台架入口，以及独立 single_motor 单电机会话入口，保持急停、显式 arm、3 秒和 ±2° 限制。
`physical.sh` 根据 allowed_control_modes 拒绝用此配置启动整机步态。

LR/RR 前向已记录为模型 -X；行走命令坐标转换尚未实现，不能把元数据当作已改变 `/cmd_vel`。
用户限位与方向尚未经过本轮实机小角度动作复核；本轮只更新配置，没有使能电机。

2026-12-05 已部署到 Nano，现场副本：`config/coordinates-20261204/motors.bench.yaml`。
当前单电机镜像：`hexapod-platform:single-motor-20261205-speed05`；更新后保持急停锁定、18 台失能。

GUI 单电机后台已接通，支持完整机械范围内的显式预检与执行。原台架 ±2°/3 秒限制保持；
单电机会话仍受速度、增益、力矩、温度与心跳预算约束。详见 docs/single-motor-validation-2026-12-04.md。

实际反馈超速停机阈值由 profile.single_motor_limits.actual_velocity_limit_rad_s 指定，用户确认新值为 0.5 rad/s（28.65°/s）。
参考轨迹速度上限仍为每轴 calibration.velocity_limit_rad_s=0.05 rad/s（2.86°/s），GUI 分别显示两项。
旧配置缺少实际速度字段时保持原 0.2 rad/s 默认值。
