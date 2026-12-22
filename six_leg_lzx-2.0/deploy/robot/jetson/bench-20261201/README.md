# Jetson 无 IMU 台架配置

`joint-calibration.csv` 列出了 18 个关节及仓库当前地址映射。软件版本和协议量程已按
现场只读查询补入，机械标定与运行限位字段仍为空，`confirmed=false`；该表不是可以
直接激活硬件的电机配置。查询得到的当前角度没有已确认的机构姿态对应，因此不填作零位。

角度统一填弧度。`motor_reference_rad` 是某个可重复参考姿态下的电机反馈角，
`urdf_reference_rad` 是同一姿态的模型关节角；`direction` 必须通过现场观察确定为
`1` 或 `-1`。零位计算为 `motor_reference_rad - direction * urdf_reference_rad`。

`motor_min_rad/motor_max_rad` 是留有机械余量的电机侧可用范围。
`velocity_limit_rad_s/effort_limit_nm` 是本次运行的保守限制；`kp_max/kd_max`
是允许的增益上限。协议的 `PMAX/VMAX/TMAX` 与这些运行限制分别记录，不能相互替代。
硬件、软件版本及协议量程优先从实际设备读取；读取失败时留空。

当前台架程序只允许选择同一条腿的最多三个关节，默认入口只选一个关节。
需要全部 18 关节完成标定和显式确认坐标对齐，才允许 arm；没有 IMU 或机身平衡控制。
