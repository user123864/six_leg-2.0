# 左前 coxa 原始采集与参考姿态

2026-12-04 更新：用户已确认全零姿态为各腿水平伸直，以及电机转动符号。
无需重复标定固件零位；名义零位与方向已登记，后续以
[当前实物坐标约定](motor-coordinate-convention-2026-12-04.md) 为准。
以下未确认零位的描述是 12 月 2 日采集时的历史状态，不代表最新确认。

2026-12-02 的只读样例采集了 40 个电机轴角度样本，平均 0.2431906615 rad
（13.93379852°），样本位置跨度为 0。该数值是当时的电机轴读数，未被定义成 URDF 零位。
用户选择先采集原始角度，因此方向、参考关节角、候选零位和机械限位仍未确认。

2026-12-04 原桌面界面已接入独立的 Nano 只读角度查询，不再依赖旧运动控制服务。
在 Ubuntu 运行 `.venv-platform/bin/python -B tools/desktop/hexapod_gui.py`，连接 Nano 后
使用“实机电机”页。顶部显示“机械标定 · 只读电机轴角度”，约每秒刷新；运动按钮禁用。
后端只允许量程读取和状态刷新，不使能、不失能、不写零位、参数或 Flash。
界面选择左前髋关节后，“位置 (°)”仍是固件轴角，不是已标定的 URDF 关节角。

## 下一次如何确定参考姿态

规范源模型 `hexapod_description/urdf/hexapod.urdf.xacro` 定义：

- `lf_coxa_joint` 原点在 base_link 的 `(0.12182, 0.07682, -0.026)` 米；
- 零角时 coxa_link 坐标系相对 base_link 绕 Z 转约 45°；
- 正转轴为局部 `(0,0,-1)`，沿机身 +Z 方向俯视时正关节角对应顺时针；
- 转轴中心到 femur 转轴中心的平面投影在零角时相对机身 +X 约 45.0383°。

以上描述的是模型坐标与转轴中心，不是任意外壳边缘。先核对实物的机身朝向、
关节中心及装配关系，再选可重复测量的参考姿态。模型关节零角未必等于电机固件设零。

电机失能、机身有支撑时，可由现场人员建立参考姿态。采集工具只读取反馈，
不自动摆腿、不使能、不保存电机零点：

```bash
sudo python3 scripts/deployment/calibration_capture.py \
  --config config/lowids-20261201/motors.yaml --joint lf_coxa_joint \
  --label current_pose_unconfirmed --output logs/lf-coxa-new-sample.json
```

先后采集人工调整前后的稳定读数，并由现场观察确认是否沿模型正方向移动，
才能填写 `direction=1` 或 `-1`。给定已确认的 URDF 参考角后，计算关系为：

```text
motor_zero_rad = motor_reference_rad - direction × urdf_reference_rad
```

工具的 `--reference-urdf-deg` 与 `--direction` 必须同时提供；只输出候选零位，
不会自动覆盖运行配置。没有参考姿态时，当前角度保持为原始观测，候选零位为 null。
运行限位、速度和力矩上限需另行测量与确认，不能用协议量程替代。

原始样例及时间戳见 `output/deployment/20261202_safety/logs/lf-coxa-current-pose.json`。
