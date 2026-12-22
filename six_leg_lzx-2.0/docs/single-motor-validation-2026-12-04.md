# GUI 单电机实机验证链路

2026-12-04 部署目录：`/home/robot/hexapod_platform_docker/20261201_noimu`。
镜像：`hexapod-platform:single-motor-20261204`，
ID：`sha256:3f121aa19e1625f00a399ddb1518600631aedfc0c9c218f21519bf75e515c06b`。

## 控制与停止

GUI → 已认证 SSH direct-tcpip → Nano 127.0.0.1:8768 → 单电机会话状态机 → SocketCAN。
后台不向局域网开放端口。ROS 63 域的既有软件急停源保持唯一；新后台订阅它，并反馈会话状态。
一次会话只向所选电机发送 FC 与 MIT 命令，其余电机只查询状态、保持失能。
全部失能、急停、会话结束和故障共用后台的失能出口，核验 18 台新鲜 FD 回执。
原 `hexapod.service` 保持停止；`physical.sh` 与单电机服务互斥。

源失联、急停、客户端租约过期、反馈/调度故障均停止。新的源互锁拒绝在单电机会话运行中、
未确认全部失能或后台状态过期时复位。急停回执与真实电机失能确认分开显示。
单电机服务独立持有 CAN；这轮没有修改旧台架的 ±2°/3 秒限制，也没有启用整机步态。

## 配置及预算

使用 `config/coordinates-20261204/motors.bench.yaml`，增加 `single_motor` 允许模式。
电机角限位：coxa [-50,50]°、femur [-90,+10]°、tibia [0,130]°。
2026-12-04 初次部署预算为 Kp<=5、Kd<=0.2。2026-12-05 本机代码和配置调整为 Kp<=20、Kd<=2，
指令速度<=0.05 rad/s、力矩预算于 2026-12-05 按用户要求调整为 3 N·m。此项更新已于 2026-12-05 同步到 Nano，见下方部署验收。
GUI 的时长检查包含五次轨迹峰值速度；最多 180 秒，加 0.5 秒增益接入及最多 2 秒终点检查。
跟踪误差超过 5°、实测速度超过 0.5 rad/s、MOS/线圈温度达到 50°C、力矩超过预算会停止。
所选电机起点须在限位内；编码反馈允许一个位置 LSB（约 0.022°）容差。
指令编码本身仍保持在严格机械区间内，特别处理 femur/tibia 的零角端点。
后台启动只读取地址、反馈地址、模式、量程、CAN_BR 和 TIMEOUT，并检查与已验证值一致；
不写寄存器、Flash、固件零位或清除未知故障。

## 使用

```bash
sudo systemctl start hexapod-can.service
cd /home/robot/hexapod_platform_docker/20261201_noimu
bash scripts/deployment/estop.sh start
bash scripts/deployment/single_motor.sh start
```

Ubuntu GUI 使用原启动命令，不加 `--demo`。连接后选中所需电机，明确复位急停，
编辑参数，点击“预检 / 预览”，核对起点、目标与预算，再在 20 秒内点击“执行单电机”。
预检不使能。参数改变后需重新预检，起点改变超过 0.25° 也会拒绝执行。
运行期间保持界面在线，每次快照续约当前所有者和 run_id；断开超过 0.5 秒停止并锁存。
故障或急停后不自动恢复。Kp/Kd 显示的是实际编码并成功送交 CAN 的控制端报告，
不是固件增益回读；停止和旧数据不沿用为当前增益。

宿主机先验证 USB 序列号与 slcand 映射，再将映射 JSON 提供给容器；容器再次检查 USB、
接口类型、UP 和 MTU。这样不需要读取宿主机进程空间或授予 privileged 权限。
单电机日志位于 `logs/20261204_single_motor/`，含下发帧、所选轴反馈、阶段和失能回执。
`single_motor.sh stop` 请求统一软件急停；不是停止容器的命令。

## 已完成的验收

- 12 项无 CAN 的状态机/真实 MIT 编码测试通过：仅所选轴使能、到位/失能、
  客户端/急停/反馈失联、调度缺口、跟踪失败、失能回执缺失、过期预检及零角编码边界。
- 21 项 GUI 测试通过，含两次明确操作才执行、修改参数使预检失效，以及相对轨迹起终点冻结。
- 5 项急停纯逻辑测试通过，新后台的实际 ROS 复位/锁存请求在 Nano 上得到回执。
- Nano 的非法角度、过高增益、过短时长和不合法 femur 参数被拒绝；
  LF coxa 的合法只读预检通过，之后撤销并重新锁定急停，18 台失能确认。
- 预检验收阶段的日志统计 enable=0、command=0；未发送 start 操作。
  该验收证明软件链路和停止确认，不代替用户接下来进行的位置跟踪验证。

部署时观察到部分 femur 超出新机械范围，后台按每次所选电机的真实起点重新检查，
不会自动把超限电机拉回零位。交付 GUI 预选 LF coxa，相对 +5°、6 秒、Kp=2、Kd=0.1，
保持急停锁定且不自动预检或执行。真实动作及方向结果仍由现场验证。

## 2026-12-05 增益对照及待部署更新

参考仓库固定到提交 `42d2b16fa67eb9c72c1f6fe1c9dee8a9bf519fbf`。
[left_side.xml](https://github.com/user123864/six_leg-robot/blob/42d2b16fa67eb9c72c1f6fe1c9dee8a9bf519fbf/six_leglzx-1.0/dual_side_control/config/left_side.xml)
和 right_side.xml 配置初始 Kp 25～45，
[mit_driver.py 的 send_command](https://github.com/user123864/six_leg-robot/blob/42d2b16fa67eb9c72c1f6fe1c9dee8a9bf519fbf/six_leglzx-1.0/dual_side_control/driver_code/src/python/mit_driver.py#L240)
按每轴 kp_max=20、kd_max=2 限幅，所以旧版普通命令路径在 MIT 量化前为：

| 类型 | Kp | Kd |
|---|---:|---:|
| coxa | 20 | 0.5 |
| femur | 20 | 0.8 |
| tibia | 20 | 0.8 |

当前默认及显式参考按钮采用这组参数；预检、capabilities 与 CAN 编码共用增益预算函数，
更严格的旧配置仍取更低限额。未删除增益接入、角度、跟踪误差、速度、温度或力矩保护。
预计力矩超限和跟踪误差超限分开报告，并保存停机瞬间误差、预计/反馈力矩、预算与编码后的增益。
GUI 用中文解释并显示具体数值；停机后的 elapsed_sec 保留为实际停止时刻，避免清零。

35 项 GUI 测试增加到 38 项，14 项后台测试增加到 17 项。
覆盖旧版参考参数经真实编码器发送、较低预算仍有效，以及卡住的轴在提高 Kp 后依然受 0.5 N·m 预算保护。
没有执行真实电机动作。Kp 增大不保证现有力矩预算足以带动腿部，需要当前装配状态的实际验收。
最初 SSH 返回 No route to host；恢复连接后已完成部署，见下方验收。
原源码及逐轴对照在 `output/reference/20261205-dual-side-control/`。

## 2026-12-05 Nano 更新验收

当前单电机镜像 `hexapod-platform:single-motor-20261205-gains`，
ID `sha256:9d422e32a894103de653957d0f9dafb568dfa5e0b7b82d45ccc476b64a94dc15`。
启动脚本默认镜像同步更新；旧容器停止并改名保留，配置和源文件在 Nano 的
`output/updates/20261205-gains-20261205_142640/` 备份。

连接时发现 CAN 服务未启动、can1 不存在，导致旧容器重复重启。
先锁定软件急停、停止旧容器，再启动独立 CAN 服务；没有启用旧 hexapod.service。
校验更新包摘要后构建镜像，容器内 17 项测试通过，随后更新配置并创建新版后台。
实际 RPC 报告 max_kp=20、max_kd=2；六个 femur 范围均为 [-90,+10]°。
30 次连续快照中 18 台均有新鲜失能反馈，最大帧龄约 68.16 ms，急停锁定、会话空闲。
日志记录 18 次失能及对应回执，enable=0、command=0。本次未执行真实电机运动。

Nano 验收文件：`output/updates/20261205-gains-acceptance/acceptance.json`。
本机验收副本：`output/deployment/20261205-single-motor-gains/jetson-acceptance.json`。

## 2026-12-05 力矩预算更新为 3 N·m

按用户要求将当前单电机配置中 18 轴的 calibration.effort_limit_nm 从 0.5 更新为 3.0。
这是配置更新，复用镜像 `hexapod-platform:single-motor-20261205-gains`；后台重启后从配置加载。
预计力矩检查、实际反馈力矩检查和 GUI 显示均读取同一预算。
原配置备份：Nano `output/updates/20261205-torque3-20261205_151109/motors.bench.before.yaml`。

18 项本机后台测试通过，覆盖高于旧 0.5 N·m 的估算值在新预算内继续运行、
反馈超过 3 N·m 时停止，以及显式低预算配置依然受原阈值约束。
实际重启后连续 30 份快照均报告 max_effort_nm=3.0、18 台新鲜失能、急停锁定；
最大帧龄约 65.68 ms。新日志只有状态查询、18 次失能和对应回执，未发送使能或运动帧。
GUI 从后台回执直接显示“力矩预算 ±3 N·m”，刷新或重新连接即可获取。
验收副本：`output/deployment/20261205-torque3/jetson-acceptance.json`。

## 2026-12-05 反馈超限诊断与急停时间戳修复

用户截图对应 run_id `fe80ad91b20c9cd7d6c4e49f`，LF tibia 从约 0.863° 向 15° 运动，
Kp=15、Kd=0.5、轨迹 10 秒，在运动约 1.748 秒时停止。原告警 selected_feedback_limit 合并了四种检查。
原始反馈 `13803b8107fc1e1d` 对应状态 1、位置 1.3005°、速度 +0.241758 rad/s、
力矩 -0.017094 N·m、MOS 30℃、线圈 29℃。只有速度超过了当时的 0.2 rad/s 阈值；
角度在 [0,130]°、力矩在 ±3 N·m、两温度低于 50℃。

相邻两帧间隔 8.882 ms、角度增加约 0.1311°，得到约 0.2577 rad/s 的差分速度，
支持真实短时加速的判断。最近五次记录的速度峰值均超过 0.2 rad/s，其他反馈项均在限制内。
这些证据定位了停机触发项，尚不能确定尖峰来自摩擦、重力负载、阻尼或其他动态因素。
目前真实单电机轨迹跟踪仍未完成成功验收；通信、镜像构建和保护测试不能替代实机到位验收。

反馈检查拆成 selected_position_limit、selected_velocity_limit、selected_effort_limit、
selected_temperature_limit。停机结果保存原始帧、触发数值和阈值、温度、帧龄、状态、当前阶段、
上次下发命令及所有越限项；GUI 显示具体数值，停机后不被归零反馈覆盖，并滚动到故障说明。
实际阈值不变：实际速度 0.2 rad/s、力矩 3 N·m、温度 50℃、跟踪误差 5°。

另有一个独立的软件竞态：control 和 snapshot 在取锁前采集时间，等锁时急停回调可能更新 estop_at，
导致 now<estop_at，被误判为急停回执无效。两项可重复的无硬件测试在修复前均失败，
改为锁内采时后通过；会话状态新增 estop_age_ms 供诊断。
这修复了可证明的软件误报路径，不意味着此前所有急停状态超时都由同一原因造成。

本机 39 项 GUI 测试、24 项后台测试通过。原始数据、结论、真实反馈离线重放及 GUI 重放截图：
`output/diagnostics/20261205-feedback-limit/`。

诊断与采时修复已部署到 Nano 当前镜像 `hexapod-platform:single-motor-20261205-diagnostics`，
ID `sha256:5b0952be7509b97711d373d670c8458235f8f552bbb99b4763bf13c8ff69d40b`。
容器内 24 项后台测试通过；随后连续 100 次只读查询，急停回执年龄均为正且小于 100 ms，
实测约 0.854～24.635 ms，18 台始终确认失能、急停锁定，未发送使能或运动帧。
本次保持角度、速度、力矩、温度与心跳阈值；未进行新的物理动作测试。
验收文件：`output/deployment/20261205-diagnostics-clock/jetson-acceptance.json`。
本机 GUI 需要重开以加载新诊断文字和故障区自动滚动。

## 2026-12-05 实际速度保护调整为 0.5 rad/s

用户明确选择实际反馈超速停机阈值 0.5 rad/s（28.65°/s）。
新增配置 profile.single_motor_limits.actual_velocity_limit_rad_s，启动时验证为 (0,30] rad/s 内的有限数；
旧配置缺字段时保持 0.2 rad/s 默认值。capabilities 返回实际阈值，停机诊断也记录该配置值。
参考轨迹速度继续使用每轴 calibration.velocity_limit_rad_s=0.05 rad/s；GUI 分开显示两项。

镜像 `hexapod-platform:single-motor-20261205-speed05`，
ID `sha256:6f9f7ce36480c86b31c748efcfc7f891ff0fc9b599f6e2b319354969b68dc9af`。
本机 40 项 GUI、26 项后台测试通过；容器内 26 项测试通过。
覆盖此前约 0.242 rad/s 样本在新预算内继续、0.5 边界允许、0.51 触发停机，以及旧默认和无效配置。
50 次实际只读回执均确认 actual_velocity_limit_rad_s=0.5、参考上限 0.05、力矩 3，
18 台新鲜失能、急停锁定。新日志未发送使能或运动帧，未进行新的物理运动测试。
验收：`output/deployment/20261205-speed05/jetson-acceptance.json`。
