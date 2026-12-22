# Humble dry-run 容器

整机实机链的构建、只读接入和显式使能说明见 [Humble 实机容器](physical.md)。

用途：在独立容器内构建团队现有 bringup 链，验证 18 关节、控制器及命令回显。使用 [官方 ROS 镜像](https://hub.docker.com/_/ros) `ros:humble-ros-base-jammy`（支持 ARM64），CPU 运行。无 NVIDIA GPU、CAN 或实物行走验证。

本目录文件已准备；实际构建/运行结果以 `logs/deployment` 的记录为准，不能仅凭 Dockerfile 存在判定通过。

在 Linux 项目根目录运行：

```bash
sudo docker build -f deploy/docker/Dockerfile.dryrun -t hexapod-platform:dryrun .
mkdir -p logs/deployment/smoke
sudo docker run --rm --runtime=runc --network bridge \
  -v "$PWD/logs/deployment/smoke:/logs" \
  hexapod-platform:dryrun /opt/hexapod/dryrun_smoke.sh
```

运行时的 `--runtime=runc` 用于避免依赖 Jetson GPU 运行时；构建采用 Docker daemon 的默认运行时，本次已核对目标机默认是 runc。目标机 Docker 20.10.7 的 build 命令不接受 `--runtime`，所以只在 run 中指定。运行使用 Docker bridge，并保留 `ROS_LOCALHOST_ONLY=1`；未使用 host 网络、端口映射、privileged、设备映射或 Docker socket 挂载。首次构建需要 Docker Hub、Ubuntu 和 ROS 软件源网络可达。

本机实测 `--network none` 时，控制器加载后 `list_controllers` 服务超时；bridge 配置曾完整通过，但原并行启动的重复运行仍出现失败，不能把网络配置当作已证实的唯一原因。额外的 UDP-only/none 和取消 localhost/none 对照也未通过。当前 bringup 改为一个 spawner 顺序初始化，自动检查等待成功标记后才查询控制器；服务响应预算为 15 秒。最终结果及重复启动记录见部署报告，尚未进一步定位旧内核/DDS 组合内部的具体机制。

镜像构建会运行所选包的现有测试；检查脚本另外确认描述为已知插件且 `dry_run=true`，等待两个控制器 active，读取 18 关节，再验证 `lf_coxa_joint=0.1 rad` 和恢复零值的回显。它不是物理关节运动实验。先核对 `dryrun_check.json` 的 `passed`，失败时查看 `bringup.log`。

Jetson Nano 4 GB 使用顺序构建和 `-j1`。这里仅构建七个 bringup 所需包，未构建 Pinocchio/model/gait/estimation，也未安装 PyTorch。当前模型/控制源码不需要为容器另写一份。

默认启动命令也可运行 bringup，但自动演示应优先使用上面的 smoke 入口，检查完自动结束 launch。退出不会表示真实机器人已完成停步；本入口只用于 dry-run。

## 用现有镜像查看或点动一个实机关节

在 Jetson 的部署目录运行以下命令。镜像启动一个临时客户端容器，通过默认 Docker bridge 连接 Jetson 上的 `hexapod.service`（TCP 5000）和只读监控 `hexapod-can-health.service`（TCP 5001）。CAN 仍由宿主机的驱动进程负责。

```bash
bash scripts/deployment/motor.sh status lf_coxa_joint
```

角度使用宿主驱动的电机坐标。输出包含位置、速度、力矩，以及对应 CAN 反馈的状态和时效。用 `feedback_fresh` 和 `feedback_age_ms` 判断位置是否过期。

点动需要给宿主控制服务加载补丁。将本目录的 `jetson_joint.py`、`jetson_joint_lifecycle.py` 和 `jetson_joint_jog.patch` 放到 Jetson 的部署目录，先验证补丁，再从该目录安装：

```bash
host_controller="$HOME/dual_side_control/systemd"
patch --dry-run "$host_controller/hexapod_controller.py" deploy/docker/jetson_joint_jog.patch
install -m 0644 deploy/docker/jetson_joint.py deploy/docker/jetson_joint_lifecycle.py "$host_controller/"
patch --backup --suffix=.before-docker-jog \
  "$host_controller/hexapod_controller.py" deploy/docker/jetson_joint_jog.patch
```

在可中断机器人控制的维护时段重启 `hexapod.service` 以加载补丁。该服务重启会重建左右 CAN 链路。回滚时恢复 `hexapod_controller.py.before-docker-jog`，然后再次重启服务。

```bash
bash scripts/deployment/motor.sh enable lf_coxa_joint
bash scripts/deployment/motor.sh preview lf_coxa_joint --delta-deg 1
bash scripts/deployment/motor.sh jog lf_coxa_joint --delta-deg 1
bash scripts/deployment/motor.sh disable lf_coxa_joint
```

`enable` 和 `disable` 只对所选电机发送固件使能/失能帧。若电机反馈的状态位与地址重叠，回执会显示指令已下发，并标记固件状态无法独立确认。

`preview` 只读，返回当前与目标角度。`jog` 在宿主端执行一次 ±2° 内的相对点动。它要求整机输出空闲、所选电机已使能或状态位重叠但已明确下发使能，并检查反馈时效和配置限位。点动使用电机配置内的增益，Kp 上限为 20。跟踪误差修正的估算总力矩上限为 0.75 N·m，并在反馈力矩超限时结束测试。结束后清除所选关节的驱动输出，由宿主驱动发送零增益、零前馈指令。`driver_output_cleared` 对应驱动输出，固件失能由 `disable` 执行。
