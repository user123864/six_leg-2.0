# Humble dry-run 容器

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
