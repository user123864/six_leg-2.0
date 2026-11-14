# Windows dry-run 控制台

2026-11-09。控制台通过 SSH 管理 Jetson 上已验收的 dry-run 容器。运行时，界面显示两个控制器的状态以及 `/joint_states` 中的 18 个关节回显值。[Jetson 容器验收](01-jetson-dryrun-deployment.md)

在已接入实验室网络的 Windows PowerShell 中打开界面。

```powershell
cd D:\1hexapod_robot\six_leg_lzx-2.0
.\platform.ps1
```

其他电脑首次运行时，用 `.\platform.ps1 -Setup` 创建 `.venv-platform`、安装固定版本依赖并启动界面。当前验证环境是 Python 3.11.9、PySide6 6.11.2 和 Paramiko 4.0.0。[依赖清单](../tools/desktop/requirements.txt)

1. 在界面输入 SSH 密码并点“连接”。默认主机是 `192.168.31.84`，用户是 `robot`。首次连接需在终端运行环境检查脚本核对主机指纹。[连接说明](../scripts/deployment/README.md)
2. 点“启动 dry-run”。等状态显示已读取 18 关节，再看位置、速度、力矩和右侧的控制器状态。
3. 点“查看容器日志”读取 Jetson 上的启动记录。界面也会保存本地操作和错误日志，文件路径显示在窗口底部。
4. 点“停止 dry-run”，等容器状态变为“未启动”，再断开连接。关闭窗口会断开 SSH，已启动的容器由“停止 dry-run”操作结束。

Windows 端用 SSH 调用既有部署脚本。`snapshot` 检查容器状态和初始化标记，然后在容器中读取 ROS。界面每次请求完成后等待约 4 秒再刷新，连接中断或快照无效时清空旧数值并显示错误。[桌面入口](../tools/desktop/hexapod_gui.py) · [远程操作](../scripts/deployment/dryrun.sh) · [状态读取](../deploy/docker/read_dryrun_state.py)

Windows 原生 Qt 验收通过了连接、启动、18 关节与两个控制器状态显示、取日志、停止和断开。启动参数使用 Docker init 转发 `SIGINT`，让 ROS 先停用控制器并退出。独立退出测试返回 `0`，部署脚本复验的停止耗时为 1.16 秒。验收包内的 `desktop_review_20261109_final.json` 和同名 PNG 分别为报告和实测截图。`logs/deployment/acceptance_20261108_09.zip`（部署电脑本地归档）

当前交付覆盖软件启停、回显状态、日志和连接异常提示。IMU、真实电机反馈及站立、前进等运动操作需接入团队相应接口。
