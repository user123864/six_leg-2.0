# 当前低 ID 地址配置

每侧 ESC_ID 为 1～9，MST_ID 保留原值。2026-12-04 已同步用户给定的电机坐标限位：
coxa ±50°、femur [-90,+10]°、tibia [0,130]°。本目录仍保留 `calibration: null`，
用于原始量观测；完整名义坐标映射另存于 `../coordinates-20261204/motors.bench.yaml`。

现场部署副本为 `/home/robot/hexapod_platform_docker/20261201_noimu/config/lowids-20261201/`。
source 其中的 `runtime.env` 可选中配套镜像及现场 profile。旧高 ID 的历史配置不再是当前入口。

详细写入、保存回执和掉电验证状态见 `docs/id-migration-2026-12-01.md`。
