# 达妙电机规格书与 3D 模型链接索引

三款电机官方资料仓库体积合计约 **525 MB**，已通过 `.gitignore` 排除出本仓 Git 追踪；如需本地查阅手册、2D 图纸或 3D 模型，可直接访问下方官方链接或执行 `bash scripts/fetch_external_deps.sh --all`。

| 型号 | 装机位置与数量 | 官方仓库链接 | 标定参数摘要（已入库） |
| :--- | :--- | :--- | :--- |
| `DM-J4310P-2EC` | `hip_pitch` (L/R), `arm_pitch` (L/R) · 共 4 颗 | <https://github.com/dmBots/DM-J4310P-2EC> | 10:1 · $R=584.6\,\text{m}\Omega$ · MIT `12.5/30/10` |
| `DM-J4310-2EC` | 其余腿/臂/头关节 · 共 14 颗 | <https://github.com/dmBots/DM-J4310-2EC> | 10:1 · $R=639.8\,\text{m}\Omega$ · MIT `12.5/30/10` |
| `DM-J3507-2EC` | `arm_yaw` (L/R) · 共 2 颗 | <https://github.com/dmBots/DM-J3507-2EC> | 7:1 · $R=1059\,\text{m}\Omega$ · MIT **`12.566/50/5`** |

完整结构化电参数见 [`configs/actuators/nominal_actuators.yaml`](../../configs/actuators/nominal_actuators.yaml)。
