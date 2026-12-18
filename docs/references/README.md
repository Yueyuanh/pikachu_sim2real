# 参考论文与外部资源索引

为保持 GitHub 仓库轻量，大型 PDF 与厂商二进制仓库不直接提交至 Git，请通过下方官方链接或一键脚本获取。

## 1. 核心理论框架：PACE

- **论文标题**：*Towards bridging the gap: Systematic sim-to-real transfer for diverse legged robots*
- **作者**：Filip Bjelonic, Fabian Tischhauser, Marco Hutter（ETH Zurich, Robotic Systems Lab）
- **期刊 / 预印本**：IJRR 2026（DOI: `10.1177/02783649261459628`）
- **在线链接**：<https://arxiv.org/abs/2509.06342>
- **本地存放路径**（已加入 `.gitignore`）：`docs/references/PACE.pdf`
- **本仓库采用的 PACE 核心范式**：
  1. **悬空固定基座 Chirp 激励（`0.1–2.0 Hz`）**：安全、无漂移地隔离单关节与传动链动力学，无需先有稳定步态策略。
  2. **最小可解释白盒参数集 + CMA-ES 拟合**：仅凭编码器反馈拟合电枢惯量 $J_a$、粘滞阻尼 $d$、库伦摩擦 $f_c$、通信/控制延迟 $\Delta t$、编码器偏置 $q_{bias}$。
  3. **PMSM 物理转矩-转速饱和包络与能耗模型**：由电机相电阻 $R$、磁链 $\lambda$、减速比与母线电压推导物理约束，回灌上游训练。
  4. **位置饱和硬件保护（§2.3.2）**：真机部署端实施关节位置软限位饱和保护，避免过冲伤机。

## 2. 达妙电机官方资料与驱动链接

| 资源 | 远端地址 | 本地目录（已 `.gitignore`） | 说明 |
| :--- | :--- | :--- | :--- |
| `dm_control_python` | <https://github.com/cmjang/DM_Control_Python> | `01-motors/dm_control_python_v1`（**已收编入库**） | 达妙普通 USB2CAN 串口驱动，已修复 5 处上游隐患并直接纳入本仓追踪 |
| `dm-motor-sdk` | <https://github.com/dmBots/dm-motor-sdk> | `01-motors/dm-motor-sdk` | 可选（提交 `bbcb903`），**仅支持 USB2CANFD V2 / SocketCAN**，留作协议与未来升级参考 |
| `motor-debugging-tool` | <https://github.com/dmBots/motor-debugging-tool> | `01-motors/motor-debugging-tool` | 可选（~738 MB），上位机标定、改 ID、升级固件 |
| `DM-J4310P-2EC` 资料 | <https://github.com/dmBots/DM-J4310P-2EC> | `01-motors/specs/DM-J4310P-2EC` | 可选，用于 `hip_pitch`、`arm_pitch`（共 4 颗） |
| `DM-J4310-2EC` 资料 | <https://github.com/dmBots/DM-J4310-2EC> | `01-motors/specs/DM-J4310-2EC` | 可选，用于其余腿/臂/头关节（共 14 颗） |
| `DM-J3507-2EC` 资料 | <https://github.com/dmBots/DM-J3507-2EC> | `01-motors/specs/DM-J3507-2EC` | 可选，用于左右 `arm_yaw`（共 2 颗） |

一键拉取脚本：`bash scripts/fetch_external_deps.sh`（加 `--all` 下载全部可选资料）。

## 3. 上游 RL 训练与同环境 Sim2Sim 仓库

- **本地路径**：`/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu`
- **协同方式**：
  - 本仓 `02-real2sim-pace/export_to_mjlab/` 产出校准后的执行器参数包 → 回灌给 `mjlab_pikachu` 重训；
  - `mjlab_pikachu` 导出 `policy.onnx` + `policy_meta.yaml` + MJCF 快照 → 导入本仓 `03-model-bridge/imported/`。
