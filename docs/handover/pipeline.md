# 阶段进度与硬件基线

[返回交接首页](../HANDOVER.md) · 阶段变动按日期写在下方，原始快照中的维护规则、进度与设备状态仅供追溯。现行规则见 [AGENTS.md](../../AGENTS.md)。

# Pikachu Sim2Real 项目交接与进度总控文档（HANDOVER）

> **文档定位**：本文件是 `pikachu_sim2real` 仓库的**实时状态单一真源（Living Handover Doc）**，供人类协作者与任意新接手的 AI Agent 在 1 分钟内掌握：整体 Pipeline 跑到哪一步、已做哪些测试与数据、踩过和修过哪些 Bug、以及下一步该做什么。
> **维护约定**（已在根目录 [`AGENTS.md`](../../AGENTS.md) 设为自动规则）：每次运行完测试、修复 Bug、推进阶段或用户主动要求记录时，均须同步更新本文档。

- **最后更新时间**：`2026-12-22 17:46 (+08:00)`
- **当前所处阶段**：**Stage 02 四肢 18/18 通过并已正式回灌。mjlab 无头壳与无尾末端配置完成双足和四足短训。四足跟踪改善。双足从 model_60 续训 3000 次并完成评估。该轮固定速度跟踪改善，连续起步仍失败。4090 零偏 E03 末轮已完成站走停，直行 10 秒仍右偏 12.15°，抽测中 model_3500 最直，无头壳 MassComDR E04 已按用户要求停止，带头壳、无尾末端的 E05 已完成 3000 次续训及录像。末轮能起停，右偏增至 10.25°。带头壳 E06 StepStart 完成 1000 次更新和三档起停复测，model_4999 达标后提前结束。双足 E06 已下载。E07–E09 均已训练、评估和回传。四足 2750 三档起步 51/60，双转四 1250、四转双 1999 在独立仿真中均通过 20/20。见 BUG-064、067。12:48:30 用户重新导出的 20 关节数据已冻结为 PACE V2 / Body01，R01 已撤销。R02 各任务仅从原始 V038 Pilot 独立开始，四组 R02 已回传。四足和双向切换三项通过独立复核，双足 R03 已回传。2999 起停改善，横移和转向仍待修复。R04 从原始 Stand-Hold 999 独立训练中。见 BUG-071 至 074。**
- **云端仓库**：<https://github.com/Yueyuanh/pikachu_sim2real.git>
- **上游训练仓**：`/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu`（已完成初版 23-DoF 模型训练与同仿真环境 Sim2Sim）
- **历史部署参考仓**：`/home/finnox/Pikachu/PikachuRobot/pikachu_deploy`（上一代 14-DoF 实机部署代码，含 `DSPowerProtocol.py` 与 `HiPNUC HI13` 驱动参考）

---

## 一、Pipeline 5 阶段总进度看板

| 阶段 | 目录 | 状态 | 已完成内容 | 当前阻塞 / 待办 | 下一步验收标准 |
| :--- | :--- | :---: | :--- | :--- | :--- |
| **Stage 01** | [`01-motors/`](../../01-motors/README.md) | 🟡 **进行中 (约 70%)** | 1. 整理 3 款达妙电机空载标定参数至 `configs/`<br>2. 收编并修复 `dm_control_python/DM_CAN.py` 5 处隐患<br>3. 新增共享纯 Python 双路 `USB2CANFD_D` 驱动 [`01-motors/dmcan_fd/`](../../01-motors/dmcan_fd/dmcan_bus.py)（ctypes 绑定 `libdmcan.so`，支持 ch0+ch1 同开、`send_can_batch` 批量发帧、硬件微秒时间戳与低延迟档位）<br>4. 重构 [`01-motors/test/`](../../01-motors/test/README.md) 与 [`01-motors/sysid_free/`](../../01-motors/sysid_free/README.md)（33/33 离线单测通过）<br>5. 同步更新 `configs/robot_topology.yaml` 与 `99-pikachu-usb.rules`（2 台 `USB2CANFD_D` 按序列号固定）<br>6. **首台 `USB2CANFD_D` 升级 V2 固件并实机跑通 3 颗异构电机（`0x11/0x12/0x33`）压测**：`1550.6 Hz`、`P99=0.71 ms`、`max=0.75 ms`（跑满经典 CAN 1 Mbps 物理带宽） | 1. 复测 `--wait-ms 1.0` 确认 1000 Hz 下 3 电机 100% 完整率，并实测 MIT 正弦与 `sysid_free` 空载辨识<br>2. 后续扩展至单路 5/10 颗与双路 20 颗压测<br>3. [DSPower 诊断与单颗改 ID](../../01-motors/dspower/README.md) 离线 5/5，udev 固定别名 ds_ttl 已核实，原装板 TTL 档实测 ID 1 读回 28/28（BUG-058 已关闭），用户确认 1 头 yaw、2 尾 pitch、3 尾 yaw；数字孪生已统一 23 关节状态、分组曲线与步进，保留并列专项面板，三个 ID 已同时回传，未标定可相对跟随，零点与偏置标定二选一，待实机核对方向、角度比例和下发<br>4. 全机 23 关节零点与正方向标定 | 双路 `USB2CANFD_D` 稳定带通全机 20 颗电机 + 3 颗德晟舵机 + HI13 IMU，完成 3 型号实机空载辨识并记录真实频率/延迟基线 |
| **Stage 02** | [`02-real2sim-pace/`](../../02-real2sim-pace/README.md) | 🟡 **四肢已回灌，完成训练对照** | 已复现四足零速残留姿态，V2.3 报告已试跑。 1. 整合 Codex `sysid/20261219-pace-migration` 核心迁移（CMA-ES 归一化搜索、v2 控制契约冻结 `Kp/Kd`、跨增益验证与防污染导出，关闭 `BUG-034`）<br>2. 在数字孪生新增 `TwinMode.PACE_REMOTE` 与伴生 HTTP/1.1 Keep-Alive 接口桥（`:8082` ↔ `:8083`），向 PACE 暴露 100% 同实机 `BaseRigInterface` 控制接口并实时 3D 联动<br>3. **建成独立端口可视化 PACE Web 平台（`:8088`，`02-real2sim-pace/launch_web.py`）**：零命令行纯按钮操作，一键切换「模式 1：数字孪生联调 (:8082)」↔「模式 2：实机硬件 (USB2CANFD)」，涵盖连接/标定同步、仿真真值注入、STL 预检、网页 7 项现场安全勾选、一键训练+跨增益采集、实时曲线、CMA-ES 拟合、独立验证门禁与安全导出<br>4. 重做大字版高清流程图（`05_twin_first_pace.png`、`08_pace_web_architecture.png`）与人类可读可视化手册 [`TWIN_FIRST_WORKFLOW.md`](../../02-real2sim-pace/docs/TWIN_FIRST_WORKFLOW.md)；全套 **33/33 PASS**（含 8082↔8088 端到端全 6 步验收，拟合 `RMSE=0.00215 rad` / `0.12°`）<br>5. 12-21 右臂 L3 已录两包，10:50:47 版训练 0.415°，独立验证合并 0.686°，4/4 通过<br>6. 修复 BUG-043，四肢基础与孪生扩大档独立于 PD 幅度，网页默认孪生扩大档 8/8 通过<br>7. BUG-047 两侧踝关节按拓扑配对，左腿 11:56:41 的结果完成跨增益验证，现有四肢 L3 均有通过的结果<br>8. 网页训练集和验证集不自动扫描 STL，保留步骤 2 手动检查及实机 CLI 扫描<br>9. L3 合并与 14:34:19 双臂 L4 均通过各自验收，双臂同包 RMSE 分别为 0.519° 和 0.530°，临时试导出均覆盖 18/18<br>10. 14:50 正式回灌 L3 四组。mjlab 新增 Biped/Crawl Pace-ShellOff 并完成短程续训对照<br>11. 双足将进度罚项从 -2 调至 -5，model_60 连续站走停完成一次固定测试，model_90 固定前进误差最低<br>12. 从 model_60 续训 3000 次，父权重与 13 份新权重均完成固定与连续回放。末轮固定前进 RMSE 0.0233 m/s，连续起步仍未通过<br>13. PACE 首批迁移进入主线，网页工作台和正式回灌产物继续维护在本开发分支<br>14. 双足末轮评估和父模型对照已录为 5 段 MP4，Viser 回放命令已验证<br>15. 在固定前进时复现持续偏航，完成航向反馈与 PACE 零偏分组对照（BUG-053）<br>16. 确认双足续训带有 18 关节编码器零偏；已交付零偏回放。后续 V038 训练在 PACE 实验分支下按 velocity 和 tracking 保存<br>17. 4090 独立零偏试训从原始 Pilot model_999 启动，2048 环境 × 3000 更新，已完成直线、起停对照和四段录像。model_3999 能起停，model_3500 直行右偏更小。训练随机化已核对：脚底切向摩擦 0.3–1.2、机身质心三轴各 ±5 mm，质量固定<br>18. 下一轮独立 MassComDR 任务已通过 GPU 检查，机身质量与惯量 ±5%、质心三轴各 ±5 mm，E04 已按用户要求取消，保留 5 份权重与日志，不再续跑<br>19. 带头版 E05 从原始 Pilot E08 model_999 续训 3000 次，恢复原始头部末端和转向，尾根 pitch 保留，尾末端仍移除。抽测的 7 份权重都能起停。model_1500 侧偏最小，model_2000 航向变化最小，model_3500 前进速度 RMSE 最小。原始 Pilot、两组 MassComDR 任务与权重分开保存<br>20. [V038 带头腿部模态与开环对照](../v038_modes/index.html) 完成 9 组刚体、72 组假设刚度、固定躯干左脚冲击和四段录像<br>21. 带头壳 E05 四权重 × 四种指令上升时间复现起步前冲。E06 从 E05 model_3999 开始练习起步，保留脚底摩擦、机身质量和质心随机化及 18 关节零偏 0。完成 1000 次更新，model_4999 在 +0.15 m/s 下脚前移 20 mm 需 0.44 s，峰速 0.235 m/s，末段漂移 1.80 mm。保留 model_4750 作为直行候选。E06 已同步到本地 velocity。E07–E09 各续训 1000 轮，已回传。建议仿真候选 2750、1250、1999。四足静止后仍有 9/60 未迈步，双向转换各 20/20 通过 2 秒保持。V2 新增头部 pitch、roll，两轴以外的 18 个关节未变化。E10–E13 只沿用任务设计，R02 及之后使用各自的原始 V038 Pilot 权重和优化器，训练时全零偏、机身质量及质心、支撑接触摩擦及关节摩擦随机化<br>22. **PACE Web 工作台（`02-real2sim-pace/launch_web.py`）已正式接入头部 2 颗达妙电机（`head_pitch` `0x51/0xE1`、`head_roll` `0x52/0xE2`）辨识全流程**：解除 `experiment_contract.py` / `run_excitation.py` / `workbench.py` 头部排除门禁（舵机仍保持排除），新增 `head_dm`（L3）与 `arms_head_10`（L4）分组、全机 20 颗达妙标定/合并导出总览，调整头部扫频幅值/频段（`head_pitch` 8° / `head_roll` 6° / `0.2~1.5 Hz`）并修复 1.5 s `gain_ramp_in` 同步衰减 `Kd` 导致 2 kg 头部下坠触发跟踪保护（BUG-065），全套契约与 8082↔8088 端到端测试 **24/24 PASS**（`head_dm` 拟合 RMSE `0.00198 rad / 0.11°`，跨增益验证 PASS）<br>23. 头部仿真 PD 已整定，pitch 24/1.8、roll 22/1.2。PACE 孪生已按模式取值，12:01 两组新包质检通过（BUG-066）<br>24. 12:11、12:17 头部实机两轮均完成 2/2。保留点头 25/1.70、侧倾 24/1.65，点头阶跃 ±4°（BUG-068）。下一步核对实际使用姿态下的点头静差及侧倾瞬态峰速<br>25. 12:24 头部实机 PACE L3 旧包 0.85× 拟合、0.61× 验证通过。<br>26. 工作台 L3/L4 默认 Kp 1.0×、20 s，可选 20–60 s，支持旧训练包及双包独立门禁。头部最高 1.5 Hz（BUG-069），待现场采集 1.0× 后用两份旧包验证。步骤 3 已分开显示本次计划与历史录包（BUG-070）<br>27. V2 R02 全部训练、评估、录像并回传。E11 四足 2750 采用修正后的四足指令，E12 双转四 1250、E13 四转双 1750 均通过独立复核 | BUG-075 待验收。双足 R04 后四足 R03 回姿续训，完成后回传。 E10 R03 的 2999 三档均能起停，10 秒直行右移 8.92 cm。9 组实验已按类型、V 版本、任务、R 版本归档，原生播放命令见各任务 README，已移除 play 副本。R04 直接从原始 Pilot 999 开始，待验收直行与起停，补测八向及原地转向，通过后做独立种子复核。排除 V2 的 R01。后续验证双足站立、下趴、四足起停、站起的连续切换，见 BUG-067。进一步评估起步足力、速度偏快和不同地面与扰动的稳定性。实测大小腿装配挠度和阻尼，核对 BUG-054/055 后再评估结构峰。零偏 E03 连续起步已在单个固定场景恢复，仍需复测直行偏航与侧移。原始 Pilot 在此装配起步后摔倒，旧含零偏任务的起步退化继续单独跟踪。后续需验证多个随机种子和扰动。V2 四足已完成两组种子验证。BUG-049 导出摘要待修，尾 pitch 舵机仍为位置环近似。现场确认实际起姿、进位与扫频路径无干涉。现场只读检查新版本状态与温度反馈，排查 BUG-045 肩部接入跟踪偏差。实机仍用原幅度，yaw 跨幅度效果待验证；头部 2 颗达妙实机 `head_dm` 采集前请确认头壳防撞净空与 `head_pitch/roll` 实机 PD 增益 | 实机四肢 L3 + 头部 `head_dm` 采集 + CMA-ES 拟合 + 跨增益盲测 `RMSE ≤ 0.035 rad` 验收通过 + 回灌 `configs/actuators/identified_pace.yaml` |
| **Stage 03** | [`03-model-bridge/`](../../03-model-bridge/README.md) | 🟢 **V2 四模型就绪 (17/17 PASS)** | 1. 完成 `import_bundle.py` 与独立 `verify_contract.py`（零 `mjlab/torch` 依赖）<br>2. 导出最新 V2 Body01 交付包 `imported/v038_pace_v2/`（**仅 4 个 PACE V2 门控模型**：biped R03 2999、crawl R02 2750、down R02 1250、up R02 1750；无 `models/extended/`；含独立 `scene.xml` `12.13978 kg`、`policy_meta.yaml`、2 段过渡 `.npz`）<br>3. `verify_contract.py` **17/17 PASS**（显式断言无非 PACE 扩展模型；20 颗达妙电机参数与 SSOT 一致） | 双足 R04/R05、四足 R03/R04 达标后重新导出刷新交付包 | 新版本候选继续保持契约脚本 0 报错 |
| **Stage 04** | [`04-sim2sim-onnx/`](../../04-sim2sim-onnx/README.md) | 🟢 **离线闭环验收通过** | 1. 上游 `mjlab_pikachu/src/mjlab/sim2sim_pace/` 在 `sim2sim_gate` 基础上增量接入 PACE V2 Body01 与 **仅 4 个 PACE V2 门控模型**（保留 `sim2sim_gate` 原始 8 模型编排与 UI 不变）<br>2. 本仓 `04-sim2sim-onnx/` 建成完全独立工程（`policy_core/` 纯 `numpy+onnxruntime` 零 `mjlab/torch` 依赖，供 Stage 05 复用；`mujoco_harness/` 原生 MuJoCo + Viser 玻璃侧栏）<br>3. **手柄输入与信号处理全部收敛至 Python 后端**（`policy_core.GamepadCommandBackend` 统一接入 Viser 与 native MuJoCo，无浏览器 `navigator.getGamepads`），网页右侧侧栏「手柄」SVG 仅做只读渲染<br>4. 端到端首步观测误差 ≤ `2.98e-8`、`SafetyPolicy(GatedController)` 目标误差 `8.94e-8`；6 阶段验收（双足走→下趴→四足走→停→起立→双足走）6/6 PASS，双方 Viser HTTP 200 | 浏览器人工核对右侧侧栏手柄 SVG 交互与实体手柄映射；后续同步更新双足/四足新版权重并补充扰动测试 | 上真机前用最新通过验收的权重完成无干扰 + 扰动验收与人工 GUI 确认 |
| **Stage 05** | [`05-real-deploy/`](../../05-real-deploy/README.md) | ⚪ 未开始 | 已完成安全检查表、6 态 FSM 设计与 `deploy_safety.yaml` 配置模板 | 依赖 Stage 01~04 全部通过；首版用 **Python** 跑通 | 吊装首测 → 轻触地站立 → 23-DoF 全身行走 + 黑匣子录包回流 |
| **横贯底座** | [`digital_twin/`](../../digital_twin/README.md) | 🟡 **整机慢速姿态待复测** | 1. 建成软硬件统一标准契约（`RobotStateSnapshot` / `TwinExperiment` 23-DoF）与实机映射参数表 [`real2twin_mapping.yaml`](../../digital_twin/configs/real2twin_mapping.yaml)（20 颗达妙电机方向已对齐：仅 `left_elbow=+1`，其余 19 颗 `-1`）<br>2. 1:1 复刻 `mjlab/sim2sim` 场景 + 贴地移位机/2 条竖直吊绳/后方双硬杆，支持 6 态热切换（`SYNC_MIRROR / IN_AIR / ON_GROUND / REPLAY / SIM_PD_TUNE / REAL_PD_TUNE`）<br>3. **精简升级安全 PD 控制器调试工作台（仿真 → 实机）**：修复整机抖动（`BUG-026`：`2 ms implicitfast` + 电机转子 `armature` + 非受控关节静默保持）；替换为 `mjswan` 风格鼠标左键直拖肢体任意处施力；全部 20/20 关节调完才解锁「整机归 0 位 / 整机直立姿态」；实机支持逐关节调试、串联上游保持、8 重实时护栏与仿真实时干涉拦截<br>4. **升级电机一键设零（`0xFE`）双模式**：支持「直接 0 位设零 (URDF 0°)」与「偏置零位设零 (卡机械限位如 `-45°`，自动写入映射表与 PACE 标定文件，仿真与控制下发自动叠加偏置)」；极简零 emoji 的 Apple Liquid Glass UI（5/5 + 8/8 全绿） | [23 关节页面](../../digital_twin/README.md) 离线验证头部 3 轴、尾部 2 轴显示与步进寻址，三颗已同时回传，待方向和零点验收。用户实测0位→站立失去支撑（BUG-036），已修复先失能的错误顺序：20电机保持使能，预检成功后原子替换连续轨迹；同键显式停止/失能，异键持续使能切换；肩部范围左[-85°,27°]/右[-27°,85°]；7/7定向离线通过，待现场支撑固定后重启复测；BUG-031/032/034继续跟踪 | 实机合闸零力矩下 Viser 1:1 同向+同零点镜像，逐关节完成安全 PD 调试并记录实机增益档案 |

**2026-12-24 18:20 更新**　Stage 05 BUG-085–095 已加入软件保护/明确门禁，58项定向测试通过；完整23轴检查发现被动舵机越界风险 BUG-097，原地平衡4.995s拦截。本轮实机配置演练未通过，暂停有源放行。固件断联、手柄链路、舵机标定与姿态约束待现场完成，随后重跑演练。详见[修复报告](../reviews/2026-12-24-stage05-fixes.md)。旧阶段和24s结果作为历史快照保留；17:32流程问题原误记BUG-085，已改为BUG-096。

**2026-12-24 17:32 更新**　Stage 05 常规工作台自动读取设备状态。L1 与 L2 可互换、分别或同时跳过。L3 现场验收和运行保护保留。见 BUG-096。

**2026-12-24 17:22 更新**　实机配置孪生复测通过。后退指令限制在 0.2 m/s 内，髋膝支撑前馈改变输出，现场先吊装复核。更快后退仍待解决。见 BUG-083 与[测试记录](test_matrix.md)。

**2026-12-24 17:00 更新**　交互仿真恢复前后行走，实机限位仿真后退与高速前进停车仍有拦截。先处理 BUG-083，再做这些动作的现场验证。

**2026-12-24 16:48 更新**　保留上表原始快照。Stage 05 已完成离线工作台、双足原始增益策略及数字孪生演练，常规路径逐级验收，管理员模式直达 L4。见[操作手册](../../05-real-deploy/README.md)及 BUG-080–082。下一步由现场人员验证设备、六向 IMU、方向和零位、实际失能反馈及独立急停。

**2026-12-24 17:30 审查更新**　Stage 05 当前配置的前进、限速后退和停车离线通过；发现使能阶段、急停执行链、传感器有效性等 8 项 P1，详见[报告](../reviews/2026-12-24-stage05-review.md)及 BUG-085–095。下一步先修复并定向复测，再由现场人员手动验收有源操作。

工程同步审查（2026-12-22 14:21）：本地改动按 DSPower/23 关节孪生、头部 PACE 与多包验证、20 电机 V2 参数、共振/模态报告分别提交；主线与开发分支已合并并推送 origin/main。3 个本地旧分支、2 个远端旧分支均已清理，全部提交保留在 main。Stage 01/02 与横贯底座的实机待办沿用上表；Stage 03–05 进度保持原记录。厂商 PDF 与原始示例目录仅留本地。

---

## 二、当前硬件与软件基线快照

- **构型与控制范围**：**23-DoF 全身统一由 ONNX 策略联合控制**，全部关节 **无外置减速比**（`external_gear_ratio = 1.0`）。
  - **20 颗达妙电机**：腿部 10（`0x11~0x15/0xA1~0xA5`、`0x21~0x25/0xB1~0xB5`）+ 手臂 8（`0x31~0x34/0xC1~0xC4`、`0x41~0x44/0xD1~0xD4`）+ 头部 2（`0x51~0x52/0xE1~0xE2`）。
    - `DM4310P` × 4（`hip_pitch`, `arm_pitch`）：10:1，MIT `12.5 / 30 / 10`
    - `DM4310` × 14（其余腿/臂/头关节）：10:1，MIT `12.5 / 30 / 10`
    - `DM3507` × 2（左右 `arm_yaw` `0x33/0xC3`, `0x43/0xD3`）：7:1，MIT **`12.566 / 50 / 5`** ⚠️
  - **3 颗舵机**：德晟 **DSPower** 串口总线智能舵机（协议 v4.01，`/dev/ds_ttl`，`115200`，支持 `SYNC WRITE 0x83`），已对齐 V038 MJCF 关节名 `head_yaw_joint`、`tail_pitch_joint`、`tail_yaw_joint`（用户指定 ID 1/2/3，已同时回传，零点或偏置标定待现场验收）。
  - **IMU**：**HiPNUC HI13**（`/dev/usb_imu`，`115200`）。
- **CAN 适配器现状（重要变更跟踪）**：
  - 已切换至 **2 台达妙双路 `USB2CANFD_D`**（`34b7:6632`，均已确认 V2 固件可用，共 4 路 CANFD，按序列号固定在 `99-pikachu-usb.rules` 与 `configs/robot_topology.yaml`）：
    - `can_lower`（Leg 下半身）：`SN=B0CA927B448C54187977A7A4D8AA1E98` → `/dev/dmcan_lower`（`ch0` 左腿 5 颗、`ch1` 右腿 5 颗）
    - `can_upper`（Arm+Head 上半身）：`SN=987313FA003F94271B301410CE4E9CE7` → `/dev/dmcan_upper`（`ch0` 左臂 4 颗、`ch1` 右臂 4 颗 + 头部 2 颗）
  - ⚠️ 系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 尚为旧版对调映射，需执行 `sudo cp 05-real-deploy/launch/99-pikachu-usb.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger` 刷新软链。

---
