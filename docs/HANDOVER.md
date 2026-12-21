# Pikachu Sim2Real 项目交接与进度总控文档（HANDOVER）

> **文档定位**：本文件是 `pikachu_sim2real` 仓库的**实时状态单一真源（Living Handover Doc）**，供人类协作者与任意新接手的 AI Agent 在 1 分钟内掌握：整体 Pipeline 跑到哪一步、已做哪些测试与数据、踩过和修过哪些 Bug、以及下一步该做什么。
> **维护约定**（已在根目录 [`AGENTS.md`](../AGENTS.md) 设为自动规则）：每次运行完测试、修复 Bug、推进阶段或用户主动要求记录时，均须同步更新本文档。

- **最后更新时间**：`2026-12-21 17:01 (+08:00)`
- **当前所处阶段**：**PACE 首批迁移进入主线，四肢 18 关节仿真采集闭环已完成。主线通过采集、回放、导出门禁和故障反馈等 7 项离线定向检查。后续网页采集与正式四肢回灌记录见开发分支 `sysid/20261219-pace-digital-twin`。**
- **云端仓库**：<https://github.com/Yueyuanh/pikachu_sim2real.git>
- **上游训练仓**：`/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu`（已完成初版 23-DoF 模型训练与同仿真环境 Sim2Sim）
- **历史部署参考仓**：`/home/finnox/Pikachu/PikachuRobot/pikachu_deploy`（上一代 14-DoF 实机部署代码，含 `DSPowerProtocol.py` 与 `HiPNUC HI13` 驱动参考）

---

## 一、Pipeline 5 阶段总进度看板

| 阶段 | 目录 | 状态 | 已完成内容 | 当前阻塞 / 待办 | 下一步验收标准 |
| :--- | :--- | :---: | :--- | :--- | :--- |
| **Stage 01** | [`01-motors/`](../01-motors/README.md) | 🟡 **进行中 (约 70%)** | 1. 整理 3 款达妙电机空载标定参数至 `configs/`<br>2. 收编并修复 `dm_control_python/DM_CAN.py` 5 处隐患<br>3. 新增共享纯 Python 双路 `USB2CANFD_D` 驱动 [`01-motors/dmcan_fd/`](../01-motors/dmcan_fd/dmcan_bus.py)（ctypes 绑定 `libdmcan.so`，支持 ch0+ch1 同开、`send_can_batch` 批量发帧、硬件微秒时间戳与低延迟档位）<br>4. 重构 [`01-motors/test/`](../01-motors/test/README.md) 与 [`01-motors/sysid_free/`](../01-motors/sysid_free/README.md)（33/33 离线单测通过）<br>5. 同步更新 `configs/robot_topology.yaml` 与 `99-pikachu-usb.rules`（2 台 `USB2CANFD_D` 按序列号固定）<br>6. **首台 `USB2CANFD_D` 升级 V2 固件并实机跑通 3 颗异构电机（`0x11/0x12/0x33`）压测**：`1550.6 Hz`、`P99=0.71 ms`、`max=0.75 ms`（跑满经典 CAN 1 Mbps 物理带宽） | 1. 复测 `--wait-ms 1.0` 确认 1000 Hz 下 3 电机 100% 完整率，并实测 MIT 正弦与 `sysid_free` 空载辨识<br>2. 后续扩展至单路 5/10 颗与双路 20 颗压测<br>3. 3 颗德晟舵机 MJCF 关节名与 ID 待补全<br>4. 全机 23 关节零点与正方向标定 | 双路 `USB2CANFD_D` 稳定带通全机 20 颗电机 + 3 颗德晟舵机 + HI13 IMU，完成 3 型号实机空载辨识并记录真实频率/延迟基线 |
| **Stage 02** | [`02-real2sim-pace/`](../02-real2sim-pace/README.md) | 🟡 **仿真采集闭环完成，实机待采集** | 既有标定/硬件/轨迹底座保留；首批迁移参考 PACE 0.1.2 的归一化 CMA-ES、编码器残差和命令延迟；新增 V038 MuJoCo 与真实 DMCanFDRig 共用接口，v2录包冻结增益/速度约定/工装与模型快照（BUG-034）；四肢18关节采集和12项契约保护检查通过；独立验证、来源隔离导出工具就绪；迁移合入前通过 7 项离线定向检查（含 BUG-043） | 默认 smoke 只检查采集与轨迹。主线的故障和温度反馈已通过模拟验证，待现场只读复测。正式四肢回灌结果见 PACE 开发分支 | L2单关节→L3单肢体实测、独立录包与跨增益验收，之后才正式拟合/回灌 |
| **Stage 03** | [`03-model-bridge/`](../03-model-bridge/README.md) | ⚪ 未开始 | 已定义 `policy.onnx + policy_meta.yaml + scene.xml` 交付契约 | 待从 `mjlab_pikachu` 导出初版 23-DoF ONNX 与 MJCF 快照，并编写 `verify_contract.py` | 契约脚本 0 报错锁定 23-DoF 关节映射与 IO 签名 |
| **Stage 04** | [`04-sim2sim-onnx/`](../04-sim2sim-onnx/README.md) | ⚪ 未开始 | 已确定部署同源 `policy_core` 架构（与真机 100% 共享） | 依赖 Stage 03 策略包与 Stage 02 辨识延迟/摩擦 | 原生 MuJoCo + ONNX Runtime 独立验收通过（**上真机前强制红线**） |
| **Stage 05** | [`05-real-deploy/`](../05-real-deploy/README.md) | ⚪ 未开始 | 已完成安全检查表、6 态 FSM 设计与 `deploy_safety.yaml` 配置模板 | 依赖 Stage 01~04 全部通过；首版用 **Python** 跑通 | 吊装首测 → 轻触地站立 → 23-DoF 全身行走 + 黑匣子录包回流 |
| **横贯底座** | [`digital_twin/`](../digital_twin/README.md) | 🟡 **PACE共用接口就绪；姿态待现场复测** | PD工作台与整机连续慢速姿态保留；新增 `core/pace_rig.py` 和 `pace.py collect/smoke/fit`；默认纯仿真、头部/舵机排除、ankle幅值≤10°、过渡≥6s/≤8°每秒；部分PD记录与首个停止事件归档修复（BUG-031/032）；原姿态/PD定向7/7通过 | PACE 迁移已进入主线。既有独立验收日志归档在 `digital_twin/logs/pace-migration-20261219/`，BUG-036 待现场固定支撑复测 | 用户确认仿真动作、可靠工装承重与现场停机条件，再人工选择实机采集 |

---

## 二、当前硬件与软件基线快照

- **构型与控制范围**：**23-DoF 全身统一由 ONNX 策略联合控制**，全部关节 **无外置减速比**（`external_gear_ratio = 1.0`）。
  - **20 颗达妙电机**：腿部 10（`0x11~0x15/0xA1~0xA5`、`0x21~0x25/0xB1~0xB5`）+ 手臂 8（`0x31~0x34/0xC1~0xC4`、`0x41~0x44/0xD1~0xD4`）+ 头部 2（`0x51~0x52/0xE1~0xE2`）。
    - `DM4310P` × 4（`hip_pitch`, `arm_pitch`）：10:1，MIT `12.5 / 30 / 10`
    - `DM4310` × 14（其余腿/臂/头关节）：10:1，MIT `12.5 / 30 / 10`
    - `DM3507` × 2（左右 `arm_yaw` `0x33/0xC3`, `0x43/0xD3`）：7:1，MIT **`12.566 / 50 / 5`** ⚠️
  - **3 颗舵机**：德晟 **DSPower** 串口总线智能舵机（协议 v4.01，`/dev/ds_ttl`，`115200`，支持 `SYNC WRITE 0x83`），已对齐 V038 MJCF 关节名 `head_yaw_joint`、`tail_pitch_joint`、`tail_yaw_joint`（实装舵机 ID 1/2/3 待现场核对）。
  - **IMU**：**HiPNUC HI13**（`/dev/usb_imu`，`115200`）。
- **CAN 适配器现状（重要变更跟踪）**：
  - 已切换至 **2 台达妙双路 `USB2CANFD_D`**（`34b7:6632`，均已确认 V2 固件可用，共 4 路 CANFD，按序列号固定在 `99-pikachu-usb.rules` 与 `configs/robot_topology.yaml`）：
    - `can_lower`（Leg 下半身）：`SN=B0CA927B448C54187977A7A4D8AA1E98` → `/dev/dmcan_lower`（`ch0` 左腿 5 颗、`ch1` 右腿 5 颗）
    - `can_upper`（Arm+Head 上半身）：`SN=987313FA003F94271B301410CE4E9CE7` → `/dev/dmcan_upper`（`ch0` 左臂 4 颗、`ch1` 右臂 4 颗 + 头部 2 颗）
  - ⚠️ 系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 尚为旧版对调映射，需执行 `sudo cp 05-real-deploy/launch/99-pikachu-usb.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger` 刷新软链。

---

## 三、当前测试整体情况汇总（Test Matrix）

详细原始压测数据另存于 [`01-motors/bench_id/bench_log.md`](../01-motors/bench_id/bench_log.md)。

| 日期 | 测试项 / 脚本 | 测试对象与环境 | 状态 | 实测结果摘要 | 备注 |
| :--- | :--- | :--- | :---: | :--- | :--- |
| 2026-12-21 | `python -m unittest` 定向验证 PACE 反馈、采集契约、回放、数据拒绝、导出保护、停止和姿态切换 | MuJoCo、虚拟 CAN、模拟驱动 | **7/7 PASS** | 非零故障与温度正确传给保护，MOS 和线圈过热各自触发停机保护 | 无实体设备，现场反馈待只读复核 |
| 2026-12-19 00:38 | `python3 digital_twin/pace.py smoke`；PACE契约12项、既有流水线8项、姿态/PD7项定向检查；图生成脚本 | 独立PACE工作区；V038 MuJoCo、Mock、虚拟控制器；无硬件 | ✅ **18/18仿真采集与QC；27项定向检查通过；默认未拟合** | 200Hz仿真时钟/5ms；四肢完整轨迹STL采样最小净空7.576mm（5504姿态，前期几何检查）；增益/时序、故障退出、首因归档、仿真导出隔离通过 | 当前无新实机辨识数据；此前仅模拟数据的优化器开发检查已停止扩展，未形成实机参数。实机频率、停机时间与正式拟合待现场。详见孪生优先手册与采集报告 |
| 2026-12-19 00:17 | 提交前定向复核：7 项姿态/PD 工作流；`node --check digital_twin/ui/liquid_glass.js`；`git diff --check` | MuJoCo、Mock、虚拟 CAN；无实体硬件 | ✅ **7/7 PASS（4.555s）；JS 与差异检查通过** | 保持使能切换、±74°肩部起步、同键停机及原有 PD 保护均通过 | 按功能提交现有代码，随后迁移 PACE；BUG-036 仍待现场复测 |
| 2026-12-19 00:06 | 用户反馈：0位切站立后失去支撑下坠；右 arm_roll +74° 起点被拦截。定向运行 `mjlab_pikachu/.venv/bin/python -m unittest digital_twin.tests.test_pose_transition digital_twin.tests.test_digital_twin.TestDigitalTwinOffline.test_pd_tuning_sim_and_real_safety_workflow -v` | 原现场现象由用户提供；本轮使用 Mock 与真实桥接类的虚拟 CAN 控制器验证，无实机连接 | ✅ **修复后 7/7 PASS（4.634s）；待现场复测** | 归零↔站立多次切换在过渡/到位状态均保持20使能，虚拟总线切换期0条失能/重使能，第一帧目标连续；当前姿态再次点击才失能（测试收到20×3条0xFD）；路径失败与原子目标更新失败保留旧轨迹、不重使能；±74°肩部起点验证通过 | 前轮5/5仅验末态，漏检了切换中间的失能。新增相应调用/帧断言（BUG-036）；配置中的镜像范围已含余量，PACE原安全框保留 |
| 2026-12-18 23:56 | 用户确认整机参数整定完成；`mjlab_pikachu/.venv/bin/python -m unittest digital_twin.tests.test_pose_transition digital_twin.tests.test_digital_twin.TestDigitalTwinOffline.test_pd_tuning_sim_and_real_safety_workflow -v` | 新增慢速轨迹/边界/Mock UI/虚拟 CAN 控制器 4 项 + 既有 PD 工作流 1 项；仅离线 | ✅ **5/5 PASS（3.071 s）** | 20 电机从反馈起步，实机接入保持 1.5 s 后五次平滑过渡，过渡至少 6 s、目标速度≤8°/s；覆盖全程限速、终点/20电机保持、暂停/停顿恢复小步推进、路径拒绝、急停与同模式重入取消、使能前先写当前角目标、调参档案/3舵机显示角保留 | 用户完成声明已落盘 real_tuned=20/20；未录入本轮新的实机指标，未连接实体 CAN 或使能实机，整机慢速姿态待现场手动启动复测。BUG-035 |
| 2026-12-18 23:27–23:33；23:39 离线分析 | 四批 `232744_leg_r`、`232909_leg_l`、`233041_arm_r`、`233200_arm_l` 的 CSV/JSON；`python3 /tmp/pikachu_pd_round2_analysis.py` | 已有四肢 Round-2 实机录包，含 ±10° ankle；本轮只读文件 | ✅ **18/18 完整录制、4 批均 aborted=false；待最终增益验收** | 59.66–59.71 Hz，最大 CSV 帧间隔 19.2 ms，MOS 28–35°C，记录故障码>=0x8 的样本为 0；脚踝峰速左 7.73 / 右 7.88 rad/s，去静差平台基准超调约 4.8% / 4.7%；arm_roll 正弦均值偏差左 -2.70° / 右 +2.49° | BUG-033 的 ±10° 缩幅完整录测闭环；已生成 Round-3 保守候选。详见 Bench Log 记录 #4，0.5 Hz / 60 Hz 调参记录先用于响应对照，正式 PACE 使用独立 Chirp 采集 |
| 2026-12-18 23:38 | Round-3 实际配置加载/默认表/控制计划与变更范围检查；`mjlab_pikachu/.venv/bin/python -m unittest digital_twin.tests.test_digital_twin.TestDigitalTwinOffline.test_pd_tuning_sim_and_real_safety_workflow -v` | 18 四肢关节实机增益候选，Mock 电机/IMU | ✅ **18 关节一致性与头部保留检查通过；定向 1/1 PASS（1.760 s）** | 四肢 Kp 小幅下调、Kd 小幅增加，脚踝收敛幅度稍大；YAML 与 SAFE_INITIAL_REAL_PD 一致；头部两档案与其他所有关节字段逐项保留 | 未运行全量测试、未连接实体硬件；Round-3 的实际改善待现场新录包验证 |
| 2026-12-18 23:25 | 脚踝配置加载与控制计划定向检查（内联 Python）；`mjlab_pikachu/.venv/bin/python -m unittest digital_twin.tests.test_digital_twin.TestDigitalTwinOffline.test_pd_tuning_sim_and_real_safety_workflow -v` | 左右 ankle 参数；SIM/REAL 指令生成与既有 Mock 安全工作流 | ✅ **双侧幅值检查通过；工作流 1/1 PASS** | Step/Sine 均从 ±15° 改为 ±10°；仿真与实机模式的正负阶跃、正弦极值均验证通过；左目标 [-5°,15°]、右目标 [-15°,5°]；PD 增益保持原值 | 用户反馈 ankle 本轮再次卡住；本轮无新实机运动或采集，待现场人工重启调试台并复测，BUG-033 |
| 2026-12-18 23:18 | `mjlab_pikachu/.venv/bin/python -m unittest digital_twin.tests.test_digital_twin.TestDigitalTwinOffline.test_pd_tuning_sim_and_real_safety_workflow -v`；`node --check digital_twin/ui/liquid_glass.js` | 接手复核；MuJoCo + Mock 电机/IMU，无实体设备访问 | ✅ **定向 1/1 PASS（1.641 s），JS 语法通过** | 覆盖仿真重力/稳定性、分型号增益、实机模式人工确认、急停、三线程并发与头部模拟自动录测；未运行全量测试 | 该用例通过 MockHardwareMirror 执行实机模式分支；真实 CAN 发送、硬件护栏触发与现场停机时间仍待独立验证 |
| 2026-12-18 23:13–23:14 | 只读复核已有 `20261218_231318_leg_r_real/batch_summary.{json,md}`、5 份 CSV 与 `20261218_231444_right_ankle_pitch_real.json` | 现场既有 Round-2 右腿数据；本轮仅解析文件 | 🟡 **4 关节完整录制 + 脚踝部分录制；批次 aborted=true** | 前四关节各 731 帧、约 12.23 s、59.7 Hz，RMSE 为 1.804/1.290/1.298/1.683°；脚踝 123 帧、2.043 s、峰速 6.601 rad/s、RMSE 5.159°；随后单次脚踝记录 552 帧、9.229 s、RMSE 13.158° | 汇总的 completed_joints=5 包含中止片段（BUG-031）；仅存通用急停原因（BUG-032），本轮未确定原始触发条件。详见 Bench Log 新增记录 |
| 2026-12-18 | `digital_twin/tests/test_digital_twin.py` (5项含 #9 自动整组录测) + `node --check liquid_glass.js` + zero-emoji | 新增四肢+头部 5 按钮一键自动 Step+Sine 录测引擎 `PDBatchRunner`（主循环锁保护、单关节序列切换自动 `0xFD` 失能、整组汇总归档） | ✅ **5/5 PASS + JS 零错 + 0 emoji** | 覆盖未勾选安全确认硬拦截、实机模式 `head` 2 关节全流程自动执行（`ramp -> +step/-step/+step -> sine -> hold`）、完成后自动失能并归档单文件夹（2 份关节 `.csv/.json` + `batch_summary.json` + `batch_summary.md`），无实体电机使能 | 实机/仿真 PD 模式均可用；支持运行时红色一键急停中止并保存已完成部分 |
| 2026-12-18 | 实机吊装 `REAL_PD_TUNE` 全四肢 18 关节双侧完整采集 (`digital_twin/logs/pd_runs/20261218_2239~2253*.csv`) | 实机双腿 10 (`0x11~0x25`) + 双臂 8 (`0x31~0x44`)，全部 Round-1 安全初始参数 Step + 0.5 Hz Sine | ✅ **18/18 全通，已写入 Round-2 精调参数** | 18 颗四肢关节全部零故障通过（MOS `28–34°C`，超调 `0–5%`）；双侧高度一致并精准识别出 `left/right_arm_pitch` 静摩擦偏高（`0.35 / 0.28 Nm`）、`left/right_arm_roll` 重力垂度（`-5.77° / +5.37°`）与 `left_elbow` 偏紧（`0.15 vs 0.10 Nm`）；已将 Round-2 精调增益写入 `pd_tuning_profile.yaml` 与 `pd_tuner.py`（头部保持 `10.0/1.40` 不动），待实机复测验收 | 数据路径：`digital_twin/logs/pd_runs/`（已 gitignore）；`digital_twin/tests` 5/5 PASS |
| 2026-12-18 | 实机吊装 `REAL_PD_TUNE` 首轮 11 关节 Step + 0.5 Hz Sine 采集 (`digital_twin/logs/pd_runs/20261218_2227*.csv`) | 实机左腿 5 (`0x11~0x15`) + 右臂 4 (`0x41~0x44`) + 头部 2 (`0x51~0x52`, 无 2 kg 头壳)，安全初始 PD 表 | ✅ **11/11 首测零故障安全通过** | 全部 11 关节 0 故障、0 抖动（稳态 `q_std≤0.01°`）、MOS `27–33°C`、峰值力矩 `0.10–1.39 N·m`、阶跃动态超调 `0.0–0.5%`；实测定位出共性优化空间：机械静摩擦 `0.05–0.24 N·m` + 行星减速阻尼使当前增益整体偏软且过阻尼（阶跃上升 `109–214 ms`、0.5 Hz 正弦滞后 `25°–41°`、右臂 `arm_roll` 重力垂度 `+5.51°`），已给出第 2 轮精调建议（`Kp` 提升 1.8–2.5×、`Kd` 保持适中） | 头部待装 2 kg 头壳后再精调；待用户确认后写入第 2 轮参数复测 |
| 2026-12-18 | `digital_twin/tests/test_digital_twin.py` (5项) + `node --check liquid_glass.js` + zero-emoji | 校验单关节专属色曲线、PD 单关节独占绘图、仿真↔实机 1:1 统一流程及顶部状态可见动态切换按钮（连接/断开、同步/暂停同步、实机使能/失能） | ✅ **5/5 PASS + JS 零错 + 0 emoji** | 20 颗达妙电机拥有 20 种固定专属色并在左侧表与曲线一致显示；切换 PD 调试关节时仅显示当前 1 颗关节曲线；顶部按钮颜色与文案随连接/同步/暂停实时动态切换（蓝/绿/青/橙）；仿真切实机自动回 `hold` 待机并无损继承安全测试幅值 | 全程离线无实体电机使能 |
| 2026-12-18 | `digital_twin/tests/test_digital_twin.py` (5项) + `02-real2sim-pace/tests` (8项) + `node --check liquid_glass.js` + zero-emoji | 回归校验 5 项修复：`SIM_PD_TUNE` 阶跃零抖动（`BUG-026`）、20/20 整机姿态门禁、`mjswan` 鼠标直拖施力线缆、极简 PD 面板及「直接 0 位 / 偏置零位 (`-45°`)」设零持久化 | ✅ **13/13 PASS + JS 零错 + 0 emoji** | `SIM_PD_TUNE` 阶跃响应中非受控关节漂移 `< 0.05°`（完全消除整机抖动）；`<20/20` 整机姿态被硬拦截、`20/20` 后解锁；`left_knee` 鼠标直拖产生 `>1 N` 力箭头、松开归零；`0x11` 卡 `-45°` 设偏置零位后电机原始角 `0°`、机器人读数 `-45°`、指令 `0°` 自动叠加偏置并同步落盘两份 YAML | 全程离线无实体电机使能 |
| 2026-12-18 | `digital_twin/tests/test_digital_twin.py` (5项) + `node --check liquid_glass.js` | 全新增 `SIM_PD_TUNE`（MuJoCo 悬空 PD + 3D 鼠标拖拽外力干扰 + 虚线设定/实线实测曲线）与 `REAL_PD_TUNE`（分型号限幅 + 串联上游保持 + 8 重护栏 + 仿真实时干涉拦截） | ✅ **5/5 PASS + JS 零错 + 0 emoji** | 校验 `DM4310P(Kp≤25)` vs `DM3507(Kp≤10)` 独立上限、安全限位内缩 `3°` 硬钳位、禁用四足姿态、`left_knee` 3 节串联上游自动保持、鼠标拖拽力向量生成与复位、记录范围落盘 `pd_tuning_profile.yaml`、未勾选确认硬拦截、越界干涉即时拦截及急停一键失能全通过 | 全程离线无实体电机使能 |
| 2026-12-18 | `test_00_scan_robot.py --readonly` + `test_offline_dmcan_fd.py` (6项) + `test_pace_pipeline.py` (8项) | 实机双台 `USB2CANFD_D` (`B0CA..` lower ch0/1 + `9873..` upper ch0/1，均 V2 固件) 只读 4 路开启校验 + 全离线 14 项单测 | ✅ **适配器 4 路全开 / 14/14 离线 PASS** | 两台双路适配器 4 个通道全部成功打开；检出系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 序列号与现接线对调；当时整机尚未上电（0/20 回包），待用户合闸上电后实跑 `test_00_scan_robot.py` | 全程纯只读不使能；已同步更新 `robot_topology.yaml` 逐关节 `channel: 0/1` 与 `99-pikachu-usb.rules` |
| 2026-12-18 | `02-real2sim-pace/tests/test_pace_pipeline.py` (8项) + `01-motors/test/test_offline_dmcan_fd.py` (6项) + `run_excitation.py --stage L0_offline --group legs_10 --mock-sim` | 纯离线 `MockOfflineRig` (10 关节含反向+限位偏置+编码器零偏) + `mjlab.sysid.cli.validate_trajectory_data` 跨仓校验 | ✅ **14/14 PASS** | 双限位自动标定精确找回反装方向与零偏（URDF 0° 复核误差 `<=0.03°`）；标定门禁/L2单关节约束/8重护栏/`BUG-017` ID 叠加全覆盖；L4/L0 模拟采集 200 Hz 重采样产物 `chirp_data.pt` 通过上游 `mjlab.sysid` 严格校验，验收与 YAML/JSON 导出闭环全通 | 无实体电机使能；同时验证更新 `robot_topology.yaml` 对 Stage 01 零回归 |
| 2026-12-18 | `test_04_rate_benchmark.py --motor all --channel 0 --cycles 500` | 实机 `USB2CANFD_D` (V2 固件, `ch0`, 经典 CAN 1 Mbps) + 3 颗异构电机 (`0x11/0x12/0x33`) | ✅ **PASS** | 发帧 **1550.6 Hz**，`mean=0.61 ms`、`P95=0.67 ms`、`P99=0.71 ms`、`max=0.75 ms`；收帧 `443/442/442` (~88.5%，即 `1372 Hz` 跑满经典 CAN 1 Mbps 物理线速上限)；MOS 27–30 °C | 抖动较老串口 (`max 3.93 ms`) 降 5 倍+；`--wait-ms 0.9~1.0` 可 100% 收帧，详记入 `bench_log.md` |
| 2026-12-18 | `test_01_read_status.py --motor all --channel 0` & `dm-motor-sdk/build/transport_check --backend dmcan --sn B0CA927B448C54187977A7A4D8AA1E98 --channel-mask 0x1` | 实机 `USB2CANFD_D` (`34b7:6632`, `SN=B0CA927B448C54187977A7A4D8AA1E98`) | 🟡 权限已通，**固件版本不匹配 (`BUG-021`)** | USB 权限与设备打开成功，但实测模块出厂为老版 **V1 固件（`app v1.0.0.3`）**，不兼容 `libdmcan v2.1.0`（报 `tx credit sync failed` / `enable_channel dmcan=5`） | 需先用达妙上位机将 `USB2CANFD_D` 升级至 V2.0.0+ 固件；驱动已新增 V1 固件明确报错提示 |
| 2026-12-18 | `test_offline_dmcan_fd.py` (6项) + `sysid_free/tests/{test_web,test_workflow}.py` (27项) + `test_01_read_status.py --list-devices` | 双路 `USB2CANFD_D` (`34b7:6632`) 离线模拟双通道 + 真实设备枚举 | ✅ **33/33 PASS** | `libdmcan.so` 加载与只读枚举成功识别 `USB2CANFD_D`（2通道，提示 `/dev/bus/usb/001/016` 待装 udev 权限）；双通道 `ch0+ch1` 路由、批量发送、`dmcan://0/ch0` & `ch1` 端到端扫描/检查/采集/失能确认全通过 | 无物理电机使能；装好 `99-pikachu-usb.rules` 后即可实机首测 |
| 2026-12-17 | `sysid_free` 实机 `0x11/0xA1 (DM4310P)` `S_probe` 首采 (`runs/web/20261217-205745-11-43d211/S_probe_r01_20272af6`) | 实机 `DM4310P` @ `/dev/ttyACM0`, 500 Hz | 🟡 通信/使能/失能全通，原激励过小未转动 | 实测 **481.4 Hz**、**2812/2812 (100.0% 零丢包)**、P99 `2.56 ms`、失能确认通过；因旧 `bench.yaml` `kp=1.0, amp=0.02 rad` 仅产生 `0.027 N·m` 低于 10:1 行星减速静摩擦（`BUG-020`），已调升激励参数并支持前端直调 `摆幅/Kp/Kd`，待复测 | 通信链路与 `BUG-017` 实机验证闭环 |
| 2026-12-17 | `.venv/bin/python run.py inspect --motor <11/12/33> --port /dev/ttyACM0 --out runs/diagnostic-…`，网页「连接电机」另读 11/A1 | 实机 11/A1、12/A2、33/C3，普通 USB2CAN | 🟡 通信通过，运动锁定 | 各 12 条寄存器 + 1 条状态，均收到 13 条回复，MIT、编号与量程通过。状态首字节分别 0x11/12/33，TIMEOUT 均为 0，驱动/线圈温度 27/25、27/24、30/24 °C | 仅 0x33 读寄存器和 0xCC 查状态，失能与编号位重叠待核实。未使能、清故障或写入 |
| 2026-12-17 | `.venv/bin/python -m unittest discover -s tests -p test_web.py -k unverified -k readonly -k monitor_only -k no_reply -v`，浏览器实点 | 模拟状态 0、1、3、0xA 与无回包，现场 11/A1 | ✅ 4 项通过 | 非零状态可查看快照，阻止监测和运动。2494 × 1321 可用窗口下检查页宽 2295 px，无横向溢出。连接及返回保留选项通过 | 仅定向测试 |
| 2026-12-17 | `OPENBLAS_NUM_THREADS=1 .venv/bin/python run.py fit runs/demo-dm4310-v2/dataset --backend cuda --out runs/web/20261217-193037-12-4060ab/result-interactive` 对照改动前 CPU | DM4310 模拟 500 Hz B/P1/V，RTX 4060 Laptop | ✅ 13/13 | 0–12 ms 均找回 3 ms，V 位置 RMSE 1.03175e-5 rad，GPU 搜索 0.632 s，含报告 15.01 s，原版 729.10 s | 同一份数据整体约 48.6 倍，含复用回放，见 bench_log |
| 2026-12-17 | `.venv/bin/python -m unittest discover -s tests -p test_gpu_fit.py -v` 与 `-p test_workflow.py -k report_ -k chirp_known -v`，浏览器和重复启动 web.py | 三型号模拟，额外 B/L 扫频 500 Hz | ✅ 3 + 3 项通过 | 0/3/12 ms 残差与 MuJoCo 差小于 1e-10。四条含扫频 32.90 s，13 个有效窗口。进度刷新、缩放、锁定读数、图例及端口提示通过 | 无真机运动，未跑全仓测试 |
| 2026-12-17 | `sysid_free/.venv/bin/python web.py`、浏览器与 `Bench.action` 离线演练 | 12/A2 模拟首轮 9 条，33/C3 模拟探测和 D1/L 急停 | ✅ 软件通过 | 1000 Hz 首轮含 D1，V 反馈约 999.99 Hz，P99 1.070 ms，计数比 100%。另用 500 Hz 合成 B、P1、V 在 2/3/4 ms 中找回 3 ms，V RMSE 1.02031e-5 rad | 0–12 ms 长任务本轮退出 143，缩小候选后导出并打开 HTML，未改变正式搜索范围 |
| 2026-12-17 | 本目录 `.venv/bin/python -m unittest discover -s tests -p test_web.py -v` 与 `-p test_workflow.py -k probe -k missing_disable -k timeout_zero -k quality_rejects` | 模拟串口与候选矩阵 | ✅ 12 + 5 项通过 | 51/51/59 条与 manifest 一致，覆盖心跳、拒绝跳步、读数不符、只读监测、跨进程停止、3 次失能及回包缺失 | 未跑全仓测试，待现场复测 |
| 2026-12-17 | 网页枚举与已有只读日志 `191526-11-1e6b04/inspect-30fb32` | 普通 USB2CAN `/dev/ttyACM0`，11/A1 | 🟡 现场待查 | 识别到 2e88:4603。一条 CTRL_MODE 读请求，日志无 RX，未取得寄存器值 | 无运动指令，参考 BUG-013 |
| 2026-12-17 | `run.py demo --motor 12 --out .../runs/demo-dm4310-v2`，导出修复后复用已保存参数重建图表 | DM4310 完整双向 B/P1/V **合成数据**，500 Hz、独立 TX/RX 时间戳、小噪声 | ✅ **PASS** | 找回 `J=0.00278700765 kg·m²`、`b=0.02773223490 N·m·s/rad`、`delay=3 ms`；V 位置 RMSE `1.03175e-5 rad`，归一化 `0.00647%`；HTML/PNG/CSV 已生成 | 原始合成答案 `J=0.0027871718,b=0.02773136,delay=3 ms`；修复 CSV 列名 `BUG-009`，无实机动作 |
| 2026-12-17 | `sysid_free/.venv/bin/python -m unittest discover -s 01-motors/sysid_free/tests -v`；`Damiao_SysID_kit/identify.py --self-test` | 纯离线模拟串口 + 三型号单轴 MuJoCo，未打开物理串口 | ✅ **PASS** | 10 项定向检查通过；三型号合成参数恢复均找回 3 ms 延迟（DM4310 `J=0.0027871718,b=0.0277313618`；DM4310P `J=0.0026287568,b=0.0203071221`；DM3507 `J=0.0003715785,b=0.0020894754`） | 覆盖逐帧记录、编码一致、保护拦截、故障/缺失失能确认、Chirp 相位窗口；无全量测试 |
| 2026-12-17 | 离线模拟串口单元测试 | `DM_CAN.py` + 4 个测试脚本 CLI | ✅ **PASS** | 限幅防回绕、双总线缓冲隔离、拆帧重组、`DM4310P/DM4310/DM3507` 缩放、`ERR`/温度解析、多电机交错收包回归全通过 | 无硬件依赖，可随时复跑 |
| 2026-12-17 | `test_03_mit_sine.py --motor 12` | `0x12/0xA2 (DM4310)` @ `/dev/ttyACM0` | ✅ **PASS** | **99.0 Hz** (990 步)，`RMSE = 0.0238 rad`，`Max\|err\| = 0.0326 rad`，`MOS = 27°C` | 单颗跟踪非常平滑 |
| 2026-12-17 | `test_03_mit_sine.py --motor both` | `0x11/0xA1` + `0x12/0xA2` @ `/dev/ttyACM0` | 🟡 **已修复，待实机复测** | 首次运行触发 `BUG-005`（`0x11` 初始反馈被丢弃）；已在 `330c1c3` 双重修复并通过模拟串口验证 | 待用户复跑实机确认 |
| 2026-12-17 | `test_04_rate_benchmark.py --motor both --cycles 500` | 2 颗电机，`batch` 模式，`refresh`（不使能） | ✅ **PASS** | **1202.7 Hz**，`mean=0.81 ms`, `P95=0.89 ms`, `P99=1.10 ms`, `max=3.93 ms`；两颗收帧率 **500/500 (100.0%)** | 扣除 `wait_ms=0.5ms` 后纯收发仅 ~0.31 ms |
| 2026-12-17 | `test_04_rate_benchmark.py --motor both --mit-zero --cycles 500` | 2 颗电机，`batch` 模式，`MIT 零力`（使能） | ✅ **PASS** | **1201.5 Hz**，`mean=0.81 ms`, `P95=0.95 ms`, `P99=1.45 ms`, `max=2.72 ms`；两颗收帧率 **500/500 (100.0%)** | 零丢包，极低抖动 |
| 2026-12-17 | 3 电机异构模拟串口与表格输出回归测试 | `0x11 DM4310P` + `0x12 DM4310` + `0x33 DM3507` | ✅ **PASS** | 验证 `DM3507` 独立量程 (`12.566/50/5`) 解码、自动柔和增益 (`kp=4.0, kd=0.3`)、中英文等宽分栏表格渲染及 4 脚本 `{11,12,33,both,all}` CLI | 离线验证通过，待实机复测 |
| 2026-12-17 | `mjlab_pikachu` 全身随机运动蒙特卡洛 STL 扫描（2,400 组）& `render_rom.py` 3D 残影渲染 | V038 23-DoF 全身随机姿态（XML 1200 组 / Safe Box 600 组 / Chirp Box 600 组） | ✅ **PASS** | XML 满限位碰撞率 **`82.7%`**（头号：`Arm<->Head` `68.6%`）；1D Safe Box **`9.5%`**；推荐 **Chirp Box `0.0%`（0/600 碰撞，0/600 预警，最极限净空 `7.11 mm`）** | 报告与 4 张 3D 残影/热点图已归档至 [`docs/v038_rom_and_interference.md`](v038_rom_and_interference.md) |
| 2026-12-17 | `mjlab_pikachu` `pytest tests/test_sysid_v038.py` & `python -m mjlab.sysid check-safety` | 固定基座 V038 23-DoF + 234 对真实凹面 STL 净空扫描 @ RTX 4060 | ✅ **PASS** | **6/6 全通过（9.8 s）**：全机 23 关节同时无干涉扫频 6 s **最小 STL 净空 `7.50 mm`**（`base_link<->left_arm_roll_link`）；头部 2D 安全框 `pitch [-35°,+10°] / roll [-10°,+12°]` 彻底解决穿模 | 提交 `8194305`；报告与 7 张图已归档至 `src/mjlab/sysid/report/`；`ruff`/`pyright`/`ty` 全零报错 |
| 2026-12-17 | `python -m mjlab.pace verify --group legs_10` | V038 固定基座双腿 10 关节，128 并行环境 × 45 轮，200 Hz，4 s Chirp @ RTX 4060 | ✅ **PASS** | 耗时 `2m56s`（~2.6 s/轮），`max_contacts=0`，`joint_rms` 由 `0.0301 rad` 降至 **`0.0060 rad` (0.35°)**，跨增益（`kp×0.7, kd×1.2`）验证 **`RMSE = 0.00454 rad` (0.26°)** | 45 轮为快速闭环验证；正式辨识建议 100–200 轮并适当提高扫频上限以彻底解耦 5 ms 级延迟与阻尼 |
| 待执行 | 3 电机实机 MIT 跟踪与压测 (`--motor 33` / `--motor all`) | `0x11/0xA1` + `0x12/0xA2` + `0x33/0xC3` @ `/dev/ttyACM0` | ⚪ 待测 | — | 同步验证 `BUG-005` 闭环与 3 颗异构电机共存 |
| 待执行 | 新双路 CAN 模块 5 颗 / 10 颗压测 | 待新模块到货后测腿部左 5 / 右 5 | ⚪ 待测 | — | 到货后先确认 `lsusb` / 接口类型 |

---

## 四、Bug 与工程隐患台账（Bug Tracker）

| ID | 发现日期 | 模块 | 现象 / 问题描述 | 根因分析 | 修复方案与提交 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- | :--- | :---: |
| **BUG-043** | 2026-12-21 | PACE 的 DMCanFDRig 反馈 | 故障码与温度被默认填零 | 读取的字段名与 Motor 驱动不同 | 改读 getError、getTempMos、getTempRotor。虚拟故障与两种过温事件均触发保护 | 已修复，待实机复测 |
| **BUG-039** | 2026-12-19 | PACE评估与导出 | 缺少明确独立验证仍可导出，模拟结果可被标记IDENTIFIED | 评估可默认缺失分数为0，导出缺来源/跨增益门禁 | 拒绝缺失/非有限/无效参数；要求跨增益独立验证；模拟或未知来源只能写演练目录且标SIMULATED，禁止覆盖实机全局产物 | 已修复，离线验证通过 |
| **BUG-038** | 2026-12-19 | PACE采集预检、慢速接入与SafetyGuard | 进入阶段跳过速度/力矩/跟踪保护，NaN可漏检；余弦轨迹离散步数可略超限速 | active_names空集绕过所有运动护栏，有限数值门禁与时间离散边界不足 | 进入阶段继续检查速度/力矩/跟踪/NaN，预检先查温度/错误/量程/TIMEOUT与新反馈；当前角预写+1.5s增益接入；余弦用ceil间隔+终点，定向验证≤8°/s | 已修复，待实机复测 |
| **BUG-037** | 2026-12-19 | DMCanFDRig启停 | 顺序等待每颗电机20ms导致多电机启停拖长；失能发送异常被吞 | 复用单电机SDK等待逻辑并except-pass | 对全组先发送无逐颗等待的0xFC/0xFD，三轮失能逐颗继续尝试并保留发送/回读异常；一个控制器失败仍覆盖其他电机的虚拟测试通过，现场停机时间待测 | 已修复，待实机复测 |
| **BUG-036** | 2026-12-19 | `digital_twin/ui/viser_app.py:action_pd_apply_preset` 与控制目标更新接口 | 用户实机从0位点站立后机器人失去支撑下坠；姿态按钮缺少同键停止/失能状态 | 前轮实现对新姿态无条件调用 _leave_whole_pose，发送全机0xFD后才预检、重新使能；前轮测试只检查最终20使能，遗漏中间失能帧；原起点限位拒绝自然下垂的右肩+74° | 改为候选轨迹先预检、成功后发布；20电机已使能时只原子更新同一组目标，全程不失能/不重使能；切换首帧沿用原指令保留支撑力矩。拒绝时保留旧轨迹；同姿态再点才显式停止失能，另一按钮保持使能切换。镜像肩部范围按用户确认统一到起点/下发/保护。7/7定向离线通过，00:17 提交前复核仍通过 | 已修复，待实机复测 |
| **BUG-035** | 2026-12-18 | `digital_twin/core/{pd_tuner,hardware_bridge,mjlab_backend}.py`、`ui/viser_app.py` | 原整机预设仅覆盖档案目标，实际控制计划仍可能只有单关节/上游关节；已使能时目标直接跳变，缺少整机缓慢进入流程；顶部预设可直接重置仿真 | 缺少独立全机姿态控制状态、从反馈出发的轨迹与完整路径预检；CAN 使能前可能保留旧 MIT 目标，轮询还可能拿到切换前的命令快照 | 独立 20 电机五次平滑轨迹（≥6s、≤8°/s，实机先1.5s接入保持），跨度自适应延时；原参数档案保留；全路径 FK 预检与持续硬件保护；两个入口统一路由，急停/失能/模式切换/单关节调参取消；使能前写当前角 MIT，轮询在总线锁内读取最新命令；5/5 定向离线通过 | 已修复，待实机复测 |
| **BUG-034** | 2026-12-18 | PACE采集、转换与拟合接口 | 真实实验增益与速度目标丢失，拟合可能使用训练常量 | raw增益未进入标准数据，上游拟合环境按训练常量构建 | v2数据保存逐关节Kp/Kd、零速度目标、关节顺序、工装、模型快照；本地回放严格读取录包，硬件与孪生统一先读后写时序；契约定向检查通过，当前只完成仿真采集 | 已修复，待实机复测 |
| **BUG-033** | 2026-12-18 | 实机 ankle PD 测试 / `digital_twin/configs/pd_tuning_profile.yaml` | 用户反馈 ankle 再次卡住，要求缩小阶跃与正弦幅值 | 原 ±15° 反向阶跃目标跳变为 30°；旧批次原始急停原因仍未留存（BUG-032） | 已缩至双侧 ±10°、反向跳变 20°；最新 232744 右腿 / 232909 左腿批次中，双脚踝均录满约 12.23 s、731 帧，批次 aborted=false，故障码>=0x8 样本为 0。本轮脚踝较快，另将 Round-3 增益候选改为 7.5/0.32 等待用户复测 | 已关闭（±10° 缩幅录测通过） |
| **BUG-031** | 2026-12-18 | PDBatchRunner / UI批次归档 | 急停部分片段被计入完整完成数 | len(results)混算完整与部分记录 | 新增completed/partial状态、分开统计；完整记录不足时整批标为中止；定向检查覆盖4完整+1部分→4/5，原日志保留 | 已修复，待实机复测 |
| **BUG-032** | 2026-12-18 | UI批次停止与首因记录 | 归档仅有通用急停文案，最初保护原因丢失 | 固定文案且后续失能可覆盖上下文 | 先保存backend/hardware原始原因、关节、阶段与单调时钟，再执行失能；原始原因路由与归档定向通过；旧数据首因仍未知 | 已修复，待实机复测 |
| **BUG-001** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 超量程 MIT 指令会发生 `uint16` 整型回绕，可能导致电机反向猛甩 | 上游原版 `LIMIT_MIN_MAX(x, min, max)` 未 `return x`，在 Python 中对不可变 `float` 无效 | 改为返回限幅值并在 `float_to_uint` 中接回（`330c1c3`） | ✅ 已关闭 |
| **BUG-002** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 无法注册或正确编解码 `DM3507`（左右 `arm_yaw`）与 `DM4310P` | 上游 `DM_Motor_Type` 与 `Limit_Param` 缺失两款型号（`DM3507` 量程为 `12.566/50/5`） | 枚举末尾追加 `DM4310P=12` 与 `DM3507=13` 及对应量程（`330c1c3`） | ✅ 已关闭 |
| **BUG-003** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 双总线多线程并发控制时，发送帧内容会被另一线程覆写串台 | 原版 `send_data_frame` 定义为类属性而非实例属性，所有 `MotorControl` 共享同一 numpy 数组 | 改为每实例独立 `.copy()` 并加 `threading.Lock()`（`330c1c3`） | ✅ 已关闭 |
| **BUG-004** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 无法监控电机报错与过温；`MasterID/SlaveID` 混查有碰撞风险；`recv_set_param_data` 丢弃半帧 | 原版只解析 `q/dq/tau`，忽略 `data[0]` 高 4 位 `ERR` 和 `data[6..7]` 温度；`motors_map` 混存收发 ID | 拆分 `tx_motors_map / rx_motors_map`，补全 `ERR / T_mos / T_rotor / age_ms` 与 `data_save` 拼接（`330c1c3`） | ✅ 已关闭 |
| **BUG-005** | 2026-12-17 | `DM_CAN.py` & `01-motors/test/test_03_mit_sine.py` | 单颗 `--motor 11/12` 正常，但 `--motor both` 报 `0x11 未收到初始位置反馈` | 循环内 `refresh(m11)` 后紧跟 `switchControlMode(m12)`，其 `recv_set_param_data()` 读空串口缓冲却静默丢弃了 `m11` 的状态反馈帧 | 双重修复：① `recv_set_param_data()` 将非参数帧转交 `__process_packet()`；② 测试脚本分离“全部切模式 → 全部刷新 → 全部使能”阶段（`330c1c3`） | 🟡 已修复，待实机复测 |
| **BUG-006** | 2026-12-17 | 硬件选型 / 传输层 | `01-motors/dm-motor-sdk` 无法驱动普通 USB2CAN；且厂家确认单路普通 USB2CAN 无法同时带 10 颗电机 | `dm-motor-sdk` 仅支持 `USB2CANFD V2 / SocketCAN`；普通单路模块带载 10 颗能力不足 | 已到货并切换为达妙双路 **`USB2CANFD_D` (`34b7:6632`)**；新增 `01-motors/dmcan_fd/` 共享 Python 驱动并重构 `test/` 与 `sysid_free/`，更新 `robot_topology.yaml` 与 `99-pikachu-usb.rules` | 🟡 已重构，待装 udev 实机复测 |
| **BUG-007** | 2026-12-17 | `mjlab_pikachu` `src/mjlab/pace/` | 固定基座 V038 仿真初跑报 `nefc overflow` 与 `Warp CUDA error 700` | `pikachu_v038_train.xml` 所有 STL 碰撞体默认 `contype=1/conaffinity=1`，去掉 `freejoint` 后相邻共原点连杆网格产生大量虚假接触导致 `njmax` 溢出 | `get_fixed_base_v038_spec(disable_collisions=True)` 在悬空 PACE 模式下清零碰撞掩码并剥离 `keyframe`，验证 `max_contacts=0` 后彻底消除 | ✅ 已关闭 |
| **BUG-008** | 2026-12-17 | `sysid_free/Damiao_SysID_kit/plan.py` | 参考 `bench.yaml` 独立保存 ID、MIT 量程、减速比和惯量/阻尼先验，后续与全局配置修改可能脱节 | 原参考包直接从截图快照读取硬件参数 | 保留截图快照，运行时从 `robot_topology.yaml` / `nominal_actuators.yaml` 刷新相应字段；新增采集器也读取同一真源；三型号编码与拟合自测通过 | ✅ 已关闭 |
| **BUG-009** | 2026-12-17 | `sysid_free/report.py` | 完整拟合完成后，CSV 导出报 `dict contains fields not in fieldnames: q_nrmse_actual_pp` | 拟合结果新增实际指令峰峰值误差列，CSV 列名只取第一条先验记录，列集合不一致 | 改为按所有记录的字段并集导出，新增导出定向检查；10/10 检查通过，已保存参数无需重算即可生成完整报告 | ✅ 已关闭 |
| **BUG-010** | 2026-12-17 | `mjlab_pikachu` `src/mjlab/sysid/` | Viser 全机 23 关节悬空扫频时，头部与躯干/肩部发生明显穿模干涉 | 初版按 XML 理论限位 `±45°` 对称扫频 `±25.8°`，未考虑真实 CAD 壳体约束（`head_pitch > +15°` 顶身体、`head_roll < -11° / > +15°` 撞颈肩、`arm_roll` 上抬撞头） | 引入 `STLInterferenceChecker` 扫描 234 对真实凹面 STL 净空，固化 23 关节安全范围与外展悬空中性态，验证 23 关节同时扫频最小净空 `7.50 mm`（`8194305`） | ✅ 已关闭 |
| **BUG-011** | 2026-12-17 | `sysid_free/web` | 首版只展示 S，D1 缺席，扫频入口藏在拟合后 | 将最小拟合路径用作完整计划 | 由 plan.jobs 和 bench.yaml 生成可切换矩阵，补上 D1 和 1000/500 Hz，三型号按 manifest 核对 | ✅ 已关闭 |
| **BUG-012** | 2026-12-17 | `sysid_free/hardware.py` | 长波形编码后可能沿用过期的初始位置 | 预检逐点量化耗时，首条使能前缺少再读取 | 再取新反馈，检查静止与位置，校验编号和寄存器。采集中止检查独立于网页绘图，未确认失能的记录拦截复核 | 🟡 已修复，待实机复测 |
| **BUG-013** | 2026-12-17 | USB2CAN 只读检查 | 早先 11/A1 无应答 | 当时仅 TX，历史原因未知 | 电机上电后 CLI 和网页多次完整读回 11/A1，另两颗也读通 | ✅ 已关闭 |
| **BUG-016** | 2026-12-17 | sysid_free 只读检查 | 收到有效状态却统一要求清故障 | 将非零高四位都当故障并丢弃快照，编号可能占据状态位 | 读数与运动检查分开，网页分别显示通信、状态和 TIMEOUT。三颗实机可读，状态解释留待独立核实 | ✅ 误提示已关闭 |
| **BUG-017** | 2026-12-17 | `sysid_free/{experiment,hardware,workbench}.py` | 实机 `0x11/0x12/0x33` 全部无法监测与标定：`err=1/3` 与出厂 `TIMEOUT=0` 彻底锁死流程；且 `0xFC` 握手 3 ms / 1000 Hz 3 ms 抖动阈值在普通 USB2CAN 上极易误中止 | ① 达妙固件反馈 `D[0]=(state<<4)\|SlaveID` 未对 ID 掩码，导致 `0x11/12` 失能高四位恒为 `0x1`、`0x33` 恒为 `0x3`（仅真实故障置 `err>=0x8`），原代码硬判 `err==0/1` 必然拦截；② 出厂 `TIMEOUT=0` 被硬锁死且网页默认只读无解锁入口；③ 普通 USB2CAN 实测延迟 max 3.93 ms，默认 1000 Hz + 3 ms 超时必然误杀 | ① 新增 `status_info / is_valid_err` 精确区分 ID 高四位叠加与真实故障（`>=0x8`），`0xFC/0xFD` 按新收帧+合法状态确认；② `TIMEOUT=0` 改为显式勾选台架确认可继续，网页支持一键解锁/锁定与 `--readonly`；③ 实机默认改 500 Hz，握手 150 ms / 断联保护 25 ms / 质检区分 P99 与偶发抖动；30/30 单测通过 | 🟡 已修复，待实机复测 |
| **BUG-018** | 2026-12-17 | 工作台连接与大屏 | 选完串口缺少明确入口，宽屏内容挤在中间 | 操作放在页底，宽度上限 1184 px | 串口旁增加连接按钮与状态，工作台和报告按屏宽布局，按截图视口验证连接与检查页 | ✅ 已关闭 |
| **BUG-019** | 2026-12-17 | `sysid_free/web/*` & `workbench.py` | 标定操作过于繁琐：每次需手填 10 项表单+6 勾选、每条手打 `RUN XX G K`、切标签页或点停止即清空会话踢回第 2 步 | 安全表单无自动回填/记忆、未区分安全确认失能与失能失败、缺少路线导航与快捷工具 | 自动按寄存器解码回填固件/硬件/TIMEOUT 并本地记忆操作员与电压、精简为 3 项确认、新增一键扫描在线电机/`0xFD` 失能/`0xFB` 清故障、快速 4 条/标准 9 条标定路线条、免手打确认与后续免弹窗选项、安全停机保留会话、移除切标签误中止、结果页一键复制 YAML | ✅ 已关闭 |
| **BUG-020** | 2026-12-17 | `sysid_free/Damiao_SysID_kit/bench.yaml` | 实机 `0x11 DM4310P` 使能成功且 481.4 Hz / 100% 收帧，但电机几乎不转（`q=0.000 rad`, `tau=±0.027 N·m`） | 旧 `bench.yaml` 给 DM4310P/DM4310 设了 `S: kp=1.0, amp=0.02 rad`（最大力矩 `0.02 N·m`），远低于 10:1 行星减速静摩擦（~0.15–0.25 N·m），且力矩限幅仅 `0.15/0.60 N·m` | 调整 `bench.yaml` 激励增益、幅值与限幅（DM4310/P：`S` `kp=6, amp=0.20 rad`，`B/P1/V` `kp=8~15, amp=0.35~0.40 rad`；DM3507：`S` `kp=2.5, amp=0.20 rad`，`B/P1/V` `kp=3~5.5, amp=0.30~0.35 rad`），重建 `manifest.csv`，前端新增 `摆幅/Kp/Kd` 实时调节与未转动告警 | 🟡 已修复，待实机复测 |
| **BUG-021** | 2026-12-18 | `USB2CANFD_D` 固件 / `01-motors/dmcan_fd/` | 装好 udev 后 `dmcan_device_open` 成功，但 `enable_channel(ch0)` 报 `tx credit sync failed`、`initial tx credit is 0`、`DMCAN_ERR_IO(5)` | `transport_check` 实测新到货 `USB2CANFD_D` 出厂刷的是老版 **V1 固件（`app v1.0.0.3`）**，而 `libdmcan v2.1.0` 仅兼容 **V2.0.0+** 固件 | 用户已将模块刷至 V2 固件，实测 3 电机 `1550.6 Hz / max 0.75 ms` 全通；`dmcan_bus.py` 保留 V1 早期检测提示防错用 | ✅ 已关闭 |
| **BUG-022** | 2026-12-18 | `configs/robot_topology.yaml` | 旧版 `soft_limit_rad` 与 V038 XML/STL 实际安全范围不符（如 `right_knee` 镜像符号反、`hip_roll` `±0.8 rad` 远超 `±0.26 rad`、`arm_roll` 未防撞头），且 3 颗舵机仍为占位名 `servo_joint_1..3` | 建仓初期沿用粗略对称占位值，尚未与 V038 重新对齐后的 MJCF 和 STL 净空扫描结果同步 | 全面对齐 `pikachu_v038_train.xml` 与 `mjlab/sysid/safety.py`：补全 23 关节 `mjcf_name`、真实舵机名 `head_yaw/tail_pitch/tail_yaw`、`BIPED_JOINT_POS` 默认角与 STL 安全软限位，同步通过 Stage 01+02 全部 14 项离线测试 | ✅ 已关闭 |
| **BUG-023** | 2026-12-18 | `digital_twin/core/mjlab_backend.py` | Digital Twin 首版 3D 场景无灯光、画面发暗无立体阴影 | `MjlabViserScene` 内部调用 `configure_scene_appearance()` 会关闭 Viser 默认灯光与 HDRI，改由 `mj_model` 读取 `<light>` 与 `<headlight>`，而 `pikachu_v038_train.xml` 本身不含 `<light>` 与 `<visual><headlight>` | 对齐 `mjlab/sim2sim` `scene.xml` 与 `TerrainEntityCfg`（无限蓝色棋盘格 + `sun` 阴影主光 + `headlight` + `SkyboxControls`），离线测试通过 | ✅ 已关闭 |
| **BUG-024** | 2026-12-18 | `digital_twin/ui/{viser_app,hanging_rig}.py` | 移位机离地悬空 `0.65 m`、吊绳与后支撑杆悬在机器人上方未衔接 | ① `ViserMujocoScene` 默认 `camera_tracking_enabled=True` 自动对地面与机器人叠加 `scene_offset = -base_link.xpos = (0,0,-0.65)`，导致移位机留在 `z=0` 浮在 `-0.65` 地面之上、机器人沉在下方；② `viser` `GlbHandle.scale` 动态设三元组不生效 | ① 设置 `self.scene.camera_tracking_enabled = False` 并令 `HangingRigVisual` 同步跟随 `scene_offset`，确保移位机四轮贴地 `z=0`、机器人悬空 `z=0.65` 且吊绳/双后撑杆精准衔接；② 吊绳与支撑杆改按真实长度生成 GLB；③ 恢复机器人多色部位配色；4/4 单测通过 | ✅ 已关闭 |
| **BUG-025** | 2026-12-18 | `digital_twin/core/imu_driver.py` | 未接 HiPNUC IMU 时点击同步，后台线程 `hipnuc-imu-rx` 报 `TypeError: Decoder.feed() got an unexpected keyword argument 'received_time_ns'` | ① `_resolve_port()` 在 `/dev/usb_imu` 不存在时盲目回退打开了本机其他设备的 `/dev/ttyUSB0` 或 `/dev/ttyACM0`；② `_run_loop()` 调用官方 `Decoder.feed(chunk, received_time_ns=...)` 多传了非法关键字参数，且缺少线程级异常兜底与无数据超时保护 | ① `_resolve_port()` 不再擅自抢占其他串口（仅显式 `auto` 才探测），端口不存在直接优雅返回 `False`；② 修正为 `decoder.feed(chunk)` 并加完整 `try/except` 异常兜底、2s 无有效帧判定与 1.5s 断流看门狗；新增缺口串口+乱码+HI91 真帧单测，4/4 PASS | ✅ 已关闭 |
| **BUG-026** | 2026-12-18 | `digital_twin/core/mjlab_backend.py` | 在 `SIM_PD_TUNE` 模式下触发单关节阶跃响应时，整机所有 23 个关节剧烈抖动 | ① `pikachu_v038_train.xml` 未填写 `<joint armature>`（电机转子反射惯量），导致轻质远端连杆（`~0.0001 kg·m²`）在显式 `Kp=28~45, dt=5 ms` 下 $\omega_n \cdot dt > 2$ 数值发散；② 非调试关节也被施加显式 PD 力矩随动振荡 | ① 切换为 `timestep=0.002` + `integrator="implicitfast"` 并在编译前为全机 23 关节注入名义转子反射惯量（`DM4310/P: 0.002206`, `DM3507: 0.000328`, 舵机 `0.000400`）与阻尼；② `SIM_PD_TUNE` 中仅让当前调试关节及其串联链动态积分，非受控关节严格保持静默；回归单测确认非受控关节漂移 `< 0.05°` | ✅ 已关闭 |
| **BUG-027** | 2026-12-18 | `digital_twin/ui/{viser_app.py,liquid_glass.js}` | 底部示波器暂停/恢复异常：原先暂停直接停止记录导致恢复时拉假斜线或出现大段空白；且 `sim_time_s` 停滞时时间戳不推进 | ① `format_hud_payload()` 误用 `mj_data.time` 作为横轴；② `plotPaused` 原先直接丢弃暂停期间的新采样帧而非“冻结视图 + 后台持续记录” | ① `viser_app.py` 改用单调绘图时钟 `_advance_plot_clock()`；② `liquid_glass.js` 扩容至 `3600` 点（~3.3 分钟）且**后台永远持续记录不丢帧**，点「暂停」仅冻结当前视图窗口（`pausedEndT`）方便悬停量值与左键左右拖平移历史，点「继续」无缝切回连续实时曲线零断档；5/5 单测 + JS 语法全通 | ✅ 已关闭 |
| **BUG-028** | 2026-12-18 | `digital_twin/core/{mjlab_backend,pd_tuner,hardware_bridge}.py` | 实机吊装 `REAL_PD_TUNE` 使能单关节时，未上电自然下垂的手臂（`left_arm_roll=-82.3°`, `right_arm_roll=+76.3°`）因超出保守 STL 安全框 `[-70°, 30°]` 误触发「仿真实时干涉拦截」急停 | `check_pose_interference()` 与 `_evaluate_safety()` 原先遍历全部 23 关节检查保守 `safe_range_rad`，未排除未参与使能的失能关节，且无「真实机械限位（URDF/XML）」切换开关 | ① `check_pose_interference()` 与 `_evaluate_safety()` 在 PD 调试模式下**仅检查当前参与使能/串联保持的关节限位与相关肢体干涉**，自动忽略未使能下垂关节；② 新增 UI 开关「限位扩大至真实机械限位 (URDF/XML)」，同步联动 `PDTuningManager`、`check_pose_interference` 与 `hardware_bridge` 8 重实机护栏；回归单测（模拟双臂 `-82.3°/+76.3°` 下垂）5/5 PASS | ✅ 已关闭 |
| **BUG-029** | 2026-12-18 | `digital_twin/core/mjlab_backend.py` | 仿真 PD 调试（`SIM_PD_TUNE`）中手臂/腿部感觉没有重力影响，`Kp=0` 失能时手臂悬停在 `-30°` 不下落 | `base_link` 带 `<freejoint>`，原先仅在每次 `mj_step()` 之后把机身瞬移回 `z=0.65`，导致每一步 2 ms 积分期间机身处于自由落体（$a_{\text{base}}=-g$），产生等效失重（零重力） | 在编译 XML 时为 `base_link` 添加可切换的 MuJoCo `<equality><weld name="hoist_base_weld"/>`：`SIM_PD_TUNE` 开启物理焊接由吊机真实承重、`ON_GROUND` 关闭焊接自由落地；验证 `left_arm_roll` 在 `Kp=0` 下 0.4 s 自由下落至 `-89.53°`、`Kp=5` 持平 `0°` 呈现真实重力稳态垂度 `-10.14°`，`base_z` 严格稳在 `0.6500 m`，5/5 PASS | ✅ 已关闭 |
| **BUG-030** | 2026-12-18 | `digital_twin/core/{mjlab_backend,hardware_bridge}.py` & `viser_app.py` | 浏览器重连/点击模式切换、使能或消除警报按钮时偶发 `段错误 (核心已转储)`（`SIGSEGV`） | ① Viser 所有 GUI 回调在独立 WebSocket 线程执行，而 `run_forever()` 在主线程以 60 Hz 步进 MuJoCo；回调里直接调用 `set_mode / reset_pose / check_pose_interference / action_clear_alerts` 与主线程并发访问同一个非线程安全的 `mjData` / `_check_mj_data` 导致 MuJoCo C 内存栈指针损坏；② `DualUSB2CANFDMirror.start/stop()` 操作 `libdmcan.so` 句柄未全程持有 `_bus_lock` | ① 在 `MjlabDigitalTwinBackend` 新增可重入锁 `self._mj_lock = threading.RLock()` 串行化所有 MuJoCo C 调用（含 `run_forever` 的 `scene.update_from_mjdata` 与 `action_pd_arm_real`）；② `DualUSB2CANFDMirror.start()/stop()` 全程受 `_bus_lock` 保护防 C++ 句柄悬空；③ `launch.py` 开启 `faulthandler.enable()`；新增 3 线程高并发压测 5/5 PASS | ✅ 已关闭 |
| **BUG-014** | 2026-12-17 | 辨识台启动 | 重复启动报 Errno 98 | 8765 已有工作台监听 | 捕获端口占用，检查本机 /health 并提示地址和当前权限，其他程序占用则提示换端口。实测重复只读启动正常退出 | ✅ 已关闭 |
| **BUG-015** | 2026-12-17 | 空载辨识报告 | 延迟与扫频只能看静态图片，模型误差缺失 | 原模板未嵌入对应数据 | 内嵌延迟、扫频和残差，统一联动图，保留 PNG 导出。在模拟 B/P1/V 与 B/L 上验证 | ✅ 已关闭 |

---

## 五、接手即做（Next Actions）

### 本轮接手与下一步（2026-12-19，PACE）

1. 当前重点是用户查看四肢仿真动作与采集效果；`python3 digital_twin/pace.py smoke` 默认不运行拟合。尚无新的实机辨识数据，正式拟合等待用户现场采集。
2. 使用独立工作区 `../pikachu_sim2real-pace` 与 `sysid/20261219-pace-migration`；另一会话的全局XML限位在原工作区保留，双方未相互覆盖。先前现有代码三组提交已推送 `sysid/20261219-pace-digital-twin`。
3. 操作入口与现场检查按 [`TWIN_FIRST_WORKFLOW.md`](../02-real2sim-pace/docs/TWIN_FIRST_WORKFLOW.md)：躯干与非测试关节固定，确认零点、急停、停发看门狗；填写24h现场记录，用户人工运行硬件入口并输入ENABLE。当前verified_zero仍待实测，不自动改成true。
4. 保留BUG-036现场复测任务。硬件带宽与停机时间仍待测；头部未装脑袋，本轮所有头部增益保留，采集排除头部与舵机。

### 先前接手基线（2026-12-18，历史）

1. **当前优先：修复整机姿态切换失去支撑，按镜像肩部新范围现场复测**：用户反馈0位切站立下坠，已定位并移除切姿态先 _leave_whole_pose 的失能顺序（BUG-036）。两姿态间仅连续更新20电机目标，不失能、不重使能；候选路径失败继续原控制，当前姿态按钮再点才停止失能，另一按钮保持使能切换。用户明确确认右arm_roll [-27°,85°]、左[-85°,27°]，已作为整机姿态专用范围写入拓扑并联动运行保护；PACE安全框保留。7/7定向离线通过，尚未实机验收；现场先固定机器人支撑，再安全退出重启并人工验证。
2. **参数与正式辨识的边界**：pd_tuner.py 先建立默认值，再加载 pd_tuning_profile.yaml，当前为 Round-3 保守候选；当前落盘状态 real_tuned=20/20（用户确认）、locked_hold=0/20、sim_recorded=2/20（双脚踝）。头部未装脑袋，本轮 head_pitch/head_roll 所有参数保留原值。PACE 采集另读 pace_v038.yaml，正式拟合前须解决 BUG-034 并使仿真与实机使用同一实验增益/速度目标约定；约 60 Hz、0.5 Hz 调参 CSV 用于选参和对照，正式 Chirp 仍走至少 120 Hz 原始采样、200 Hz 输出的项目流程。
3. **校准闭环**：拓扑、型号与 MIT 量程从全局两份 SSOT 读取；digital_twin 的 hardware_bridge 还叠加 real2twin_mapping 的实测方向/零偏。目前该表 20 颗达妙电机 verified_zero 均为 false，实机 arm_pd_control 只硬检查 verified_direction，零位依靠 UI 人工确认；继续实机前核实现场零位与记录。进入 PACE 时还须落实 joint_calibration 的 verified 标记，避免将 UI 会话确认直接沿用至后续阶段。
4. **代码入口**：`launch.py` 启动并选择上游虚拟环境；`state_bus.py` 规定统一 23 关节顺序/单位；`mjlab_backend.py` 负责 MuJoCo 六模式和干涉预检；`pd_tuner.py` 负责逐关节参数、波形、录包和批次状态；`hardware_bridge.py` 负责 CAN 后台通信/实际 MIT 下发/保护；`viser_app.py` 串起 UI 与主循环。实机通信配置目标 100 Hz、UI 主循环目标 60 Hz、HUD 约 18 Hz，已有 CSV 为约 59.7 Hz；分别记录这些频率。实时干涉检查当前使用 FK 后六组身体参考点距离阈值，完整 STL 网格扫描另在上游 sysid 工具中。
5. **后续文档清理**：根 README 的普通 USB2CAN 拓扑、下方历史到货/排查步骤和部分只读模块注释仍停留在早期版本；当前接线查 configs 与本文第二节。on_ground 默认脚底贴地的运动学展示，动力学开关 enable_ground_physics 默认关闭。接手首轮仅更新交接与 Bench Log；本轮已按用户新要求更新四肢实机 PD 候选，其他控制链路保留。

<details>
<summary>历史排查步骤（保留溯源；当前任务顺序以上方接手基线为准，运动命令由现场人工执行）</summary>

- **新增：先验证空载流程**：按 [`sysid_free/README.md`](../01-motors/sysid_free/README.md) 打开合成报告，再现场手动执行只读检查与 `0x12` 的 S/probe。运动前完成独立保护和非零看门狗断线实测；采集器仅只读核对寄存器。通过后逐档 probe，再采 B/P1/D1/V，实测结果回填本文与 Bench Log。

1. **【先核实 BUG-017，运动项目暂缓】3 电机（`0x11` + `0x12` + 新接 `0x33 DM3507`）渐进联调**（同时验证 `BUG-005` 实机闭环）：
   ```bash
   # Step 1 只读核对 3 颗电机（重点确认 0x33 的 PMAX=12.566/VMAX=50/TMAX=5）
   python3 01-motors/test/test_01_read_status.py --motor all
   # Step 2 单测新接 3507 正弦跟踪（自动柔和增益 kp=4.0, kd=0.3）
   python3 01-motors/test/test_03_mit_sine.py --motor 33 --amp 0.3 --freq 0.5
   # Step 3 三颗电机同步 MIT 正弦跟踪 & 3 电机帧率压测
   python3 01-motors/test/test_03_mit_sine.py --motor all --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
   python3 01-motors/test/test_04_rate_benchmark.py --motor all --mit-zero --cycles 500
   ```
2. **【明日新双路 CAN 模块到货】**：
   - 插上电脑后运行 `lsusb`、`ls -la /dev/ttyACM* /dev/ttyUSB*`（若为达妙 CANFD 再跑 `dev_info --backend dmcan`）；
   - 确认接口类型后更新 `configs/robot_topology.yaml`、`05-real-deploy/launch/99-pikachu-usb.rules` 与驱动层，并跑单路 5 颗 / 双路 10 颗压测记录到 `01-motors/bench_id/bench_log.md`。
3. **【随时可同步】补全 3 颗德晟舵机信息 & 导出上游初版策略**：
   - 将 `mjlab_pikachu` 中 3 颗舵机的真实关节名、ID、角度范围填入 `configs/robot_topology.yaml`；
   - 从 `pikachu_playground/mjlab_pikachu` 导出初版 `policy.onnx`、`policy_meta.yaml`、`scene.xml` 至 `03-model-bridge/imported/v0.1_baseline/`，并行推进 Stage 03~04 离线 ONNX 验证。
4. **【Git 同步】**：将本地已验证提交推送至云端 `git push origin main`。

---

</details>

## 六、Git 提交基线快照

- 2026-12-19：现有代码已按核心控制 `6137a4e`、界面/验收 `29cae9a`、测试交接 `960ea5b` 推送 `sysid/20261219-pace-digital-twin`；HTTPS无凭据后使用本机已授权SSH推送成功。PACE迁移在单独worktree与分支提交，原始NPZ/PT/CSV继续忽略。

- 2026-12-19 00:17：已 fetch origin，main 本地领先远端 4 个既有功能提交；按用户授权建立 `sysid/20261219-pace-digital-twin`，分核心控制/界面验收/文档记录提交并推送。原始录包继续仅保留本地。

- 2026-12-18 接手时处于 `main`，本地 HEAD 为 `8f0f569`（左侧曲线多选与顶部急停栏）；上一提交 `bc0b8e7` 为数字孪生首版。未检查远端最新状态。
- Gemini 的 PD 工作台为未提交工作区改动；新增 `digital_twin/core/pd_tuner.py`、`digital_twin/configs/pd_tuning_profile.yaml` 仍未跟踪。`ai_pd.md` 接手初读时存在，23:20 收尾时已从工作区消失，本轮未删除或恢复该文件，保留先前读取的建议与实装参数差异说明。`digital_twin/logs/` 已忽略，原始 CSV 留在本地。本轮无 Git 提交、推送或分支切换。
- 以下为早期历史快照，保留提交溯源：

- `8f84da8` (`origin/main`) — `chore(repo): initialize pikachu 23-dof sim2real structure, configs and SOP docs`
- `356c9cc` — `chore(hardware): align configs, udev rules and diagrams to classic USB2CAN + DSPower + HI13`
- `330c1c3` — `fix(01-motors): vendor fixed dm_control_python driver and add multi-motor MIT tests`
- 当前本地另有新增日志与交接文档（`bench_log.md`、`HANDOVER.md`、`AGENTS.md`）待一并提交。

---

## 七、迭代变更日志（按时间倒序追加）

### `2026-12-21`
- **17:01 · PACE 迁移主线交付**。修复 BUG-043，7 项定向离线检查通过。迁移验收日志已逐文件核对归档。

### `2026-12-19`
- **00:38 · 完成PACE首批迁移与四肢数字孪生采集，正式辨识等待真实数据**：
  - 共用BaseRigInterface，新增MuJoCo后端，冻结实际请求Kp/Kd、dq_des=0约定、关节顺序、模型快照与工装；分阶段采集共用同一程序。默认孪生，头部/舵机排除，ankle不超过10°，进入/退出至少6s、≤8°/s。
  - 修复BUG-031/032/034及采集启停/预检/导出隐患BUG-037~039；12项新增契约检查（4.246s）、8项既有PACE检查（9.111s）、7项姿态/PD检查（4.879s）通过；仅定向检查，未跑全仓测试。
  - 四肢18/18名义动力学仿真采集/QC通过，默认不拟合；完整轨迹STL表面采样净空最小7.576mm。早期用模拟数据检查过优化器；用户澄清当前无实机辨识数据后，停止后续模拟拟合计算并修改默认入口。未连接或使能实机，未写全局identified参数。
  - 更新操作手册、采集报告、总README与新增流程图。另一会话正在改全局XML限位，已将本轮工作移至独立worktree/分支，原会话文件保留。实机采集、正式拟合与回灌由用户后续决定。
- **00:17 · 整理现有改动并启动 PACE 迁移**：提交前定向 7/7（4.555s）、JS 语法与差异检查通过；按核心控制、界面与验收、测试交接记录分批提交，原始录包不入库。下一步补齐真实实验增益与速度目标传递，使用数字孪生先验证采集、拟合、独立验证流程；未接实体硬件。
- **00:06 · 修复整机归零切站立先失能导致失去支撑的严重切换错误（BUG-036）**：
  - 用户报告现场下坠；源码定位前轮 action_pd_apply_preset 调用 _leave_whole_pose 后再预检/重新使能的错误顺序。本轮去掉该切换失能路径，使用候选预检→保持20使能→原子目标替换，初始指令沿用上一控制指令而保留重力支撑误差；预检失败或硬件状态变化均取消新请求并保留原控制状态，不自动重新使能。
  - 改成两个有状态的独立按钮：启动后当前按钮变红色“停止并失能”，另一按钮为“切换至…（保持使能）”。顶部标准姿态入口同步采用同键停止/异键连续切换语义。
  - 用户确认肩部左右镜像范围：右[-27°,85°]、左[-85°,27°]，作为已含余量的 pd_pose_limit_rad 写入全局拓扑SSOT；整机起点、目标钳位、FK路径预检和硬件运行保护共用，PACE原扫频安全框保留。头部增益与现有PD参数未改。
  - 定向7/7 PASS（4.634s）；新增虚拟CAN验证切换期间无0xFD/0xFC、首帧目标连续、失败保留旧轨迹、同键显式失能与双肩±74°入口。前轮5/5遗漏了中间动作，已补齐覆盖；本轮未接实体硬件，后续现场固定支撑后人工重启并复测。

### `2026-12-18`
- **23:56 · 按用户“整机参数已调完”确认解锁整机姿态，并实现慢速进入**：
  - 仅将 20 颗达妙档案的 real_tuned 标记更新为 true，保留所有已整定增益和范围；用户确认作为完成来源。新增 pd_tuning 配置：最短过渡 6 s、目标速度上限 8°/s；跨度大时按五次曲线峰值导数 1.875 延长时间。实机先 1.5 s 接入当前位置，再开始整机轨迹，到位保持全部 20 电机；未接入三颗串口舵机运动控制。
  - 修复 BUG-035：整机姿态建立独立临时目标，保留逐关节测试档案；约1°路径点预检与既有实时保护继续工作；暂停冻结进度、主循环停顿后限制进度单次增加≤50ms；急停/失能/模式切换/单关节调整均退出整机控制，解除警报不续跑。使能前预写当前角目标，总线锁内读取控制快照。
  - 新增4项慢速姿态离线测试并更新既有工作流，定向5/5 PASS（3.071s）；开发中修正 Viser 按钮组不支持 disabled 属性的交互，采用整定门禁控制可见性。未执行全量测试或任何实机动作；现场人工安全重启后复测，README、阶段看板、Test Matrix、Bug Tracker 与 Bench Log 同步。
- **23:39 · 根据四肢新录包生成 Round-3 保守实机增益候选，头部参数全部保留**：
  - 解析 23:27–23:33 四肢完整批次：18/18 完整、0 个记录故障样本、MOS 28–35°C；双脚踝 ±10° 已全程完成，峰速仍 7.73/7.88 rad/s，BUG-033 缩幅复测关闭。按阶跃平台与 0.5 Hz 正弦分别计算指标，明细落入 Bench Log 记录 #4。
  - 将双侧 Kp/Kd 改为 hip_pitch 18/1.15、hip_roll 16.5/0.95、hip_yaw 10.5/0.40、knee 13/0.50、ankle 7.5/0.32、arm_pitch 14/0.60、arm_roll 17/0.78、arm_yaw 3/0.15、elbow 8.5/0.30。同步 YAML 与默认表；头部 10/1.40、幅值/中心/频率/仿真增益/保护阈值等均保留，所有新值为待实机复测候选。
  - 配置/默认表/控制计划/变更范围检查通过，PD 安全工作流定向 1/1 PASS（1.760 s，Mock 硬件），无新实机运动。正式 PACE 的原始数据需满足本仓最低 120 Hz、目标 200 Hz 的采集约定；登记实际实验增益未传入拟合回放的 BUG-034，采集配置与上游训练代码本轮保留。
- **23:26 · 按用户反馈将双侧 ankle 阶跃与正弦幅值缩至 ±10°，准备现场复测**：
  - 仅修改 `pd_tuning_profile.yaml` 中左右 ankle 的 step_amp_deg/sine_amp_deg，四处 `15.0 → 10.0`；中心角、增益、频率与保护阈值保持原值。登记 BUG-033，根因与现场复测结果待补充。
  - 配置实际加载及双侧 SIM/REAL 正负阶跃、正弦极值检查通过；既有 PD 安全工作流定向 1/1 PASS（Mock 硬件）；未运行全量测试或使能实体电机。同步阶段看板、Test Matrix 与 Bench Log；现场人工重启调试台加载参数后复测。
- **23:19 · Codex 完成 Gemini 工作接手复核，更新实际待办**：
  - 阅读全局 SSOT、HANDOVER、ai_pd、digital_twin 当前差异、参数加载、仿真/实机 PD 和自动录测流程；保留原有代码与参数，未连接实体硬件。
  - 只读复核最新 23:13 右腿 Round-2 批次：4 份完整记录 + 1 份脚踝中止片段，发现完成计数混入部分记录（BUG-031）及原始急停原因未归档（BUG-032）；同步 Test Matrix、阶段看板和 Bench Log。原始触发条件待核实。
  - 定向运行 PD 安全工作流 1/1 PASS（1.641 s，全部 Mock 硬件）与 JS 语法检查通过；未运行全量测试。补充当前文件分工、参数来源、零位标记、Git 基线与历史待办说明。
- **放宽实机 PD 瞬时超速保护阈值以匹配大摆幅阶跃测试**：
  - 实机复测 `right_ankle_pitch`（`±15°` 即 `30°` 反向阶跃）时瞬时速度达 `+6.34 rad/s` 触发了原偏严的 `6.0 rad/s` 超速护栏；已将 [`digital_twin/core/pd_tuner.py`](../digital_twin/core/pd_tuner.py) 中 `vel_trip_rad_s` 调整为 `DM4310P/DM4310: 10.0 rad/s`、`DM3507: 12.0 rad/s`（仍远低于电机额定 `30/50 rad/s`），并在 [`digital_twin/core/hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 告警文案中附带当前限值显示；`digital_twin/tests` 5/5 PASS。
- **新增 PD 调试 5 按钮一键整组 Step + Sine 自动录测与整组归档（四肢 + 头部）**：
  - 在 [`digital_twin/core/pd_tuner.py`](../digital_twin/core/pd_tuner.py) 新增 `LIMB_TEST_GROUPS`（左腿 5 / 右腿 5 / 左臂 4 / 右臂 4 / 头部 2，由根部到远端排序）、`DEFAULT_BATCH_PHASES`（每关节 ~14 s：`1.8s 斜坡 -> 0.7s 预稳 -> +阶跃/-阶跃/+阶跃 -> 0.9s 回中 -> 6.0s 0.5Hz 正弦 -> 0.7s 收尾`）与 `PDBatchRunner`。
  - 在 [`digital_twin/ui/viser_app.py`](../digital_twin/ui/viser_app.py) 的 `PD 控制器调试 (仿真 → 实机)` 面板中新增 5 个一键录测按钮与运行期动态红色「停止自动录测序列 (立即 0xFD 失能)」按钮；状态机全程在主循环 `_mj_lock` 内确定性步进，关节切换自动 `0xFD` 失能，急停/切模式/脱闸/退出即刻中止并保存已完成数据。
  - 每组测试的逐关节 `.csv / .json` 及整组汇总 `batch_summary.md / batch_summary.json` 统一归档到单一路径 `digital_twin/logs/pd_runs/YYYYMMDD_HHMMSS_<group>_<real|sim>/`；新增离线回归单测 #9，5/5 PASS + JS 零错 + 0 emoji。
- **完成全四肢 18 关节双侧实测数据分析，并直接落盘第 2 轮精调 PD 参数至 `pd_tuning_profile.yaml`**：
  - 完整分析 [`digital_twin/logs/pd_runs/`](../digital_twin/logs/pd_runs/) 新采集的全四肢 18 关节（`22:39~22:53`，双腿 10 + 双臂 8）：全部零故障、MOS `28–34°C`，左右侧摩擦/重力高度对称，同时捕获 `left/right_arm_pitch` 静摩擦较高（`0.35 / 0.28 Nm`）及 `left_elbow` 略紧于右侧（`0.15 vs 0.10 Nm`）。
  - 将第 2 轮精调实机 PD 参数（`hip_pitch 20/1.1`、`hip_roll 18/0.9`、`hip_yaw 12/0.35`、`knee 15/0.45`、`ankle 9.5/0.25`、`arm_pitch 16/0.55`、`arm_roll 18/0.7`、`arm_yaw 3.5/0.12`、`elbow 10/0.25`，头部维持 `10.0/1.40`）直接写入 [`digital_twin/configs/pd_tuning_profile.yaml`](../digital_twin/configs/pd_tuning_profile.yaml) 与 [`digital_twin/core/pd_tuner.py`](../digital_twin/core/pd_tuner.py)，`digital_twin/tests` 5/5 PASS，可直接实机复测。
- **根治浏览器切换/点按钮时偶发 `段错误 (核心已转储)`（`BUG-030`）**：
  - 定位根因：Viser WebSocket 回调线程（`set_mode / reset_pose / check_pose_interference / action_clear_alerts`）与主线程 60 Hz `run_forever()` 并发读写同一份非线程安全的 MuJoCo `MjData` 导致 C 内存栈损坏；同时 `DualUSB2CANFDMirror.start/stop()` 开关 `libdmcan.so` 句柄未受 `_bus_lock` 保护。
  - 修复：在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 引入 `self._mj_lock = threading.RLock()` 全面保护全部 MuJoCo API 及 [`viser_app.py`](../digital_twin/ui/viser_app.py) 的 3D 场景刷新；在 [`hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 加锁保护 `start()/stop()`；在 [`launch.py`](../digital_twin/launch.py) 开启 `faulthandler.enable()`；新增 3 线程高并发回归压测 5/5 PASS。
- **完成实机吊装首轮 11 关节（左腿 5 + 右臂 4 + 头部 2）Step & 0.5 Hz Sine 实测数据分析并形成第 2 轮精调方案**：
  - 11 颗关节使用 1g 仿真预估的安全初始 PD 参数全部一次性安全通过：0 故障、MOS `27–33°C`、稳态噪声 `< 0.01°`、阶跃动态超调 `0.0%`；同时验证 `right_arm_roll` 实测重力垂度 `+5.51°` 与 1g MuJoCo 仿真预测 `+4.61°` 高度吻合。
  - 从实测 CSV 反推出真实行星减速静摩擦（`DM4310P: 0.22–0.24 N·m`、`DM4310: 0.10–0.19 N·m`、`DM3507: 0.05 N·m`）与附加机械阻尼（`b_mech ≈ 0.35–0.85 N·m·s/rad`），确认当前 9 颗腿/臂关节均明显过阻尼偏软（上升 `109–214 ms`、0.5 Hz 滞后 `25°–41°`），给出第 2 轮安全提刚度、控阻尼优化表（待用户确认写入后复测；头部待装 2 kg 头壳后再调）。
- **计算并预装全机 20 关节 1g+6ms 延迟验证的实机安全初始 PD 参数，新增「记录当前测试数据 (CSV)」与「消除警报」按钮**：
  - 基于 1g 物理焊接 MuJoCo V038 精确质量矩阵 $M_{ii}$（含 `armature`）与最恶劣重力力矩 $\tau_{g,\max}$，计算并通过 6 ms 延迟阶跃仿真验证全机 20 颗达妙电机过阻尼安全初始实机增益（$\zeta \in [0.89, 2.00]$、零动态超调、峰值力矩 `0.15–1.79 N·m`），已写入 [`pd_tuner.py`](../digital_twin/core/pd_tuner.py) 与 [`pd_tuning_profile.yaml`](../digital_twin/configs/pd_tuning_profile.yaml)（特别为高惯量头部 `head_pitch/roll` 匹配 `Kp=10.0, Kd=1.40`、轻惯量 `DM3507 arm_yaw` 匹配 `Kp=1.5, Kd=0.12`）。
  - 在 [`pd_tuner.py`](../digital_twin/core/pd_tuner.py) 与 [`viser_app.py`](../digital_twin/ui/viser_app.py) 新增高频测试数据录制器 `PDTestRecorder` 与 **「开始记录当前测试数据 (CSV) / 停止并保存」** 状态按钮，60 Hz 采集 `t, q_des, q_meas, err, dq, tau, T_mos, T_rot, err_code` 并输出 `.csv + .json`（含自动计算的 `RMSE / 最大误差 / 峰值力矩`）至 `digital_twin/logs/pd_runs/`（已加入 `.gitignore`）。
  - 在左侧 HUD 警报条正下方（[`liquid_glass.{html,css,js}`](../digital_twin/ui/liquid_glass.html)）及右侧顶部冻结状态栏正下方（[`viser_app.py`](../digital_twin/ui/viser_app.py)）新增 **「消除警报 (解除急停 / 告警)」** 按钮（仅出现告警/急停时自动显示，点击安全解除锁存且绝不自动使能物理电机）；5/5 单测 + JS 语法 + 0 emoji 全绿通过。
- **修复 `SIM_PD_TUNE` 自由落体失重问题（`BUG-029`）并升级实机「记录当前实机 PD 参数」状态按钮**：
  - 查明并根治 `SIM_PD_TUNE` 感觉无重力的根因（`BUG-029`）：原先 `base_link` 的 `<freejoint>` 仅靠步后重置回 `z=0.65`，导致每个 `mj_step` 机身都在自由落体产生等效零重力；现改为在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 注入可切换 MuJoCo `<equality><weld name="hoist_base_weld"/>` 物理固定机身，`SIM_PD_TUNE` 开启后肢体呈现真实 1g 重力自由下垂（`Kp=0` 0.4 s 落至 `-89.5°`）与重力稳态垂度（`Kp=5` 持平 `0°` 垂度 `-10.1°`）。
  - 在 [`viser_app.py`](../digital_twin/ui/viser_app.py) 将实机 PD 保存按钮升级为动态显示当前增益的 **「记录当前实机 PD 参数 (Kp=... Kd=...)」**（未记录蓝色 ↔ 已记录绿色覆盖保存），一键将整定好的 `real_kp / real_kd / hold_target_deg` 写入 [`pd_tuning_profile.yaml`](../digital_twin/configs/pd_tuning_profile.yaml) 并自动锁定上游保持；5/5 单测（含 1g 自由落体与实机 PD 落盘回归）全绿通过。
- **修复实机吊装时未使能下垂手臂误触干涉急停（`BUG-028`），新增「真实机械限位 (URDF/XML)」开关**：
  - 在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 改造 `check_pose_interference()` 与 `_evaluate_safety()`：PD 调试模式下**只检查当前使能与串联上游/锁定关节的限位及相关肢体 3D 净空**，自动忽略未参与使能的自然下垂关节（如失能下垂的 `left_arm_roll=-82.3° / right_arm_roll=+76.3°` 不再误报急停）。
  - 在 [`pd_tuner.py`](../digital_twin/core/pd_tuner.py)、[`hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 与 [`viser_app.py`](../digital_twin/ui/viser_app.py) 新增复选框 **「限位扩大至真实机械限位 (URDF/XML，非使能关节默认忽略)」**：勾选后目标范围、仿真干涉检査及实机 8 重护栏同步切至真实 URDF/XML 机械限位（如 `arm_roll [-90°,+90°]`）；5/5 单测（含下垂手臂回归测试）全绿通过。
- **升级「电机一键设零」为逐关节竖排 `[设零按钮 | 该关节独立偏置角]` 布局**：
  - 在 [`viser_app.py`](../digital_twin/ui/viser_app.py)、[`liquid_glass.js`](../digital_twin/ui/liquid_glass.js) 与 [`liquid_glass.css`](../digital_twin/ui/liquid_glass.css) 移除原先全局单一偏置框，改为 4 肢体子组内 20 颗关节逐行竖排，每行左侧为该关节设零按钮、右侧紧跟**该关节专属偏置零点输入框**（`sim_zero_offset_deg`）；
  - 选「直接 0 位设零 (URDF 0°)」时，20 个输入框统一锁定显示 `0.0` 且 `disabled=True` 不可修改；切至「偏置零位设零 (卡住限位)」时全部解锁并自动回填各自已保存的偏置角，点击对应关节设零按钮只读取该关节自己的偏置值并持久化写入 `real2twin_mapping.yaml` 与 `joint_calibration.yaml`；5/5 单测（含 `0x11=-45°` 与 `0x14=-30°` 独立设零及切换记忆校验）全绿通过。
- **升级 PD 单关节专属色响应曲线、仿真↔实机 1:1 统一调试流程与顶部状态可见动态按钮**：
  - 在 [`viser_app.py`](../digital_twin/ui/viser_app.py) 修改 `_focus_plot_on_active_pd_joint()`：切换或进入 PD 调试时默认**仅显示当前调试的 1 颗关节**（虚线目标 vs 实线实际），不再自动带出上游关节；用户仍可在左侧电机表随时手动多选叠加。
  - 在 [`viser_app.py`](../digital_twin/ui/viser_app.py)、[`liquid_glass.js`](../digital_twin/ui/liquid_glass.js) 与 [`liquid_glass.css`](../digital_twin/ui/liquid_glass.css) 为 20 颗达妙电机分配 **20 种固定专属色**（左侧电机表每行前端附色条，底部曲线按关节索引固定取色，绝不因切换/多选变色）。
  - 统一 `SIM_PD_TUNE` 与 `REAL_PD_TUNE` 交互：共享同一套关节/增益/目标/幅值/频率/手动阶跃操作流，切模式自动归 `hold` 安全待机并动态显隐仅仿真拖拽 vs 仅实机使能控件（实机使能改为单键动态状态切换）。
  - 升级右侧顶部冻结「快捷联调与紧急急停」为**状态可见动态变色按钮**（[`viser_app.py`](../digital_twin/ui/viser_app.py)、[`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py)、[`liquid_glass.css`](../digital_twin/ui/liquid_glass.css)）：`连接实机 (蓝) ↔ 已连实机·断开连接 (绿)`、`开始同步状态 (灰/蓝) ↔ 同步映射中·暂停同步 (青) ↔ 同步已暂停·恢复同步 (橙)`、`电机在线检测 (实时在线数)` 与红色急停；5/5 单测 + JS 语法 + 0 emoji 全部通过。
- **修复底部示波器暂停/恢复与时间轴异常（`BUG-027`）**：
  - 在 [`viser_app.py`](../digital_twin/ui/viser_app.py) 用独立单调绘图时钟 `_advance_plot_clock()` 替代原先的 `mj_data.time` 作为曲线横轴。
  - 在 [`liquid_glass.js`](../digital_twin/ui/liquid_glass.js) 与 [`liquid_glass.css`](../digital_twin/ui/liquid_glass.css) 改为专业示波器模式：历史缓冲扩至 `3600` 点（~3.3 分钟）且**后台持续记录绝不丢帧**；点击「暂停」仅冻结视图窗口（琥珀色 `PAUSED` 标签），支持十字准星量值与**左键左右拖拽平移回看历史波形**；点击「继续」无缝切回连续实时波形，零空缺、零假斜线；5/5 单测 + `node --check` 通过。
- **修复 `SIM_PD_TUNE` 整机抖动（`BUG-026`）、精简 PD 整定界面、改用 `mjswan` 鼠标直拖施力、锁紧整机姿态门禁，并新增「偏置零位设零」**：
  - 根治 `SIM_PD_TUNE` 阶跃响应整机抖动（`BUG-026`）：在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 启用 `2 ms implicitfast`、编译前为 23 关节注入名义电机转子反射惯量（`armature`）与阻尼，并令非受控关节保持静默，仅当前调试关节与串联链动态积分。
  - 在 [`pd_tuner.py`](../digital_twin/core/pd_tuner.py) 与 [`viser_app.py`](../digital_twin/ui/viser_app.py) 锁紧整机预设门禁：未完成全部 **20/20** 关节逐一整定前，硬拦截「整机归 0 位 / 整机直立姿态」，全部调完自动解锁；同时大幅精简 PD 调试侧栏，去除「中点零位 / 中心角 vs 固定目标角」等冗余概念，合并为清晰的「目标位置 / 阶跃正弦幅值」。
  - 移除 3 轴坐标系拖拽柄（`TransformControls`），在 [`liquid_glass.js`](../digital_twin/ui/liquid_glass.js)、[`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 与 [`viser_app.py`](../digital_twin/ui/viser_app.py) 实现 **`mjswan` / MuJoCo 风格鼠标左键直接点拖机器人任意肢体施力**（悬停变抓取光标、拖肢体不旋转视角、拖空白处正常旋转视角、实时渲染橙色外力矢量箭头，松手即清零）。
  - 在 [`hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 与 [`viser_app.py`](../digital_twin/ui/viser_app.py) 升级「电机一键设零 (`0xFE`)」为双模式：**直接 0 位设零（URDF 0°）** 与 **偏置零位设零（卡机械限位填偏置角如 `-45.0°`）**，写零后自动更新并持久化到 [`digital_twin/configs/real2twin_mapping.yaml`](../digital_twin/configs/real2twin_mapping.yaml) 与 [`02-real2sim-pace/configs/joint_calibration.yaml`](../02-real2sim-pace/configs/joint_calibration.yaml)，确保仿真读数、PD 目标下发与后续部署全链路自动叠加偏置。
  - 全链路离线验证：`digital_twin` **5/5 PASS** + `02-real2sim-pace` **8/8 PASS** + `node --check liquid_glass.js` 零错 + 0 emoji。
- **提交左侧多选与顶部冻结 UI（`8f0f569`），并新增安全 PD 控制器调试工作台（`SIM_PD_TUNE` → `REAL_PD_TUNE`）**：
  - 先将左侧电机表多选曲线与右侧「快捷联调与紧急急停」顶部冻结提交至 `main`（`8f0f569`）。
  - 新增 [`digital_twin/core/pd_tuner.py`](../digital_twin/core/pd_tuner.py) 与 [`digital_twin/configs/pd_tuning_profile.yaml`](../digital_twin/configs/pd_tuning_profile.yaml)：实现全机 20 颗达妙电机分型号增益硬上限（`DM4310/P: Kp≤25, Kd∈[0.15,2.5]`；`DM3507: Kp≤10, Kd∈[0.10,1.0]`）、V038 安全限位内缩 `3°` 硬钳位、吊装安全预设（仅归 0 位/直立站立/悬空中性，禁用四足）、阶跃/正弦/手动阶跃激励、串联上游关节自动固定保持、及仿真范围记录/实机调完落盘。
  - 在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 新增 `SIM_PD_TUNE`（固定 `base_link` 的真实 MuJoCo 多体 PD 动力学 + 3D 鼠标拖拽弹簧外力干扰 + 脉冲力矩干扰）与 `REAL_PD_TUNE`（实机镜像 + 实时 MuJoCo 身体/限位干涉检测，触发即急停失能）。
  - 在 [`hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 新增严格受控的 `arm_pd_control / update_pd_targets / disarm_pd_control`（仅使能目标关节 + 串联上游/已锁定关节，其余保持失能；1.5 s 余弦斜坡接入；8 重实时护栏覆盖掉线/故障/过温/越限/超速/跟踪偏差卡限位/力矩堵转）。
  - 在 [`liquid_glass.js`](../digital_twin/ui/liquid_glass.js) 与 [`viser_app.py`](../digital_twin/ui/viser_app.py) 升级底部示波器支持 **虚线设定位置 (`q_des`) + 实线实际位置 (`q`)** 同色叠加与实时差值显示，新增 3D 鼠标拖拽柄（`TransformControls`）与完整 PD 调试侧栏；5/5 离线单测 + `node --check` + 0 emoji 全绿通过。
- **优化 `digital_twin/` 交互布局：左侧电机表原生支持多选曲线 + 右侧「快捷联调与紧急急停」顶部冻结**：
  - 将底部曲线中的电机多选抽屉移除并直接内嵌至左侧「20 电机实时状态」表（[`liquid_glass.{html,css,js}`](../digital_twin/ui/liquid_glass.js)）：支持点击复选框或整行直接勾选/取消多颗电机、表头按当前通道分组全选、顶部显示已选数量与一键清空。
  - 在 [`liquid_glass.js`](../digital_twin/ui/liquid_glass.js) 与 [`liquid_glass.css`](../digital_twin/ui/liquid_glass.css) 为右侧栏「快捷联调与紧急急停」面板绑定 `data-pikachu-pinned="true"` 及 `position: sticky; top: 0`（并修正 Mantine ScrollArea 容器 `display: block` 避免 sticky 失效），滚动下方滑块或设零按键时急停与同步按钮始终冻结置顶；4/4 单测 + `node --check` 全通。
- **完成实机 20 颗达妙电机到数字孪生的方向对齐并新增 `digital_twin/configs/real2twin_mapping.yaml` 参数表**：
  - 按实机 `SYNC_MIRROR` 逐关节手掰结果，在 [`digital_twin/configs/real2twin_mapping.yaml`](../digital_twin/configs/real2twin_mapping.yaml) 固化全部 23-DoF 映射参数表（含索引、MJCF 名、总线/通道/CAN ID、执行器型号、URDF 轴、软硬限位、`direction`、`motor_zero_rad` 与 `sim_zero_offset_deg`）：**仅 `left_elbow` (`0x34/0xC4`) 为 `direction: +1`，其余 19 颗达妙电机均为 `direction: -1`**（3 颗舵机待接入实测）。
  - 在 [`twin_config.yaml`](../digital_twin/configs/twin_config.yaml)、[`hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 与 [`viser_app.py`](../digital_twin/ui/viser_app.py) 接入 `real2twin_mapping.yaml` 并支持界面「热重载标定」免重启生效；同步将 20 颗电机方向写入 [`02-real2sim-pace/configs/joint_calibration.yaml`](../02-real2sim-pace/configs/joint_calibration.yaml) 保持双仓一致。
  - `digital_twin` 4/4 + `02-real2sim-pace` 8/8 共 **12/12 单元测试全部通过**。
- **修复未接 IMU 时 `hipnuc-imu-rx` 线程报错并补全串口断连保护（`BUG-025`）**：
  - 在 [`digital_twin/core/imu_driver.py`](../digital_twin/core/imu_driver.py) 修正官方 `Decoder.feed(chunk)` 调用签名（移除多余 `received_time_ns` 参数）；取消 `_resolve_port()` 在 `/dev/usb_imu` 缺失时擅自打开无关 `/dev/ttyUSB0` / `/dev/ttyACM0` 的行为；为整个 `_run_loop()` 加上完整 `try/except` 异常隔离、乱码忽略、2 s 无有效帧检测及 1.5 s 断流超时保护。
  - 在 [`viser_app.py`](../digital_twin/ui/viser_app.py) 与 [`liquid_glass.css`](../digital_twin/ui/liquid_glass.css) 将「电机一键设零」的 4 组 20 颗电机按钮重排为每行 2 键的多行竖向布局（单颗尾项独立成键），彻底解决单行 5~6 键被裁切的问题；4/4 单测通过。
  - 在 [`digital_twin/core/mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 将 `ON_GROUND` 默认切为纯运动学稳定地面站立（`enable_ground_physics=False`）：自动将最低脚底精确贴合 `z=0.000`、锁定直立姿态不打滑不倾倒（后续 Stage 04 接入平衡策略后再开启物理仿真）；4/4 单测通过。
  - 在 [`digital_twin/tests/test_digital_twin.py`](../digital_twin/tests/test_digital_twin.py) 新增缺失串口与乱码+HI91 混合帧回归校验，4/4 PASS；同时修正 [`viser_app.py`](../digital_twin/ui/viser_app.py) 启动日志改用 `self.server.get_port()` 打印实际顺延端口，避免与默认 `8080` 显示不一致。
- **校准 2 条竖直吊绳至手臂后方横轴、将 20 电机实时监看迁移至左侧状态栏并全面清理 UI emoji**：
  - 在 [`hanging_rig.py`](../digital_twin/ui/hanging_rig.py) 将 4 条斜绳改为手臂后方横轴（`local x=-0.005, z=+0.166`）两侧垂直上拉的 **2 条竖直吊绳**（`|y|=0.178 m` → 吊钩 `|y|=0.180 m`，偏角 `0.3°`，距头部最宽处 `±0.161 m` 留出 `17 mm+` 净空、零干涉）。
  - 将 20 电机实时状态表从右侧栏迁移至左侧 Apple Liquid Glass 悬浮状态栏（[`liquid_glass.{html,css,js}`](../digital_twin/ui/liquid_glass.js)），采用纯 CSS 状态指示灯、5 档分通道切换与可折叠表格，18 Hz 原地更新无闪烁。
  - 彻底清理 `digital_twin/` 全部 UI 与状态文案中的 emoji（自动化巡检 `Emoji hits: 0`）；4/4 单测 + `node --check` 全部通过。
- **修复移位机离地/脱节问题（`BUG-024`）并恢复机器人多色部位配色**：
  - 根治 `ViserMujocoScene` 默认 `camera_tracking_enabled=True` 将地面与机器人整体下移 `-0.65 m` 导致移位机浮空、吊绳/双后杆悬在机器人上方的根因：在 [`viser_app.py`](../digital_twin/ui/viser_app.py) 关闭 `camera_tracking_enabled` 并把 `scene._scene_offset` 同步给 [`hanging_rig.py`](../digital_twin/ui/hanging_rig.py)；同时吊绳与双后杆改按实际几何长度生成（避免 `GlbHandle.scale` 非均匀缩放失效），现移位机四轮严丝合缝贴地 `z=0`、机器人悬空 `z=0.65` 与吊绳/双后支撑杆精准衔接。
  - 在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 恢复多色部位配色（皮卡丘黄躯干/头 + 橙尾 + 左蓝/右青四肢），保留 `mjlab/sim2sim` 无限蓝色棋盘格、主光阴影与 `SkyboxControls`；4/4 单测全绿通过。
- **对齐 `mjlab/sim2sim` 原生场景质感，集成悬空移位机/吊绳/后方双硬支撑杆，并将底部实时曲线改为默认折叠**：
  - 严格对齐 `mjlab_pikachu/src/mjlab/{scene/scene.xml,terrains/terrain_entity.py,viewer/viser/skybox.py}`：在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 改回无限延伸蓝色棋盘格平面（`size="0 0 0.05"`、`texrepeat="4 4"`、`markrgb="0.8 0.8 0.8"`）、`sun` 平行主光实时阴影与原版 V038 哑光 CAD 材质，并在 [`viser_app.py`](../digital_twin/ui/viser_app.py) 直接接入 `mjlab` 官方 `SkyboxControls`（兼容本地 `skybox/field-skyboxes` 摄影天空与地面投影）。
  - 从 `/home/finnox/Pikachu/disneyRobotURDF/URDF/disney_robot_BDX` 复制移位机 5 个 STL 网格（总计 `1.2 MB`）及 `liftingMachine.xml` 至 [`digital_twin/assets/lifting_machine/`](../digital_twin/assets/lifting_machine/)；新增 [`digital_twin/ui/hanging_rig.py`](../digital_twin/ui/hanging_rig.py) 精确装配移位机、4 条顶部吊绳及 `base_link` 后背至移位机横梁的 **2 根硬质支撑杆**（纯视觉无碰撞，悬空模式自动显示并随 `base_link` 动态更新，`ON_GROUND` 自动隐藏）。
  - 将底部多参数实时曲线示波器改为默认折叠状态（[`liquid_glass.html`](../digital_twin/ui/liquid_glass.html)、[`liquid_glass.js`](../digital_twin/ui/liquid_glass.js)、[`viser_app.py`](../digital_twin/ui/viser_app.py)），左下角保留一键展开胶囊按钮；4/4 单元测试 + JS 语法校验全绿通过。
- **修复 `digital_twin/` 场景灯光（`BUG-023`），新增右侧栏 20 电机实时监看、底部多选叠加实时曲线与会话级多重确认一键设零（`0xFE`）**：
  - 修复灯光缺失（`BUG-023`）：在 [`mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 为 V038 注入 3 点影棚平行光（主光带地面阴影 + 补光 + 轮廓光）与 `<visual><headlight active="1"/>`，配合 [`viser_app.py`](../digital_twin/ui/viser_app.py) 深蓝渐变天幕，让 `MjlabViserScene` 完整渲染 3D 光影与阴影。
  - 在 [`hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 增加线程锁 `_bus_lock` 与 `set_motor_zero()`（严格先发 `2×0xFD` 失能 → `0xFE` 写入电机内部零点 → `0xCC` 复核回读），并完善 `MockHardwareMirror` 离线镜像验证。
  - 在 [`liquid_glass.{html,css,js}`](../digital_twin/ui/liquid_glass.js) 构建底部 **Apple Liquid Glass 实时多参数叠加曲线示波器**（High-DPI Canvas 18 Hz 刷新），支持多选勾选叠加 `q / dq / τ / T_mos / IMU` 与任意多颗电机、原始值/归一化 `0~100%` 切换、5~30 s 视窗、十字准星悬浮读数、暂停/清空/加高/收起，并与右侧栏曲线面板双向联动。
  - 在 [`viser_app.py`](../digital_twin/ui/viser_app.py) 升级右侧栏为 4 Hz 持续刷新的 **「📡 20 电机实时状态监看 (4通道)」**（支持按 4 通道筛选），并新增 **「🎯 电机一键设零 (0xFE · 会话多重确认)」**（纯内存会话态：默认锁定 → 须完成 ①勾选安全确认 → ②第 1 次确认 → ③最终解锁；解锁一次后本会话 20 颗电机均一键直设无需复审，重启自动重锁）。
  - 扩展 [`test_digital_twin.py`](../digital_twin/tests/test_digital_twin.py) 覆盖全部 4 项新功能与重启重锁校验，**4/4 PASS** 且 `node --check liquid_glass.js` 零错误。
- **升级 `digital_twin/` 快捷联调面板、硬件急停与 `mjlab` 蓝色棋盘格地面**：
  - 在 [`digital_twin/core/hardware_bridge.py`](../digital_twin/core/hardware_bridge.py) 新增 `scan_all_motors()`（3 轮 4 通道只读巡检，输出 20 颗电机逐颗在线状态/角度/温度及分通道统计）与 `emergency_stop_all(repeats=3)`（对双路 `USB2CANFD_D` 全部 20 颗电机连发 `3×0xFD` 硬件失能指令）。
  - 在 [`digital_twin/core/mjlab_backend.py`](../digital_twin/core/mjlab_backend.py) 将地面材质更换为与 `mjlab` 一致的经典蓝色棋盘格（`rgb1=0.2 0.3 0.4`, `rgb2=0.1 0.2 0.3`），并新增 `estop_active / trigger_estop / clear_estop` 安全联动状态。
  - 在 [`digital_twin/ui/viser_app.py`](../digital_twin/ui/viser_app.py) & [`liquid_glass.css`](../digital_twin/ui/liquid_glass.css) 顶栏置顶 `⚡ 快捷联调与紧急急停` 面板，集成苹果高亮红色急停按钮 `🛑 紧急急停 (连发 3×0xFD 失能)` 与 `🔍 电机在线检测 / ▶ 一键同步状态 / ⏹ 同步断连` 一键联调按钮组，并附带 `20 电机在线巡检明细 (4通道)` 逐颗诊断表；离线测试 4/4 全绿通过。
- **新增 `digital_twin/` 软硬件统一数字孪生中枢（mjlab 后端 + HiPNUC IMU + Apple Liquid Glass Viser UI）**：
  - 先按 Conventional Commits 干净提交前两轮改动（`edf51bc` Stage 02 PACE 工程、`3529c07` Stage 01 20 电机扫描与 udev 修正），并将 43 MB 第三方 `sensors/hipnuc-imu/products/` 加入 `.gitignore`。
  - 新增 [`digital_twin/`](../digital_twin/README.md) 统一标准数字孪生：`core/state_bus.py` 定义 23-DoF 标准契约；`core/imu_driver.py` 复用 `sensors/hipnuc-imu` 官方 `Decoder` + Linux 原生 `termios`（零 `pyserial` 依赖）实现 HiPNUC IMU 接入、安装旋转偏置与一键 Yaw 归零；`core/hardware_bridge.py` 实现 4 通道双 `USB2CANFD_D` 无力矩只读镜像与标定热重载；`core/mjlab_backend.py` & `core/experiment_hooks.py` 支持 `SYNC_MIRROR / IN_AIR / ON_GROUND / REPLAY` 四大模式热切换与统一 `TwinExperiment` 实验插件（内置安全 Chirp、单关节正弦与录包回放）；`ui/liquid_glass.{css,html,js}` & `ui/viser_app.py` 复刻并升级 `mjlab_pikachu` 的苹果液态玻璃 Viser 界面与悬浮遥测 HUD。
  - `digital_twin/tests/test_digital_twin.py` 4/4 全绿通过，`launch.py` 支持系统 `python3` 自动切换至 `mjlab_pikachu/.venv`。
- **新增整机 20 电机 4 通道失能/在线扫描脚本并校准双适配器序列号与 udev 映射**：
  - 按整机实际接线同步更新 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)（逐关节写入 `channel: 0/1`）、[`05-real-deploy/launch/99-pikachu-usb.rules`](../05-real-deploy/launch/99-pikachu-usb.rules)、[`01-motors/test/_common.py`](../01-motors/test/_common.py)、[`02-real2sim-pace/common/{config,hardware_io}.py`](../02-real2sim-pace/common/hardware_io.py) 与操作手册：`can_lower = B0CA927B448C54187977A7A4D8AA1E98`（`ch0` 左腿 / `ch1` 右腿），`can_upper = 987313FA003F94271B301410CE4E9CE7`（`ch0` 左臂 / `ch1` 右臂+头）。
  - 新增 [`01-motors/test/test_00_scan_robot.py`](../01-motors/test/test_00_scan_robot.py) 并在 [`01-motors/test/README.md`](../01-motors/test/README.md) 补充 Step 0 整机在线检测说明：全程绝不使能，支持 `0xFD` 失能+`0xCC` 探测、`--readonly` 纯只读、`--check-regs` 量程核对、`--watch` 手掰查线、自动 udev 序列号校验及未登记 CAN ID 异常帧捕获。
  - 实测两台 `USB2CANFD_D` 均已升级 V2 固件且 4 通道一次性全部打开成功，同时捕获系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 仍为旧对调映射待用户 `sudo cp` 刷新；14/14 离线测试全绿。
- **完整落盘 Stage 02 `02-real2sim-pace/` 工程、6 张高清示意图与现场安全操作手册（关闭 `BUG-022`）**：
  - 参考 `reference/pace-sim2real-mjlab` 与 `mjlab_pikachu/src/mjlab/sysid`，完成 [`02-real2sim-pace/`](../02-real2sim-pace/README.md) 全部模块：`configs/{pace_v038.yaml,joint_calibration.yaml}`、`common/{config,kinematics_map,safety_guard,trajectory,hardware_io}.py`、`calibration/{verify_calibration,calibrate_zero_and_dir}.py`、`excitation/{run_excitation,resample_to_pace}.py`、`pace_fit/run_pace_fit.py`、`evaluation/evaluate_run.py`、`export_to_mjlab/export_identified.py`。
  - 经 MuJoCo V038 FK 逐关节实测校验全部 23 个关节旋转轴与正方向（特别厘清右腿镜像反号、`arm_roll` 零位为水平平举 T-pose、头部防撞禁区）；实现统一 Motor↔URDF 双向换算、单限位偏置零点与双限位自动解算方向+零偏、开机零点合理性自检、标定门禁（`verified=false` 硬拒绝使能）、L0→L5 六级渐进安全测试与 8 重实时护栏（触发即 `3×0xFD` 急停）。
  - 同步更新 `configs/robot_topology.yaml` 的 23 关节 `mjcf_name`、真实舵机名（`head_yaw/tail_pitch/tail_yaw`）及 V038 STL 安全软限位（`BUG-022`），并在 `.gitignore` 忽略 `02-real2sim-pace/{datasets,pace_fit}/runs/`。
  - 新增 `02-real2sim-pace/scripts/generate_pace_diagrams.py`（结合 MuJoCo EGL 3D 渲染与 2x 超采样 PIL 矢量标注）生成 6 张高清示意图，编写详尽中文操作手册 [`02-real2sim-pace/docs/OPERATION_MANUAL.md`](../02-real2sim-pace/docs/OPERATION_MANUAL.md)。
  - 全链路离线测试（`test_pace_pipeline.py` 8 项 + `test_offline_dmcan_fd.py` 6 项 + L0 CLI 冒烟，含上游 `mjlab.sysid` 校验 `chirp_data.pt`）**14/14 全部通过**。
- **双路 `USB2CANFD_D` V2 固件实机首测通过（关闭 `BUG-021`）**：刷入 V2 固件后，单通道 `ch0` 挂载 3 颗异构电机（`0x11 DM4310P` + `0x12 DM4310` + `0x33 DM3507`）实测 `test_04_rate_benchmark.py` 达到发帧 `1550.6 Hz`、`mean=0.61 ms`、`P99=0.71 ms`、`max=0.75 ms`、有效回包 `1372 Hz`（跑满经典 CAN 1 Mbps 物理线速上限），已记录至 [`bench_log.md`](../01-motors/bench_id/bench_log.md)。
- **适配 2 台双路 `USB2CANFD_D` udev 与序列号映射**：实测两个物理口已插满两台 `USB2CANFD_D`（`1-2.1.4` `SN=987313FA003F94271B301410CE4E9CE7` → `can_lower`；`1-2.1.3` `SN=B0CA927B448C54187977A7A4D8AA1E98` → `can_upper`），按序列号更新 [`05-real-deploy/launch/99-pikachu-usb.rules`](../05-real-deploy/launch/99-pikachu-usb.rules) 与 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)（换口不漂移）；实测两台均需升级 V2 固件（`BUG-021`）。
- **定位新购 `USB2CANFD_D` 实机 `enable_channel` 失败根因（`BUG-021`）**：通过官方 `transport_check` 确认 USB 权限已就绪且能正常打开设备（`SN=B0CA927B448C54187977A7A4D8AA1E98`），但模块出厂固件为老版 **V1（`app v1.0.0.3`）**，与 `libdmcan v2.1.0`（要求 V2.0.0+ 固件）协议不兼容导致 `tx credit sync failed`；已在 `dmcan_bus.py` 增加早期 V1 固件检测与明确中文提示，待用户用达妙上位机升级至 V2 固件后复测。
- **双路 `USB2CANFD_D` (`34b7:6632`) 全面重构（`dmcan_fd/` + `01-motors/test/` + `01-motors/sysid_free/`）**：
  - 确认新到货模块为达妙双路 `USB2CANFD_D`（`34b7:6632`，`libdmcan.so v2.1.0`）；同步更新 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)（`can_lower -> ch0`, `can_upper -> ch1`）与 [`05-real-deploy/launch/99-pikachu-usb.rules`](../05-real-deploy/launch/99-pikachu-usb.rules)（加入 `34b7:6632 / 6877` 免 sudo 权限规则）。
  - 新增共享纯 Python 驱动 [`01-motors/dmcan_fd/dmcan_bus.py`](../01-motors/dmcan_fd/dmcan_bus.py)（ctypes 绑定 `libdmcan.so`），支持单/双通道同开、硬件微秒时间戳、低延迟档位、`dmcan_device_send_can_batch` 批量发送与自动跳过重复波特率重载等待。
  - 重构 [`01-motors/test/`](../01-motors/test/README.md) 全部 4 个测试脚本与 `_common.py`：默认走双路 `USB2CANFD_D`，从 SSOT 加载全机 20 颗电机与默认通道（支持 `--channel auto/0/1`、`--motor all/legs/upper/full`、`--canfd` 与 `--backend serial` 回退），表格新增 `CH` 列并新增 `--list-devices` 设备与权限探测。
  - 重构 [`01-motors/sysid_free/`](../01-motors/sysid_free/README.md)（`hardware.py`、`workbench.py`、`run.py`、`web/app.js`）：支持 `dmcan://0/ch0` / `dmcan://0/ch1` 双通道枚举、扫描、只读检查、监测与采集（原始 JSONL 附带硬件 `hw_timestamp_us`），保留老串口兼容。
  - 新增 `01-motors/test/test_offline_dmcan_fd.py` 与 `sysid_free` 双通道端到端离线测试，总计 **33/33 项单元测试全部通过**。

### `2026-12-17`
- **修复实机激励过小不转（`BUG-020`）并校准 2.5K/1080p UI 尺寸**：查验 `0x11 DM4310P` 首次实机采集录包（481.4 Hz、100% 零丢包、使能/失能全通），定位电机不动根因为旧 `bench.yaml` 的 `kp=1.0, amp=0.02 rad` 仅产生 `0.027 N·m`，无法克服 10:1 减速静摩擦；同步调升三型号 `bench.yaml` 增益/摆幅/限幅（`±11.5°~±23°`）、更新 `manifest.csv`、前端加入 `摆幅/Kp/Kd` 快捷微调和低位移告警，并将单页 UI 调整至适中桌面比例（`14.5–15.5px`、`410–445px` 侧栏、高大图表区）。
- **空载辨识台重构为紧凑单页开发者工作台 (`01-motors/sysid_free` API v2)**：按用户反馈彻底取消 5 步繁琐向导、表单/勾选/解锁弹窗与大屏字体放大畸变（`13px` 紧凑桌面布局、`48px` 顶栏、左 348px 控制栏 + 右侧实时曲线与遥测条）。默认启动直接可测（无需 `--allow-motion`，仅保留真实硬件故障 `>=0x8` 保护、物理幅值/温度限幅与 `Esc` 急停 3×0xFD）；默认「快速 4 条」+ 500 Hz，一键点选波形直接采集，支持「质检通过自动采纳」连采；新增 `api_rev=2` 检测防止误连未重启的旧版 `web.py` 进程。29/29 单测 + API v2 冒烟测试全部通过。
- **空载辨识 Web 服务端修复与人性化重构 (`01-motors/sysid_free`)**：根治实机无法标定的 4 类阻塞（`BUG-017`、`BUG-019`）：① 兼容达妙固件 `D[0]=(state<<4)|SlaveID` 高四位叠加（`0x11/12` 为 `0x1`、`0x33` 为 `0x3`，仅 `>=0x8` 判真实故障），使能/失能握手与运行保护全线打通；② 支持出厂 `TIMEOUT=0` 显式勾选台架确认继续，网页第 2 步支持一键解锁/锁定运动（`--readonly` 可禁解锁）；③ 默认采样率改为普通 USB2CAN 最稳的 `500 Hz`，放宽 `0xFC` 握手至 `150 ms`、断联保护 `25 ms`、质检区分 P99 与偶发抖动；④ 全面优化交互：自动选中 USB2CAN、新增只读「扫描在线电机」、实时 30s 手掰监测、快捷「发送失能 (0xFD)」/「清除故障 (0xFB)」、自动按寄存器回填表单并本地记忆、支持「快速标定 4 条 / 标准首轮 9 条」进度路线条、免手打口令确认、安全停止保留会话、结果页一键复制 YAML。30/30 单元测试与 HTTP API 冒烟测试全部通过（无物理电机使能）。
- **实机连接与大屏诊断** · 三颗均已收到只读反馈，TIMEOUT 均为 0。原提示误把所有非零状态都归为故障，现可查看单次读数，保留监测与运动拦截。新增串口旁「连接电机」和待连接反馈。浏览器按截图可用宽度验证 11/A1，4 项定向测试通过。未执行运动及寄存器写入。
- **空载辨识加速与报告** · RTX 4060 并行计算单轴残差，CPU 调参与 MuJoCo 复核。500 Hz 模拟 B/P1/V 完整 0–12 ms 搜索找回 3 ms，含报告 729.10 s → 15.01 s。工作台增加模拟直达、进度和剩余时间，处理 8765 重复启动。报告支持曲线联动、拖选、图例、候选比较、扫频和误差表。额外 B/L 合成扫频 13 个窗口，6 项定向测试通过，无实机使能。
- **空载辨识网页** · 新增本机五步工作台、只读监测和单次手动确认，红色急停与 Esc 共用停止请求。首轮含 D1，完整矩阵可直接预览。README 改成上手指南，原详细说明移到 CLI.md。12 项网页与 5 项采集器定向检查通过，1000 Hz 首轮模拟 9 条通过，500 Hz 缩小延迟网格完成拟合导出。未执行真机运动，11/A1 回包与现场安全保护待核实。
- **对齐头部防干涉软限位（兼容旧模型）**：核查 `mjlab_pikachu` 全量 V038 动作库确认四足爬行需 `head_pitch` 抬头至 `-42.75°~-45°`（且真实 STL 实测 `-45°` 有 `15.7 mm` 净空），决定保持上游训练 XML 不动，改为在 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml) 与 [`configs/deploy/deploy_safety.yaml`](../configs/deploy/deploy_safety.yaml) 的部署钳位层对齐锁定 `head_pitch: [-0.7854, 0.1745]`（`[-45°, +10°]`）与 `head_roll: [-0.1745, 0.2094]`（`[-10°, +12°]`）。
- **V038 3D 运动范围残影与全身随机运动干涉专题报告**：新增 `mjlab_pikachu/src/mjlab/sysid/render_rom.py`（MuJoCo EGL 离屏渲染 + 浅色半透明残影合成 + OpenGL 相机矩阵精确 3D 碰撞点投影）；完成 2,400 组蒙特卡洛全身随机姿态真实 STL 扫描（XML 满限位碰撞率 `82.7%` → 1D 安全框 `9.5%` → 推荐 Chirp 扫频框 **`0.0%`，最小净空 `7.11 mm`**），生成 4 张高清 3D 残影/热点图并归档完整原理解析文档至 [`docs/v038_rom_and_interference.md`](v038_rom_and_interference.md)。
- **整理 `mjlab.sysid` 模块 + 解决头部自干涉 + 归档全景可视化报告**：将 `mjlab_pikachu` 中的 `src/mjlab/pace/` 整理迁移至 `src/mjlab/sysid/`（提交 `8194305` @ `exp/pikachu-v038-pace-e01-fixed-base-20261217`）；新增 `STLInterferenceChecker` 对 234 对真实凹面 STL 网格做 1D/2D 净空扫描，彻底定位并修复 `BUG-010`（`head_pitch` 限 `[-35°,+10°]`、`head_roll` 限 `[-10°,+12°]`、双臂下摆 `±30°`、双腿微外展 `±5°`），实测全机 23 关节同时扫频最小净空 **`7.50 mm`**（`pytest` 6/6 全通过）；在 `src/mjlab/sysid/report/` 归档完整中文可视化报告、7 张高清图表与 23 关节安全参数/力矩/速度总表。
- **单电机空载辨识流程**：新增 `sysid_free/{run.py,experiment.py,hardware.py,report.py}`、现场安全记录模板与完整中文运行文档；以现有候选波形/CPU MuJoCo 拟合器为基础，实现单次手动使能、主机真实 TX/RX 分时记录、协议量化反解、逐帧保护、异常失能及确认、原始记录与人工批准副本分离、三先验对照和独立 V 验证、HTML/PNG/CSV 与有效扫频窗口分析。10 项定向离线检查及三型号参考合成恢复通过；浏览器已验证图表放大和鼠标读数。完整含噪 B/P1/V 合成闭环找回 3 ms 延迟，V RMSE `1.03175e-5 rad`；修复 CSV 字段并集导出（`BUG-009`）。实机实验尚待现场执行。
- **Pikachu V038 固定基座 PACE 仿真闭环验证**：参考 `reference/pace-sim2real-mjlab`，在 `mjlab_pikachu` 独立分支 `exp/pikachu-v038-pace-e01-fixed-base-20261217` 新增零额外依赖的 `src/mjlab/pace/` 模块（支持 `legs_10 / arms_head_10 / servos_3 / all_23` 与 `torque / command` 双延迟模式）及 `tests/test_pace_v038.py`；解决 V038 固定基座 STL 虚假接触导致的 `nefc overflow`（`BUG-007`）；在 RTX 4060 上跑通 128 并行环境 `legs_10` 合成参数恢复与跨增益验证（`RMSE = 0.00454 rad`），并在本仓 `.gitignore` 忽略 `reference/` 保持仓库轻量化。
- **终端表格格式化与累计参数文档规范**：重构 `01-motors/test/` 全部 4 个脚本的终端输出为「一电机一行、按参数类别分栏且中英文等宽对齐」的表格（`_common.py` 新增 `render_table` / `MotorEntry`）；在 `01-motors/README.md` 与 `01-motors/test/README.md` 中改为**累计保留全部已接入电机（`11`/`12`/`33`）的详细测试参数与单测/联测命令**（新增电机只追加不删旧项）。
- **3 电机异构测试扩展**：将新接入的 `0x33/0xC3 (left_arm_yaw, DM3507, 12.566/50/5)` 加入 `01-motors/test/` 全部 4 个测试脚本（默认 `--motor all` 支持三颗联测，保留 `--motor 11/12/33/both`），为小惯量 `DM3507` 增加自动柔和默认增益保护，并通过 3 电机异构模拟串口回归测试。
- **架构与仓管**：搭建 `pikachu_sim2real` 5 阶段目录骨架、`configs/` 23-DoF 单一真源配置、4 张定制高清架构配图、`.gitignore` 轻量化外链策略（待提交体积从 1.35 GB 降至 ~5 MB）及 [`docs/git_workflow.md`](git_workflow.md) 分支规范。
- **硬件对齐与审查**：审查上一代 `pikachu_deploy`，确认真实硬件为 **23-DoF（20 达妙电机 + 3 德晟 DSPower 舵机 + HiPNUC HI13 IMU，无外置减速比）**，迁移 `udev` 规则模板；发现 `dm-motor-sdk` 不兼容普通 USB2CAN。
- **驱动修复与实机首测**：收编 `01-motors/dm_control_python` 并修复 `BUG-001 ~ BUG-005`；完成 `0x12/0xA2` 单颗 MIT 正弦跟踪（`99.0 Hz`, `RMSE=0.0238 rad`）与 2 颗电机 `1202 Hz / 100%` 零丢包通信压测；因厂家确认普通单路模块无法带 10 颗电机，已采购双路 CAN 模块待次日实测。
- **交接机制**：建立本文档与根目录 [`AGENTS.md`](../AGENTS.md) 常驻规则，确保后续所有 Agent 持续追踪进度、测试数据与 Bug 台账。
