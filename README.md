# Pikachu Sim2Real

[![Python](https://img.shields.io/badge/Runtime-Python_First-blue.svg)](#stage-05真机-onnx-实时部署与遥测回流)
[![DoF](https://img.shields.io/badge/Actuators-20_DM_Motors_%2B_3_Servos_(23_DoF)-teal.svg)](#二硬件基线与-23-dof-总线拓扑)
[![Method](https://img.shields.io/badge/SysID-PACE_(IJRR_2026)-indigo.svg)](#stage-02pace-悬空激励与-real2sim-仿真对齐)
[![Remote](https://img.shields.io/badge/GitHub-Yueyuanh%2Fpikachu__sim2real-slate.svg)](https://github.com/Yueyuanh/pikachu_sim2real)

本仓库是 **Pikachu 23-DoF 人形机器人** 的专职 **Sim2Real 工程主仓**，覆盖从 **达妙电机 + 舵机底层标定 → PACE 悬空 Real2Sim 仿真对齐 → 上游 ONNX 契约校验 → 部署同源独立 MuJoCo 验收 → 真机 Python ONNX 全身闭环部署** 的端到端标准作业流程（SOP）。

> **实时进度与交接看板**：查看当前 Pipeline 跑到哪一步、全部实机测试结果与 Bug 台账，请直达 👉 [**`docs/HANDOVER.md`**](docs/HANDOVER.md)（配合根目录 [`AGENTS.md`](AGENTS.md) 常驻规则持续自动更新）。
>
> **双仓协作边界**
> - **上游训练仓**（`pikachu_playground/mjlab_pikachu`）：已完成初版全身 RL 策略训练与同仿真环境 Sim2Sim；后续接收本仓回灌的 PACE 校准物理参数进行重训，并向本仓交付 `policy.onnx`、`policy_meta.yaml` 与 MJCF 快照。
> - **本仓**（`pikachu_sim2real`）：专注真实硬件驱动（双路普通达妙 USB2CAN + 德晟 DSPower 舵机 + HiPNUC HI13 IMU）、物理辨识对齐、脱离训练框架的独立 ONNX 闭环验收与真机安全部署；首版采用 **Python（串口 USB2CAN 驱动 + `onnxruntime`）** 快速跑通，架构上保留后续升级 USB2CANFD / C++ 的清晰边界。

当前 PACE 操作入口：[`digital_twin/pace.py`](digital_twin/pace.py)，默认纯仿真；[先孪生、再现场采集的完整流程](02-real2sim-pace/docs/TWIN_FIRST_WORKFLOW.md)。

![孪生优先的 PACE 流程](docs/images/05_twin_first_pace.png)

---

## 一、全链路部署架构总览

![Pikachu 23-DoF 双仓协同 Sim2Real 全链路部署架构](docs/images/01_cross_repo_sim2real_pipeline.png)

### 仓库目录地图

```text
pikachu_sim2real/
├── README.md                         # 本文件：整体 Sim2Real 部署 SOP 与架构配图
├── .gitignore                        # 轻量化规则：排除 1.3GB 厂商大仓库、PDF 与原始录包
├── scripts/
│   ├── fetch_external_deps.sh        # 一键拉取达妙 SDK 与可选厂商资料（链接管理，不臃肿）
│   └── generate_docs_images.py       # 生成/更新 docs/images/ 中 4 张高清架构配图
├── docs/
│   ├── images/                       # 4 张定制架构与拓扑配图
│   ├── hardware/joint_ids.md         # 23-DoF 电机 CAN ID 与舵机接线参考表
│   ├── hardware/udev.md              # 4 路 USB 串口固定映射 udev 配置指南
│   ├── checklists/real_deploy_safety.md  # 真机上电与吊装首测安全检查表
│   ├── references/README.md          # PACE 论文与外部资料链接索引
│   └── git_workflow.md               # Git 分支命名、Commit 与 Tag 规范
├── configs/                          # 【全局单一真源 SSOT】贯穿 Stage 01 ~ 05
│   ├── robot_topology.yaml           # 23-DoF 拓扑、双路 USB2CANFD + 舵机映射、零点与方向
│   ├── actuators/nominal_actuators.yaml  # DM4310P / DM4310 / DM3507 标定电参数与 MIT 量程
│   ├── actuators/identified_pace.yaml    # Stage 02 PACE CMA-ES 辨识输出的物理参数
│   ├── configs/deploy/deploy_safety.yaml  # 50/150/50 Hz 频率、PD 增益与安全看门狗阈值
├── 01-motors/                        # Stage 01：达妙 SDK、空载标定截图、总线延迟与包络摸底
├── 02-real2sim-pace/                 # Stage 02：PACE 悬空 Chirp 激励、CMA-ES 拟合与参数回灌
├── 03-model-bridge/                  # Stage 03：接入 mjlab_pikachu 策略并校验 ONNX/关节契约
├── 04-sim2sim-onnx/                  # Stage 04：部署同源 policy_core + 原生 MuJoCo 独立验收
└── 05-real-deploy/                   # Stage 05：Python 23-DoF 真机实时运行、6 态 FSM 与黑匣子录包
```

---

## 二、硬件基线与 23-DoF 总线拓扑

![Pikachu 23-DoF 关节拓扑与双路 USB2CANFD 总线分配](docs/images/02_pikachu_23dof_topology.png)

### 执行器与总线配置摘要

- **总自由度**：**23 DoF（全身统一由策略联合控制，全关节无外置减速比）** = **20 颗达妙 PMSM 电机** + **3 颗德晟 DSPower 总线舵机**。
- **双路普通达妙 USB2CAN + 外设串口架构**（均通过 [`docs/hardware/udev.md`](docs/hardware/udev.md) 按物理 USB 口固定）：
  - `/dev/can_lower`（普通 USB2CAN #1，`921600`）：挂载 **腿部 10 颗电机**（左腿 `0x11~0x15 / 0xA1~0xA5`、右腿 `0x21~0x25 / 0xB1~0xB5`），目标稳定 **150~200 Hz**。
  - `/dev/can_upper`（普通 USB2CAN #2，`921600`）：挂载 **手臂 8 颗 + 头部 2 颗电机**（左臂 `0x31~0x34`、右臂 `0x41~0x44`、头部 `0x51~0x52`），目标稳定 **150~200 Hz**。
  - `/dev/ds_ttl`（德晟 DSPower 协议 v4.01，`115200`）：挂载 **3 颗舵机**（`servo_joint_1 ~ 3`，支持 `SYNC WRITE 0x83` 同步下发，具体关节名/ID 待补入 [`configs/robot_topology.yaml`](configs/robot_topology.yaml)）。
  - `/dev/usb_imu`（HiPNUC HI13，`115200`）：后台线程高频读取机身四元数（`wxyz`）与角速度。
- **三款达妙电机标定参数（已提取自 `01-motors/calibration/` 空载截图）**：

| 电机型号 | 数量 | 位置 | 相电阻 $R$ | 相电感 $L$ | 磁链 $\lambda$ | 减速比 | MIT 量程 (`PMAX / VMAX / TMAX`) |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **DM4310P** | 4 | `hip_pitch` (L/R), `arm_pitch` (L/R) | `584.65 mΩ` | `154.95 uH` | `0.004478 Wb` | `10:1` | `12.5 / 30 / 10` |
| **DM4310** | 14 | 其余腿/臂/头关节 | `639.78 mΩ` | `161.04 uH` | `0.004522 Wb` | `10:1` | `12.5 / 30 / 10` |
| **DM3507** | 2 | `arm_yaw` (L/R) | `1058.96 mΩ` | `240.93 uH` | `0.002841 Wb` | **`7:1`** | **`12.566 / 50 / 5`** ⚠️ |

> **关键防坑**：左右 `arm_yaw` 使用 `DM3507`，其 MIT 编解码幅值与减速比均与 `DM4310 / DM4310P` 不同，程序必须统一从 [`configs/actuators/nominal_actuators.yaml`](configs/actuators/nominal_actuators.yaml) 读取参数，严禁硬编码同一套 `PMAX/VMAX/TMAX`。

---

## 三、环境准备与外部依赖（轻量化链接管理）

为避免将 1.3 GB 厂商大仓与 39 MB 论文 PDF 塞入 Git 历史，所有外部依赖均已配置在 [`.gitignore`](.gitignore) 中并通过链接维护（详见 [`docs/references/README.md`](docs/references/README.md)）：

```bash
# 1. 克隆本仓库（内置修复后的普通 USB2CAN 驱动 01-motors/dm_control_python_v1）
git clone https://github.com/Yueyuanh/pikachu_sim2real.git
cd pikachu_sim2real

# 2.（可选）如需把 USB2CANFD SDK、上位机工具与三款电机 3D/手册一并拉到本地（约 1.26 GB）
bash scripts/fetch_external_deps.sh --all
```

常用外部直链：
- 普通 USB2CAN 驱动上游参考：[cmjang/DM_Control_Python](https://github.com/cmjang/DM_Control_Python)（本仓 [`01-motors/dm_control_python_v1`](01-motors/dm_control_python_v1) 已修复 5 处隐患并直接收编追踪）
- 达妙 USB2CANFD 分层 SDK（协议与未来升级参考）：[dmBots/dm-motor-sdk](https://github.com/dmBots/dm-motor-sdk)
- 达妙上位机调试软件：[dmBots/motor-debugging-tool](https://github.com/dmBots/motor-debugging-tool)
- 电机规格与 3D 模型：[DM-J4310P-2EC](https://github.com/dmBots/DM-J4310P-2EC) · [DM-J4310-2EC](https://github.com/dmBots/DM-J4310-2EC) · [DM-J3507-2EC](https://github.com/dmBots/DM-J3507-2EC)
- PACE 理论论文：[arXiv:2509.06342](https://arxiv.org/abs/2509.06342)（IJRR 2026, DOI `10.1177/02783649261459628`）

---

## 四、5 阶段端到端 Sim2Real 标准作业流程（SOP）

### Stage 01：电机底层通信、零点标定与总线摸底（`01-motors/`）

1. **安装 udev 固定串口规则**：按 [`docs/hardware/udev.md`](docs/hardware/udev.md) 将 [`05-real-deploy/launch/99-pikachu-usb.rules`](05-real-deploy/launch/99-pikachu-usb.rules) 绑定到本机真实 USB 物理口，固化 `/dev/can_lower`（腿 10 电机）、`/dev/can_upper`（臂头 10 电机）、`/dev/ds_ttl`（3 舵机）、`/dev/usb_imu`（HI13 IMU），同时确认两条 10 节点 CAN 总线末端已启用 `120 Ω` 终端电阻。
2. **全总线帧率与往返延迟实测**：在 `01-motors/bench_id/` 中用修复后的线程安全双总线串口驱动轮询 10+10 颗达妙电机 + 3 颗德晟舵机，记录实际可达频率（目标 CAN **150~200 Hz**、舵机 **50 Hz**）、丢包率与往返延迟分布，确认 `KT_OUT` 与 MIT 量程一致。
3. **23-DoF 零点与正方向逐关节核验**：微幅点动全部 23 个关节，把每个关节的 `direction (+1/-1)`、`zero_offset_rad` 与 `soft_limit_rad` 实测填入 `configs/robot_topology.yaml`。
4. **PMSM 饱和包络初算**：基于 `configs/actuators/nominal_actuators.yaml` 中的 $(R, L, \lambda, n)$ 和实机母线电压计算三款电机的转矩-转速包络曲线。

- **阶段验收标准**：20 颗电机 + 3 颗舵机 100% 稳定在线无报错；双路 CAN 实际帧率与延迟基线已记录；23 关节零点与 MJCF 正方向核验无误。

---

### Stage 02：PACE 悬空激励与 Real2Sim 仿真对齐（`02-real2sim-pace/`）

![PACE 悬空 Chirp 激励与 Real2Sim 系统辨识闭环](docs/images/03_pace_real2sim_loop.png)

PACE 工作台 L3/L4 默认用 1.0× Kp 录制一组 20 秒训练数据，可选 20–60 秒。步骤 5 支持一至两组历史录包独立验证，逐包按录制时的 PD 回放，每个关节取各包中较大的 RMSE 验收。L2 保留短时低增益试跑。

网页工作台的「采集训练集」和「采集验证集」都只让所选关节从实测角慢速移至扫频中性位，再保持并扫频。采集时不自动扫描 STL。步骤 2 可手动检查从中性位开始的训练扫频，实际进位和扫频路径需现场确认。实机命令行采集仍执行 STL 检查。

1. **真机悬空安全激励（`excitation/`）**：将机器人牢固固定在悬空工装上，按肢体分组（腿 10 / 臂 8 / 头 2）下发 Chirp 扫频指令（从 0.2 Hz 起，头部最高 1.5 Hz，四肢 L3 最高 2 Hz、L4 最高 2.5 Hz），以高频同步录制 $(q_{cmd}, q_{real}, \dot{q}_{real}, \tau_{est}, T_{mos}, t)$ 存入 `datasets/`。
2. **同源 MuJoCo 复放 + CMA-ES 拟合（`pace_fit/`）**：直接加载 `mjlab_pikachu` 导出的同一套 MJCF（固定基座），复放完全相同的 Chirp 轨迹，运行 CMA-ES 优化最小白盒参数集：
   - 20 颗达妙电机：电枢惯量 $J_a$、粘滞阻尼 $d$、库伦干摩擦 $f_c$、通信/控制延迟 $\Delta t$、编码器零偏 $q_{bias}$；
   - 3 颗舵机：等效位置响应带宽、限速与串口通信延迟。
3. **相图与跨增益验收（`evaluation/`）**：绘制 Sim vs Real 时域跟踪对比曲线和 $\Delta q - \Delta \dot{q}$ 相图，并用**未参与拟合的另一组 $(K_p, K_d)$ 增益**做泛化验证。
4. **回灌上游重训（`export_to_mjlab/`）**：把拟合结果写入 [`configs/actuators/identified_pace.yaml`](configs/actuators/identified_pace.yaml)，并打包输出校准参数 patch 给 `pikachu_playground/mjlab_pikachu` 重训对齐后的 RL 策略。

- **阶段验收标准**：各关节时域曲线无明显相位滞后；$\Delta q - \Delta \dot{q}$ 相图显著收敛于原点附近；跨增益验证 RMSE 达标；完成回灌并打 Tag（如 `sysid-v1.0`）。

---

### Stage 03：上游策略接入与 ONNX 契约校验（`03-model-bridge/`）

1. **导入标准化策略包**：将 `mjlab_pikachu`（初版或 PACE 重训版）导出的 `policy.onnx`、`policy_meta.yaml` 与对应 `scene.xml` 快照放入 `03-model-bridge/imported/<version>/`。
2. **执行自动化契约检查**：运行 `03-model-bridge/verify_contract.py`，强制核验：
   - ONNX 输入/输出张量维度是否与 23-DoF 观测/动作定义严格匹配；
   - `mjlab` 训练关节序与 `configs/robot_topology.yaml` 的 23 关节映射置换表是否双射无遗漏；
   - `default_pos_rad`、`action_scale`、`Kp/Kd`、控制频率（50 Hz）与 IMU 四元数格式（`wxyz`）是否与上游完全一致。

- **阶段验收标准**：契约脚本零报错通过，生成锁定的部署元信息。

---

### Stage 04：部署同源的独立 MuJoCo + ONNX 闭环验收（`04-sim2sim-onnx/`）

> **为什么在 `mjlab_pikachu` 做过同环境 Sim2Sim 后仍必须过这一关？**
> 本阶段彻底脱离 `mjlab` 训练代码，直接调用与真机 **100% 共享的 `04-sim2sim-onnx/policy_core/`**（观测拼接、23 关节置换、ONNX Runtime 推理、动作缩放与软限位饱和），去驱动注入了 Stage 02 真实通信延迟、摩擦与 3 舵机带宽的原生 MuJoCo。它专门拦截跨框架移植中最致命的纯工程 Bug（索引错位、四元数序反了、重力投影符号错、历史帧拼接方向错）。

- **阶段验收标准**：在带真实延迟/摩擦/舵机限速的原生 MuJoCo 中稳定完成站立、变速跟踪与外力推搡恢复。**未通过本关严禁上真机通电。**

---

### Stage 05：真机 ONNX 实时部署与遥测回流（`05-real-deploy/`）

![部署同源 Python ONNX 实时架构与 6 态安全状态机](docs/images/04_onnx_deploy_and_fsm.png)

1. **先用 Python 跑通全链路**：
   - 策略主线程（`50 Hz`）：直接复用 `04-sim2sim-onnx/policy_core/` 完成观测拼接与 ONNX Runtime 推理；
   - 下肢总线线程（`150~200 Hz`）：通过重构后的串口 USB2CAN 驱动控制 `/dev/can_lower`（腿部 10 电机 MIT 控制，30B/16B 帧）；
   - 上肢+头部总线线程（`150~200 Hz`）：并发控制 `/dev/can_upper`（手臂 8 + 头部 2 电机 MIT 控制）；
   - 舵机总线线程（`50 Hz`）：通过德晟 `DSPower` v4.01（`/dev/ds_ttl`）`SYNC WRITE 0x83` 同步刷新 3 颗舵机目标位置并回读状态；
   - IMU 与黑匣子录包线程：通过 HiPNUC HI13（`/dev/usb_imu`）高频采样姿态与角速度，全程录制 `telemetry/` 用于离线对比。
2. **严格执行 6 态安全 FSM 与上机检查表**：
   - 按 [`docs/checklists/real_deploy_safety.md`](docs/checklists/real_deploy_safety.md) 逐项打勾，依次经过 `IDLE → ZERO_CHECK → DAMPING → STAND_UP → RL_POLICY`，并提前验证 `E_STOP` 急停链路；
   - 首次吊装上机将 `initial_torque_scale` 设为 `0.5`，确认动作方向与幅值无误后再逐步放开至 `1.0` 并缓慢放绳落地。
3. **实机数据回流迭代**：将真机录包与 MuJoCo 仿真逐帧对比，若发现新的动态差距（如负载下摩擦变化、舵机滞后或脚底滑移），回流至 Stage 02 精调参数进入下一轮迭代。

---

## 五、Git 分支与协作规范（速查）

完整规则见 [`docs/git_workflow.md`](docs/git_workflow.md)，日常开发请严格遵守以下命名以保持仓库整洁：

| 分支前缀 | 适用场景 | 命名示例 |
| :--- | :--- | :--- |
| `main` | 稳定主干（禁止直接 force push） | `main` |
| `feat/` | 新模块/脚本/驱动开发 | `feat/01-can-latency-bench`, `feat/05-servo-driver` |
| `sysid/` | 电机/悬空激励与 PACE 辨识迭代 | `sysid/202612-full23-pace-v1` |
| `deploy/` | 策略接入、Sim2Sim 验收与真机调试 | `deploy/v0.1-stand-23dof` |
| `fix/` | Bug 修复与硬件参数修正 | `fix/01-dm3507-mit-scale`, `fix/04-quat-wxyz` |
| `docs/` | 文档、SOP、安全清单与配图更新 | `docs/sim2real-sop` |
| `chore/` | 配置整理、依赖链接与工具维护 | `chore/bump-dm-sdk` |
| `exp/` | 临时探索分支（**7 天内必须转正或删除**） | `exp/test-canfd-rate` |

- **Commit 规范**：`<type>(<scope>): <description>`，如 `feat(05-deploy): add python 23-dof fsm runner`。
- **里程碑 Tag**：辨识基线打 `sysid-v1.0`，可实机运行策略打 `deploy-v0.1`。
- **重绘配图**：修改完硬件拓扑或流程后，直接编辑 [`scripts/generate_docs_images.py`](scripts/generate_docs_images.py) 并运行 `python3 scripts/generate_docs_images.py` 即可同步刷新全部 4 张高清图。
