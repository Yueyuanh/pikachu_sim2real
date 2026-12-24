# Pikachu V038 真机部署方案与安全体系（PACE V3 可部署版）

> **更新日期**：`2026-12-24 (+08:00)`  
> **目标策略包**：[`03-model-bridge/imported/v038_pace_v3/`](../03-model-bridge/imported/v038_pace_v3/)（`pace-v3-20261223-bam-head-yaw-deployable`，**100% 纯本体感知 Actor + `head_yaw` 实机 BAM `m1` 参数**）  
> **配套文档**：[训练与验收报告](../docs/pace_v3_training_report.md) · [模型输入输出契约与 23 关节总表](../docs/pace_v3_model_io_contract.md) · [真机安全检查表](../docs/checklists/real_deploy_safety.md)

当前操作入口见[工作台手册](README.md)。管理员启动参数 `--root` 直达 L4，跳过分级向导和签章，仅保留实时设备检查、现场确认和运行保护。固件断联与手柄链路现场证据同样强制检查，见[安全修复](../docs/reviews/2026-12-24-stage05-fixes.md)。以下为常规路径。L0 离线演练，L1、L2 保持失能，L3、L4 仅允许现场人工操作。

---

## 零、上机前排雷与就绪状态

### ✅ 已解决

1. **特权观测阻塞（PACE V2 → PACE V3）**
   - 旧版 PACE V2 策略依赖 `base_lin_vel`、`stand_hold`、`motion_anchor_pos_b` 等实机无直接传感器的特权观测项，**已彻底解决**。
   - 新训并导出的 **`v038_pace_v3`** 4 个模型均为 **100% 纯本体感知可部署 Actor**（Critic 保留全部特权观测）：
     - **4090 R01 验收**：4/4 一次通过 V2.3 名义（seed 42 × 20 路）与 DR（seed 314 × 20 路）验收；
     - **Stage 03 契约校验**：[`verify_contract.py`](../03-model-bridge/verify_contract.py) → **PASS (19/19 checks)**（含纯本体断言与 BAM `head_yaw` 校验）；
     - **Stage 04 独立 MuJoCo Sim2Sim**（零 `mjlab`/`torch`，默认开启头部 `1.0°` 背隙）：`biped → transition_down → crawl → transition_up → biped` 四模型连续门控串联 1000 步（20 s），**零摔倒、零安全触发**。
   - 因此 **`05-real-deploy/` 不再需要 `state_estimator.py` 速度/位置估计器**，直接用确定性的轻量化 `obs_adapter.py` 将实机传感器打包为 `RobotState`。
2. **20 颗达妙电机方向真源统一**
   - 已将实机手掰对齐的 20 颗达妙电机 `direction`（仅 `left_elbow = +1`，其余 19 颗 `-1`）同步写回 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)，与 [`joint_calibration.yaml`](../02-real2sim-pace/configs/joint_calibration.yaml) 及 [`real2twin_mapping.yaml`](../digital_twin/configs/real2twin_mapping.yaml) **三源完全一致**（3 颗 DSPower 舵机仍保持待标定状态）。

### 上机前核查

1. **3 颗 DSPower 舵机尚未闭环标定（[BUG-077](../docs/handover/bug_tracker.md)）**
   - `head_yaw / tail_pitch / tail_yaw` 的 `verified_direction` 均为 `false`；[`dspower_calibration.yaml`](../digital_twin/configs/dspower_calibration.yaml) 仅录入了 `head_yaw`；
   - 本地 DS-R003E 规格书标称操作角度 `270° ± 10°`，而当前代码按 `4096 counts / 360°` 换算（若实装确为 270°，角度比例偏差约 33.3%）。
   - 实机只开放 `hold_zero`，舵机关闭扭矩，策略输入取默认角。其他模式仅供仿真。
2. **部署参数与现场反馈**
   - [部署配置](../configs/deploy/deploy_safety.yaml)指定底层 200 Hz、策略 50 Hz。失能反馈与从机 ID 重叠时停止验收，见 BUG-017。
   - 实际硬件为 **2 × 双路 `USB2CANFD_D`（4 通道，目标 `200~500 Hz`）**；实际训练增益与限幅**必须以 [`policy_meta.yaml`](../03-model-bridge/imported/v038_pace_v3/policy_meta.yaml) 为唯一真源**：
     - `DM4310 / DM4310P`（18 颗）：`kp = 8.709`, `kd = 0.554`, `effort_limit = 10.0 N·m`（MIT 量程 `12.5 / 30 / 10`）；
     - `DM3507`（2 颗，`left/right_arm_yaw`）：`kp = 11.650`, `kd = 0.742`, `effort_limit = 5.0 N·m`（MIT 量程 `12.566 / 50 / 5`）；
     - DSPower 模型仅用于仿真与对照，实机关闭扭矩。
3. **四足起姿越界（[BUG-055](../docs/handover/bug_tracker.md)）与 udev 规则核对**
   - `init_states.crawl` 中双肩 pitch、roll 及尾 pitch 共 5 处角度超出当前 STL 软防撞限位 `soft_limit_rad`，**首测必须锁定 `--mode biped-only`**，禁止在四足姿态冲突未修复前切换到 `crawl` / `transition_down`。
   - 需核验系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 已同步仓库 [`05-real-deploy/launch/99-pikachu-usb.rules`](launch/99-pikachu-usb.rules)（`/dev/dmcan_lower`、`/dev/dmcan_upper`、`/dev/ds_ttl`、`/dev/usb_imu`）。

> **已知性能备注（非阻塞）**：`biped V3 R01` 在 10 方向诊断中 8/8 平移方向与原地右转均 `20/20` 达标，仅原地左转均值 `+0.136 rad/s`（`5/20` 命中 `±50%` 诊断阈值 `0.15 rad/s`，但已接近 Pilot `+0.072 rad/s` 的 2 倍）。首测重点验证双足站立与低速直行/右转，如需更快原地左转可后续基于 `R01` 或预注册的 `hist5` 强化。

---

## 一、PACE V3 模型与实机传感器直连映射摘要

全部 4 个模型运行频率 **`50 Hz`（`dt = 0.02 s`）**，`history_length = 1`，四元数约定 **`wxyz`**，`EmpiricalNormalization` 已内置于 ONNX 图中（直接输入原始物理量 `float32`）。逐维定义与 23 关节完整 SSOT 参数表见 [`docs/pace_v3_model_io_contract.md`](../docs/pace_v3_model_io_contract.md)。

| 模型 | 权重 / 输入维度 | 观测项组成（全本体直连） | 实机数据来源 | 关键验收指标（V2.3） |
| :--- | :---: | :--- | :--- | :--- |
| **`biped.onnx`** | `R01 model_1500` / **`78D`** | `base_ang_vel(3)` + `projected_gravity(3)` + `joint_pos(23)` + `joint_vel(23)` + `actions(23)` + `command(3)` | HI13 IMU + 20 DM + 3 舵机 + 手柄 | 站漂 `1.69 mm`；`start_15` `0.163 m/s` / 偏航 `2.26°` / 侧移 `1.00 cm` / 停漂 `0.18 mm` |
| **`crawl.onnx`** | `R01 model_1750` / **`80D`** | 同上（**`base_ang_vel` 为 `heading` 系**）+ `crawl_phase(2)` | HI13 IMU + 20 DM + 3 舵机 + 手柄 + 50 Hz 内部步态时钟 | 站漂 `1.26 mm`；`start_15` `0.144 m/s` / 偏航 `0.51°` / 侧移 `0.22 cm`；10/10 全向 `20/20` |
| **`transition_down.onnx`** | `R01 model_1250` / **`124D`** | `command[ref_q,ref_qd](46)` + `motion_anchor_ori_b(6)` + `base_ang_vel(3)` + `joint_pos(23)` + `joint_vel(23)` + `actions(23)` | 本地 `.npz`（200 帧）+ 启动瞬间 IMU yaw 重锚定 + 本体反馈 | 名义/DR `20/20`；保持高 `0.2232/0.2234 m`（全面优于 V2） |
| **`transition_up.onnx`** | `R01 model_1500` / **`124D`** *(备选 `1999`)* | 同 `transition_down` | 本地 `.npz`（252 帧）+ 启动瞬间 IMU yaw 重锚定 + 本体反馈 | 名义/DR `20/20`；保持高 `0.2223/0.2222 m`（`1999` 为 `0.2250 m`） |

**两处容易踩坑的实机坐标细节**：
1. **`crawl` 前向轴不是 `+X`**：四足爬行时 `base_link` 俯仰约 `80°`，机体系 **`+Z` 朝前**，`projected_gravity ≈ [-0.985, 0, -0.174]`；必须通过 `policy_core/observations.py` 的 `crawl_heading_quat` 投影到水平面构建 heading 系角速度与指令。
2. **`transition` 无需世界位置**：`motion_anchor_ori_b` 仅使用**动作启动瞬间的 IMU yaw** 对参考轨迹做相对偏航重锚定，完全不依赖 `root_pos_w` 或外部动捕。

---

## 二、L0–L3 23-DoF 上机自检程序方案（`05-real-deploy/preflight/`）

常规路径为 **L0 → 连接并自动读取设备状态 → L3 → L4**。L1 IMU 对齐、L2 关节检查可任意排序，也可跳过其中一项或两项。两页之间切换或刷新设备状态会保留进度。L3 验收记录中，未完成的选做项目记为 `skipped: true`、`passed: false`。设备异常、已测失败项仍会拦截。L0–L2 保持失能。

### L0 · 离线真源与仿真契约对齐（无需上电）
- **复用 Stage 03 契约校验**：调用 [`verify_contract.py --bundle 03-model-bridge/imported/v038_pace_v3`](../03-model-bridge/verify_contract.py)（19/19 项：ONNX 哈希/维度、纯本体断言、BAM `head_yaw`、`scene.xml` 与 MIT 参数）。
- **四源交叉一致性核验**：比对 [`robot_topology.yaml`](../configs/robot_topology.yaml)、[`nominal_actuators.yaml`](../configs/actuators/nominal_actuators.yaml)、[`joint_calibration.yaml`](../02-real2sim-pace/configs/joint_calibration.yaml)、[`real2twin_mapping.yaml`](../digital_twin/configs/real2twin_mapping.yaml) 与 `v038_pace_v3/{scene.xml,policy_meta.yaml}`：
  - 核对 23 关节 `real_idx ↔ policy_idx` 双向映射、`direction` 与 `motor_zero_rad` 无冲突（冲突立即拦截，标红未验证项）；
  - 核对 MIT 量程红线：`DM3507`（`0x33/0xC3`, `0x43/0xD3`）严格 `12.566 / 50 / 5`（7:1），其余 18 颗 `DM4310/P` 严格 `12.5 / 30 / 10`（10:1），全机 `external_ratio = 1.0`；
  - **三级限位包含关系核验**：`soft_limit_rad ⊆ scene.xml jnt_range ⊆ 电机编码器量程`，并复用 [`kinematics_map.py`](../02-real2sim-pace/common/kinematics_map.py) 校验 `biped` 起姿全关节在软限位与防干涉包络内；
  - **udev 与设备节点检查**：核验 `/dev/dmcan_lower`（SN `B0CA..E98`）、`/dev/dmcan_upper`（SN `9873..CE7`）、`/dev/ds_ttl`、`/dev/usb_imu` 存在且与仓库规则一致。

### L1 · 连接时自动读取设备状态，IMU 对齐可选（全程失能）
- **20 颗达妙电机**（复用 [`dmcan_bus.py`](../01-motors/dmcan_fd/dmcan_bus.py) 与 [`verify_calibration.py`](../02-real2sim-pace/calibration/verify_calibration.py)）：
  - 4 通道并发扫描：20/20 在线、回包延迟与刷新率、错误码（兼容 [BUG-017](../docs/handover/bug_tracker.md) 高半字节 ID 叠加解码）、MOS/线圈温度；
  - 逐颗回读 MIT 模式、量程和 TIMEOUT，绑定本电机 SN、固件版本、单位及现场断链记录；换算值和实测停止时间均须 ≤100 ms，缺证据保持失能。
  - **开机零位防绕圈检查**：换算后的 `q_robot` 全部落在 `scene.xml` 物理限位 ±8° 内且无头部/臂/髋耦合干涉。
- **3 颗 DSPower 舵机**（复用 [`ds_bus.py`](../01-motors/dspower/ds_bus.py)）：
  - 按拓扑核对三个 ID、在线反馈、温度、电压、状态和扭矩关闭回读。
- **HiPNUC HI13 IMU 坐标系对齐**（复用 [`imu_driver.py`](../digital_twin/core/imu_driver.py)）：
  - 检查采样、四元数模长、陀螺数据有效性与静止重力模长。
  - 水平基准后按俯仰、横滚、偏航各 +30°、−30° 测量。目标与实时图使用相同视角，稳定后自动推进。

### L2 · 23 关节「方向 + 零位 + 限位」交互对齐（可选，全程无力矩）
通过工作台逐关节采集。确认回读已失能后操作，遇阻即停。
1. **串号/反接 + 正方向校验**：按 `scene.xml` `<axis>` 给出明确动作提示（标明左右镜像符号差异，例如 `left_knee` 屈膝为 `+`、`right_knee` 屈膝为 `-`）；手掰 `≥ 8°` 后确认**仅目标关节变化明显**（其他 22 关节 `< 1.5°`）且 `Δq_robot > 0`。
2. **软限位与行程**　采集软限位两个端点，禁止推到硬止挡。
   - 低、高端点各允许 3° 误差。超出范围时排查标定、阻挡或安装问题。
   - 双限位总跨度误差 `|span_meas - span_sim|`（捕捉装错齿/零偏漂移）；
   - 自然零位/站姿参考点误差在 `±0.03 rad (≈1.7°)` 内。
3. **DSPower 舵机角度比例实测（直击 BUG-077）**：断扭矩下在已知两点（如 `0°` 与 `±30°`）采集 `ticks` 差值，自动计算实测 `counts/deg` 并与 `4096/360`、`4096/270` 对比，一次性闭环方向与比例标定。

### L3 · 吊装有源微幅闭环方向 & 急停验证（人工二次确认后解锁）
> 仅在 L0 演练通过、设备状态正常、机身可靠吊装离地 10~20 cm、物理急停触手可及后，由现场人员手动执行。

1. **纯阻尼和软件急停**　现场确认后进纯阻尼。测试运行时接收请求至达妙失能回读和舵机关扭矩发令，要求小于 20 ms。机械停机独立验收。
2. **逐轴微动**　解除急停后重新确认。一次只使能一颗电机，按相位检查正负向跟随，监控估算及实测力矩。超限触发急停。结束失能后再测下一颗。
3. **吊装静态**　20 颗全部通过后再进纯阻尼，双足静态 3 秒到位，站姿 Kp ×0.5。保持吊装并在工作台验收，进入 L4 后按住 RB 手动接入原始增益策略。

---

## 三、`05-real-deploy/` 实时框架与四道防线安全架构

### 1. 设计原则：与 Stage 04 策略核心 100% 同源
- **直接复用** [`04-sim2sim-onnx/policy_core/`](../04-sim2sim-onnx/policy_core/)（`bundle.py`、`observations.py`、`gating.py`、`onnx_runner.py`、`safety.py`、`gamepad.py`），确保实机与 Sim2Sim 运行同一套纯本体观测构造、4 模型门控与安全策略代码，**零 `mjlab`/`torch` 依赖**。
- **直接复用**底层已验证驱动：[`dmcan_bus.py`](../01-motors/dmcan_fd/dmcan_bus.py)（4 通道 `USB2CANFD_D`）、[`imu_driver.py`](../digital_twin/core/imu_driver.py)（HiPNUC HI13）、[`ds_bus.py`](../01-motors/dspower/ds_bus.py)（补充 `SYNC WRITE 0x83` 批量写）。
- **单一参数源**：`kp/kd`、`default_joint_pos`、`action_scale`、`effort_limit` 直接由 [`v038_pace_v3/policy_meta.yaml`](../03-model-bridge/imported/v038_pace_v3/policy_meta.yaml) 提供；`deploy_safety.yaml` 仅保留通信超时、温度保护、软限位与吊装静态刚度等部署期安全阈值。

### 2. 目录结构规划
```text
05-real-deploy/
├── preflight/                     # L0~L3 自检程序与签章生成
│   ├── check_static_ssot.py       # L0 四源一致性 + V3 契约(19/19) + 限位包含 + udev
│   ├── check_hw_readonly.py       # L1 20 DM + 3 Servo + HI13 只读巡检与固件寄存器
│   ├── check_align_interactive.py # L2 无力矩 23 关节方向/限位/比例 + IMU 交互对齐
│   ├── rehearsal.py               # L0 吊装静态和落地行走自动演练
│   └── run_preflight.py           # CLI 离线检查、只读巡检、验收记录校验
├── runtime/
│   ├── config.py                  # 合并 topology + calibration + policy_meta + deploy_safety
│   ├── hardware_io.py             # 多总线实时 HAL（4路 CANFD + 独立 Servo/IMU 线程）
│   ├── obs_adapter.py             # 轻量确定性适配器（实机传感器直打包 -> V3 RobotState）
│   ├── control_loop.py            # 双频解耦实时调度（200~500 Hz 底层 + 50 Hz 策略）
│   └── main.py                    # CLI 实机仅允许只读监看
├── fsm/
│   ├── state_machine.py           # 7 态安全状态机（含柔接退场与 Deadman 门禁）
│   ├── safety_arbiter.py          # 底层硬安全仲裁器（200~500 Hz 发送前最后拦截）
│   └── watchdog.py                # 多路看门狗（线程心跳/总线超时/信号与异常兜底）
├── telemetry/
│   ├── blackbox.py                # 异步无阻塞高频日志（.npz，急停自动 flush）
│   └── replay_compare.py          # 真机日志导入 Stage 04 MuJoCo 做 Sim/Real 误差回放
└── launch/
    ├── 99-pikachu-usb.rules
    └── start_real.sh              # 启动门禁脚本（强校验 preflight_pass.json）
```

> 相比 V2 草案，移除了复杂易漂移的 `state_estimator.py`，替换为确定性、无状态的 **`obs_adapter.py`**，直接对接 `policy_core/observations.py`（含 `biped 78D`、`crawl 80D` heading 系转换及 `transition 124D` 本地 `.npz` yaw 重锚定）。

### 3. 解耦式双频多线程架构
```text
 [HI13 IMU 线程]     [DSPower 舵机线程]     [手柄/键盘输入线程]
  (独立串口读)        (50Hz 只读轮询,      (含 Deadman 扳机键
   ~200Hz 更新         不阻塞高速 CAN 环)      + 急停热键)
        \                     |                     /
         v                    v                    v
   +----------------------------------------------------+
   |       50 Hz 策略推理线程 (dt = 20 ms)               |
   |  obs_adapter -> policy_core.SafetyPolicy           |
   |  (GatedController + V3 4 ONNX) -> 双缓冲目标槽      |
   |  并刷新 policy_heartbeat_ts                         |
   +-------------------------+--------------------------+
                             | (最新目标 + 心跳戳)
                             v
   +----------------------------------------------------+
   |    200~500 Hz 底层控制与硬安全线程 (实时主环)        |
   |  1. 4 通道 USB2CANFD_D 并发收发 20 颗达妙电机       |
   |  2. Watchdog 检查 (CAN/IMU/Servo/策略/手柄心跳)     |
   |  3. SafetyArbiter 软限位/防撞/变率/MIT量程/温控故障  |
   |  4. FSM 输出 (DAMPING / 斜坡 STAND_UP / RL / E_STOP)|
   |  5. 异步推入 Blackbox 环形缓冲                       |
   +----------------------------------------------------+
```
- 推理与低层控制分线程，策略心跳超时触发保护阻尼。
- 使用单调时钟调度。实际延迟和频率需在现场测量。

### 4. 7 态安全状态机
```text
IDLE (0xFD只读) -> ZERO_CHECK (签章+开机姿态核验) -> DAMPING (kp=0, 纯阻尼安全港)
     -> STAND_UP (2.5~4.0s 低速 S 曲线插值+kp爬坡) -> RL_POLICY (目标平滑切入 + Deadman 持续按住)
                                                            |
          [策略软保护触发] ----------------------> +-> DAMPING_LATCHED (1.5×kd 柔接 1.5s 后 0xFD)
          [硬故障 / CAN断链 / 急停键 / 松开 RB] ----------------------> +-> E_STOP (立即 3×0xFD + 关舵机扭矩, 锁存)
```
- **关键启动开关**：
  - `--mode biped-only`（首测默认，屏蔽四足与过渡切换直至 [BUG-055](../docs/handover/bug_tracker.md) 修复）；
  - 实机与实机配置孪生锁定 `hold_zero`，三颗舵机保持失能。后退指令限制见 `runtime.biped_reverse_mps`。自动演练包含前进、后退、高速前进和三次停车。
  - 低刚度只用于 L3 吊装静态测试。RL 模型 Kp、Kd 与额定力矩范围固定 1.0 倍。
- 策略软保护先切 `DAMPING_LATCHED`，通信断链、硬件故障或人工急停直接进入 `E_STOP`。

### 5. 四道防线看门狗与硬件安全体系

| 防线 | 所在层 | 监控项与保护动作 |
| :--- | :--- | :--- |
| **第 1 道：策略安全围栏** | 50 Hz（复用 [`safety.py`](../04-sim2sim-onnx/policy_core/safety.py) + [`v038_pace_safety_guard.yaml`](../03-model-bridge/imported/v038_pace_v3/v038_pace_safety_guard.yaml)） | 姿态偏差（双足 `15°` 持续 `0.12 s` / 硬阈 `70°`；四足 `45°`）、角速度 `7/12 rad/s`、关节速 `20/30 rad/s`、跟踪误差 `1.0/2.0 rad`、力矩占比 `0.98/1.05×`、实测越界、NaN/Inf → `DAMPING_LATCHED` |
| **第 2 道：底层硬安全仲裁器** | 200~500 Hz（`fsm/safety_arbiter.py`，**不信任上层**） | ① 逐关节实际位置/一个控制周期速度外推/耦合姿态检查，并按 STL `soft_limit_rad` 硬钳位（含头部防撞 `head_pitch [-45°, +10°]`、`head_roll [-10°, +12°]`，见 [V038 干涉分析](../docs/v038_rom_and_interference.md)）；② 多关节耦合防干涉拦截；③ 目标角变化率限幅；④ MIT 量程强校验（严防 3507/4310 混用）；⑤ 温控/故障码（MOS `≥ 70°C`、转子 `≥ 80°C`、任意电机 `err >= 0x08` 立即锁存 `E_STOP`） |
| **第 3 道：软件多路看门狗** | 独立心跳 + OS 信号兜底（`fsm/watchdog.py`） | ① 策略心跳 `> 60 ms` → `DAMPING_LATCHED`；② 任一达妙 CAN `age > 40 ms` 或连续丢帧 `> 8` → `E_STOP`；③ IMU 接收时间超时 `> 50 ms`、重复设备时钟或原始字段无效 → `DAMPING_LATCHED`；④ 舵机超时 `> 100 ms` → 告警或降级；⑤ 手柄周期链路报告超时 `> 300 ms` / 松开 Deadman → `E_STOP`；⑥ `SIGINT/SIGTERM` + `atexit` + `try/finally` 退出前强制 **`3× 0xFD` + 关舵机扭矩** |
| **第 4 道：固件看门狗 + 物理保护** | 电机固件 + 现场硬件 | ① 连接时自动核验每颗达妙固件 `TIMEOUT` 寄存器状态，防上位机死机/拔线；② 现场强制执行 [真机安全检查表](../docs/checklists/real_deploy_safety.md)（吊架承重 + 触手可及物理急停开关） |

---

## 四、分阶段实施与首测里程碑

| 阶段 | 核心交付 | 放行门槛 |
| :--- | :--- | :--- |
| **P1 · 真源清理与 L0** | 更新 `deploy_safety.yaml`（移除过期 PD/150Hz）、完成 `preflight/check_static_ssot.py` + udev 核验（`robot_topology.yaml` 20 DM 方向已统一） | 离线单元测试与 `verify_contract.py`（19/19）全 PASS |
| **P2 · L1 / L2 自检** | 完成 `check_hw_readonly.py`、`check_align_interactive.py`（含 DSPower BUG-077 比例实测与 HI13 轴向对齐） | 连接自动读取设备状态，人工对齐可选，异常拦截 |
| **P3 · 运行时与离线 Mock** | 完成 `obs_adapter.py`、双频 `control_loop.py`、7 态 FSM、`safety_arbiter.py`、`watchdog.py`、`blackbox.py` | 离线 Mock 全链路（含故障注入：断线/超时/死锁/急停）单测全 PASS |
| **P4 · L3 吊装首测** | 工作台纯阻尼、测急停、逐轴微动、低刚度静态验收 | 20/20 单轴方向 + 软件失能确认小于 20 ms + 吊装零异常 |
| **P5 · 落地与日志回放** | 落地保护绳双足站立/低速走 → 日志 `.npz` 回放对比 Stage 04 MuJoCo 误差 | 修复 BUG-055/077 后再放开四足与过渡模式 |

---

## 五、现场放行范围

使用本机工作台和手柄。数字孪生仅接收仿真或镜像。保留独立物理急停、吊架和现场监护。未经现场验收禁止落地。详见[检查表](../docs/checklists/real_deploy_safety.md)。
