# Pikachu V038 真机部署方案与安全体系（PACE V3 可部署版）

> **更新日期**：`2026-12-24 (+08:00)`  
> **目标策略包**：[`03-model-bridge/imported/v038_pace_v3/`](../03-model-bridge/imported/v038_pace_v3/)（`pace-v3-20261223-bam-head-yaw-deployable`，**100% 纯本体感知 Actor + `head_yaw` 实机 BAM `m1` 参数**）  
> **配套文档**：[训练与验收报告](../docs/pace_v3_training_report.md) · [模型输入输出契约与 23 关节总表](../docs/pace_v3_model_io_contract.md) · [真机安全检查表](../docs/checklists/real_deploy_safety.md)

本文档汇总**最新排雷状态**、**PACE V3 实机传感器直连映射**、**L0–L3 23-DoF 上机自检程序**与 **`05-real-deploy/` 实时部署及四道防线看门狗架构**。确认第 5 节的剩余 2 个落地选项后，即可按里程碑开始编码（L0–L2 全程断力矩，严禁自动给物理电机上电或使能）。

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

### ⚠️ 待排雷：上机前必须闭环的 3 个硬性隐患

1. **3 颗 DSPower 舵机尚未闭环标定（[BUG-077](../docs/handover/bug_tracker.md)）**
   - `head_yaw / tail_pitch / tail_yaw` 的 `verified_direction` 均为 `false`；[`dspower_calibration.yaml`](../digital_twin/configs/dspower_calibration.yaml) 仅录入了 `head_yaw`；
   - 本地 DS-R003E 规格书标称操作角度 `270° ± 10°`，而当前代码按 `4096 counts / 360°` 换算（若实装确为 270°，角度比例偏差约 33.3%）。
   - 目前仅 `head_yaw` 注入了实机 BAM `m1` 动力学参数（`rmse_deg = 0.871°`），`tail_pitch` 暂保留 V2 代理、`tail_yaw` 为训练锁死桩（`action_scale = 0.0`）。建议运行时提供 **`--servo-mode readonly|hold_zero|full`** 开关。
2. **旧部署模板参数过时（禁止直接沿用）**
   - [`configs/deploy/deploy_safety.yaml`](../configs/deploy/deploy_safety.yaml) 仍停留在旧版双路串口 `150 Hz` 与占位 PD（`kp = 30`、`action_scale = 0.25`）。
   - 实际硬件为 **2 × 双路 `USB2CANFD_D`（4 通道，目标 `200~500 Hz`）**；实际训练增益与限幅**必须以 [`policy_meta.yaml`](../03-model-bridge/imported/v038_pace_v3/policy_meta.yaml) 为唯一真源**：
     - `DM4310 / DM4310P`（18 颗）：`kp = 8.709`, `kd = 0.554`, `effort_limit = 10.0 N·m`（MIT 量程 `12.5 / 30 / 10`）；
     - `DM3507`（2 颗，`left/right_arm_yaw`）：`kp = 11.650`, `kd = 0.742`, `effort_limit = 5.0 N·m`（MIT 量程 `12.566 / 50 / 5`）；
     - `head_yaw`（DSPower BAM `m1`）：等效 `kp = 80.0`, `kd = 0.40`, `effort_limit = 2.0 N·m`（实机由舵机内部位置环执行）。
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

设计为 **L0 → L1 → L2 → L3 四级递进门禁**。**L0–L2 全程断力矩（`0xFD` / 舵机扭矩=0），绝不自动使能**；全部通过后生成带时间戳与配置/模型 SHA-256 哈希的签章文件 `preflight_pass.json`。部署主程序启动前强校验签章，缺失或任一配置/ONNX 被改动后禁止进入运动态。

### L0 · 离线真源与仿真契约对齐（无需上电）
- **复用 Stage 03 契约校验**：调用 [`verify_contract.py --bundle 03-model-bridge/imported/v038_pace_v3`](../03-model-bridge/verify_contract.py)（19/19 项：ONNX 哈希/维度、纯本体断言、BAM `head_yaw`、`scene.xml` 与 MIT 参数）。
- **四源交叉一致性核验**：比对 [`robot_topology.yaml`](../configs/robot_topology.yaml)、[`nominal_actuators.yaml`](../configs/actuators/nominal_actuators.yaml)、[`joint_calibration.yaml`](../02-real2sim-pace/configs/joint_calibration.yaml)、[`real2twin_mapping.yaml`](../digital_twin/configs/real2twin_mapping.yaml) 与 `v038_pace_v3/{scene.xml,policy_meta.yaml}`：
  - 核对 23 关节 `real_idx ↔ policy_idx` 双向映射、`direction` 与 `motor_zero_rad` 无冲突（冲突立即拦截，标红未验证项）；
  - 核对 MIT 量程红线：`DM3507`（`0x33/0xC3`, `0x43/0xD3`）严格 `12.566 / 50 / 5`（7:1），其余 18 颗 `DM4310/P` 严格 `12.5 / 30 / 10`（10:1），全机 `external_ratio = 1.0`；
  - **三级限位包含关系核验**：`soft_limit_rad ⊆ scene.xml jnt_range ⊆ 电机编码器量程`，并复用 [`kinematics_map.py`](../02-real2sim-pace/common/kinematics_map.py) 校验 `biped` 起姿全关节在软限位与防干涉包络内；
  - **udev 与设备节点检查**：核验 `/dev/dmcan_lower`（SN `B0CA..E98`）、`/dev/dmcan_upper`（SN `9873..CE7`）、`/dev/ds_ttl`、`/dev/usb_imu` 存在且与仓库规则一致。

### L1 · 上电只读健康巡检（全程 `0xFD` 无力矩）
- **20 颗达妙电机**（复用 [`dmcan_bus.py`](../01-motors/dmcan_fd/dmcan_bus.py) 与 [`verify_calibration.py`](../02-real2sim-pace/calibration/verify_calibration.py)）：
  - 4 通道并发扫描：20/20 在线、回包延迟与刷新率、错误码（兼容 [BUG-017](../docs/handover/bug_tracker.md) 高半字节 ID 叠加解码）、MOS/线圈温度；
  - **回读固件寄存器**：逐颗核对 `CTRL_MODE == MIT`、`PMAX / VMAX / TMAX` 与 SSOT 一致，并只读报告固件 **`TIMEOUT` 看门狗寄存器**当前值与单位（不盲写）；
  - **开机零位防绕圈检查**：换算后的 `q_robot` 全部落在 `scene.xml` 物理限位 ±8° 内且无头部/臂/髋耦合干涉。
- **3 颗 DSPower 舵机**（复用 [`ds_bus.py`](../01-motors/dspower/ds_bus.py)）：
  - 核对 ID 1/2/3 在线、模式、硬件限位寄存器 `0x09/0x0B`、温度、电压，且扭矩处于关闭态 `0x28 == 0`。
- **HiPNUC HI13 IMU 坐标系对齐**（复用 [`imu_driver.py`](../digital_twin/core/imu_driver.py)）：
  - 检查采样率、四元数模长误差（`< 0.05`）、静止陀螺仪零偏、重力模长（`≈ 9.81 m/s²`）；
  - 交互校验 **`base_link` `+X前 / +Y左 / +Z上`**：水平静止 `projected_gravity_b ≈ [0, 0, -1]`；手动**前倾、右侧倾、逆时针左转**时实时核对 `roll/pitch/yaw`、`gyro_xyz`、`projected_gravity_b` 与 MuJoCo 期望符号 100% 一致，不一致则输出 `mount_rpy_deg` 修正值。

### L2 · 23 关节「方向 + 零位 + 限位」交互对齐（全程无力矩，核心模块）
通过终端交互向导（可选联动数字孪生 Viser 3D 镜像），逐关节手掰完成 3 项硬核校验：
1. **串号/反接 + 正方向校验**：按 `scene.xml` `<axis>` 给出明确动作提示（标明左右镜像符号差异，例如 `left_knee` 屈膝为 `+`、`right_knee` 屈膝为 `-`）；手掰 `≥ 8°` 后确认**仅目标关节变化明显**（其他 22 关节 `< 1.5°`）且 `Δq_robot > 0`。
2. **双限位与行程跨度对齐**：轻触低/高限位记录 `[q_min_meas, q_max_meas]`，核对：
   - 实测活动区完整覆盖 `soft_limit_rad`，无提前顶死或结构干涉；
   - 双限位总跨度误差 `|span_meas - span_sim|`（捕捉装错齿/零偏漂移）；
   - 自然零位/站姿参考点误差在 `±0.03 rad (≈1.7°)` 内。
3. **DSPower 舵机角度比例实测（直击 BUG-077）**：断扭矩下在已知两点（如 `0°` 与 `±30°`）采集 `ticks` 差值，自动计算实测 `counts/deg` 并与 `4096/360`、`4096/270` 对比，一次性闭环方向与比例标定。

### L3 · 吊装有源微幅闭环方向 & 急停验证（人工二次确认后解锁）
> 仅在 L0–L2 全 PASS、机身可靠吊装离地 10~20 cm、物理急停触手可及后，由现场人员手动执行。

1. **纯阻尼测试（`DAMPING`）**：下发 `kp=0, kd=damping_kd`，轻推各肢体确认阻尼顺滑、无高频啸叫。
2. **单轴微幅闭环方向校验（`MICRO_STEP`）**：每次**仅使能 1 颗电机**，极低增益（`kp=3~5, kd=0.5`，力矩硬限幅 `≤ 1.5 N·m`），从当前角斜坡移动 `+4° → 0° → -4°`（耗时 `1.5 s`）；自动验证 `sign(Δq_meas) == sign(Δq_cmd)` 且跟踪误差达标——**这是最终同时验证读/写双向方向变换均正确的充要条件**。
3. **软件急停响应计时**：触发急停热键，实测从触发到收到 `0xFD` 回包确认失能的耗时 **`< 20 ms`**。

---

## 三、`05-real-deploy/` 实时框架与四道防线安全架构

### 1. 设计原则：与 Stage 04 策略核心 100% 同源
- **直接复用** [`04-sim2sim-onnx/policy_core/`](../04-sim2sim-onnx/policy_core/)（`bundle.py`、`observations.py`、`gating.py`、`onnx_runner.py`、`safety.py`、`gamepad.py`），确保实机与 Sim2Sim 运行同一套纯本体观测构造、4 模型门控与安全策略代码，**零 `mjlab`/`torch` 依赖**。
- **直接复用**底层已验证驱动：[`dmcan_bus.py`](../01-motors/dmcan_fd/dmcan_bus.py)（4 通道 `USB2CANFD_D`）、[`imu_driver.py`](../digital_twin/core/imu_driver.py)（HiPNUC HI13）、[`ds_bus.py`](../01-motors/dspower/ds_bus.py)（补充 `SYNC WRITE 0x83` 批量写）。
- **单一参数源**：`kp/kd`、`default_joint_pos`、`action_scale`、`effort_limit` 直接由 [`v038_pace_v3/policy_meta.yaml`](../03-model-bridge/imported/v038_pace_v3/policy_meta.yaml) 提供；`deploy_safety.yaml` 仅保留通信超时、温度保护、软限位与初始力矩缩放等部署期安全阈值。

### 2. 目录结构规划
```text
05-real-deploy/
├── preflight/                     # L0~L3 自检程序与签章生成
│   ├── check_static_ssot.py       # L0 四源一致性 + V3 契约(19/19) + 限位包含 + udev
│   ├── check_hw_readonly.py       # L1 20 DM + 3 Servo + HI13 只读巡检与固件寄存器
│   ├── check_align_interactive.py # L2 无力矩 23 关节方向/限位/比例 + IMU 交互对齐
│   ├── check_active_micro.py      # L3 吊装单轴微幅闭环方向 + 急停延迟测试
│   └── run_preflight.py           # 统一入口，生成 preflight_pass.json 签章
├── runtime/
│   ├── config.py                  # 合并 topology + calibration + policy_meta + deploy_safety
│   ├── hardware_io.py             # 多总线实时 HAL（4路 CANFD + 独立 Servo/IMU 线程）
│   ├── obs_adapter.py             # 轻量确定性适配器（实机传感器直打包 -> V3 RobotState）
│   ├── control_loop.py            # 双频解耦实时调度（200~500 Hz 底层 + 50 Hz 策略）
│   └── main.py                    # 实机主入口（--mode biped-only / --servo-mode / --torque-scale）
├── fsm/
│   ├── state_machine.py           # 7 态安全状态机（含柔接退场与 Deadman 门禁）
│   ├── safety_arbiter.py          # 底层硬安全仲裁器（200~500 Hz 发送前最后拦截）
│   └── watchdog.py                # 多路看门狗（线程心跳/总线超时/信号与异常兜底）
├── telemetry/
│   ├── blackbox.py                # 异步无阻塞高频黑匣子录包（.npz，急停自动 flush）
│   └── replay_compare.py          # 真机录包导入 Stage 04 MuJoCo 做 Sim/Real 误差回放
└── launch/
    ├── 99-pikachu-usb.rules
    └── start_real.sh              # 启动门禁脚本（强校验 preflight_pass.json）
```

> 相比 V2 草案，移除了复杂易漂移的 `state_estimator.py`，替换为确定性、无状态的 **`obs_adapter.py`**，直接对接 `policy_core/observations.py`（含 `biped 78D`、`crawl 80D` heading 系转换及 `transition 124D` 本地 `.npz` yaw 重锚定）。

### 3. 解耦式双频多线程架构
```text
 [HI13 IMU 线程]     [DSPower 舵机线程]     [手柄/键盘输入线程]
  (独立串口读)        (50Hz SYNC WRITE,      (含 Deadman 扳机键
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
- **双频解耦收益**：`onnxruntime` 或 `115200 bps` 舵机串口偶发抖动绝不阻塞高速 CAN 环与安全看门狗；策略线程死锁/异常超过 `60 ms` 时底层自主接管切入 `DAMPING_LATCHED`。
- **实时性保障**：主环使用 `time.monotonic()` 绝对时钟节拍并关闭热循环内的 Python 自动 GC（仅 `IDLE` 态回收）。

### 4. 7 态安全状态机
```text
IDLE (0xFD只读) -> ZERO_CHECK (签章+开机姿态核验) -> DAMPING (kp=0, 纯阻尼安全港)
     -> STAND_UP (2.5~4.0s 低速 S 曲线插值+kp爬坡) -> RL_POLICY (0.3s 淡入 + Deadman 持续按住)
                                                            |
          [软保护触发 / 松开 Deadman] ----------------------> +-> DAMPING_LATCHED (1.5×kd 柔接 1.5s 后 0xFD)
          [硬故障 / CAN断链 / 急停键] ----------------------> +-> E_STOP (立即 3×0xFD + 关舵机扭矩, 锁存)
```
- **关键启动开关**：
  - `--mode biped-only`（首测默认，屏蔽四足与过渡切换直至 [BUG-055](../docs/handover/bug_tracker.md) 修复）；
  - `--servo-mode readonly|hold_zero|full`（允许在 BUG-077 标定完成前先以只读/锁零模式验证 20 颗达妙电机）；
  - `--torque-scale 0.5`（首次吊装半力矩限制，确认悬空动作稳定后按 `0.5 → 0.7 → 1.0` 逐级放开）。
- **柔接退场 vs 硬急停**：倾角/跟踪/策略超时等软保护先切 `DAMPING_LATCHED`（`kp=0, 1.5× kd` 柔接机身 1.5 s 再发 `0xFD`），防止大头直接自由落体砸损；通信断链、硬件故障码或手动急停走立即 `E_STOP`。

### 5. 四道防线看门狗与硬件安全体系

| 防线 | 所在层 | 监控项与保护动作 |
| :--- | :--- | :--- |
| **第 1 道：策略安全围栏** | 50 Hz（复用 [`safety.py`](../04-sim2sim-onnx/policy_core/safety.py) + [`v038_pace_safety_guard.yaml`](../03-model-bridge/imported/v038_pace_v3/v038_pace_safety_guard.yaml)） | 姿态偏差（双足 `15°` 持续 `0.12 s` / 硬阈 `70°`；四足 `45°`）、角速度 `7/12 rad/s`、关节速 `20/30 rad/s`、跟踪误差 `1.0/2.0 rad`、力矩占比 `0.98/1.05×`、实测越界、NaN/Inf → `DAMPING_LATCHED` |
| **第 2 道：底层硬安全仲裁器** | 200~500 Hz（`fsm/safety_arbiter.py`，**不信任上层**） | ① 逐关节 STL `soft_limit_rad` 硬钳位（含头部防撞 `head_pitch [-45°, +10°]`、`head_roll [-10°, +12°]`，见 [V038 干涉分析](../docs/v038_rom_and_interference.md)）；② 多关节耦合防干涉拦截；③ 目标角变化率限幅；④ MIT 量程强校验（严防 3507/4310 混用）；⑤ 温控/故障码（MOS `≥ 70°C`、转子 `≥ 80°C`、任意电机 `err >= 0x08` 立即锁存 `E_STOP`） |
| **第 3 道：软件多路看门狗** | 独立心跳 + OS 信号兜底（`fsm/watchdog.py`） | ① 策略心跳 `> 60 ms` → `DAMPING_LATCHED`；② 任一达妙 CAN `age > 40 ms` 或连续丢帧 `> 8` → `E_STOP`；③ IMU 超时 `> 50 ms` 或四元数模长异常/冻结 → `DAMPING_LATCHED`；④ 舵机超时 `> 100 ms` → 告警或降级；⑤ 手柄断连 `> 300 ms` / 松开 Deadman → `DAMPING`；⑥ `SIGINT/SIGTERM` + `atexit` + `try/finally` 退出前强制 **`3× 0xFD` + 关舵机扭矩** |
| **第 4 道：固件看门狗 + 物理保护** | 电机固件 + 现场硬件 | ① L1 只读核验每颗达妙固件 `TIMEOUT` 寄存器状态，防上位机死机/拔线；② 现场强制执行 [真机安全检查表](../docs/checklists/real_deploy_safety.md)（吊架承重 + 触手可及物理急停开关） |

---

## 四、分阶段实施与首测里程碑

| 阶段 | 核心交付 | 放行门槛 |
| :--- | :--- | :--- |
| **P1 · 真源清理与 L0** | 更新 `deploy_safety.yaml`（移除过期 PD/150Hz）、完成 `preflight/check_static_ssot.py` + udev 核验（`robot_topology.yaml` 20 DM 方向已统一） | 离线单元测试与 `verify_contract.py`（19/19）全 PASS |
| **P2 · L1 / L2 自检** | 完成 `check_hw_readonly.py`、`check_align_interactive.py`（含 DSPower BUG-077 比例实测与 HI13 轴向对齐） | 20 DM + 3 舵机 + HI13 全无力矩对齐 PASS |
| **P3 · 运行时与离线 Mock** | 完成 `obs_adapter.py`、双频 `control_loop.py`、7 态 FSM、`safety_arbiter.py`、`watchdog.py`、`blackbox.py` | 离线 Mock 全链路（含故障注入：断线/超时/死锁/急停）单测全 PASS |
| **P4 · L3 吊装首测** | 现场人工解锁运行 `check_active_micro.py` → `--mode biped-only --torque-scale 0.5` 吊装站立 → `0.7 → 1.0` | 20/20 单轴正反馈核验 + 急停 `< 20 ms` + 吊装零异常 |
| **P5 · 落地与黑匣子回放** | 落地保护绳双足站立/低速走 → 黑匣子 `.npz` 回放对比 Stage 04 MuJoCo 误差 | 修复 BUG-055/077 后再放开四足与过渡模式 |

---

## 五、实施前待确认的剩余选项

> 原草案中的「`base_lin_vel` / `root_pos_w` 实机观测策略」已由 **PACE V3 纯本体模型**消除；「20 颗达妙方向真源统一」已同步写入 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)（仅 `left_elbow = +1`，其余 19 颗 `-1`）。现在仅需确认以下 2 项即可启动 P1–P3 编码：

1. **首测 DSPower 舵机策略（[BUG-077](../docs/handover/bug_tracker.md)）**：首测是**先通过 L2 完成 3 颗舵机比例/方向标定再统一上电**，还是先启用 `--servo-mode readonly|hold_zero`（仅 20 颗达妙闭环，舵机只读/锁零）？*（框架默认实现全部三档 `--servo-mode readonly|hold_zero|full`。）*
2. **操作员监控界面**：首测控制端优先 **手柄（Deadman）+ 终端 TUI 实时监控面板**，还是同时接入 **Viser 3D 实时监控网页**？
