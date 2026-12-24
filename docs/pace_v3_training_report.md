# Pikachu V038 PACE V3 训练与验收报告（实机纯本体感知可部署版 + BAM `head_yaw`）

生成时间：`2026-12-24 (+08:00)`  
训练算力：RTX 4090（`finnox-4090@192.168.0.30`，2048 并行环境，CUDA + MuJoCo Warp）  
部署产物：[`03-model-bridge/imported/v038_pace_v3/`](../03-model-bridge/imported/v038_pace_v3/)  
接口文档：[`docs/pace_v3_model_io_contract.md`](pace_v3_model_io_contract.md)

---

## 1. 升级目标与架构变更

PACE V2 导出的 4 个 ONNX 策略均依赖实机没有直接传感器的特权观测项（`base_lin_vel`、`stand_hold`、`motion_anchor_pos_b`），无法直接上机。PACE V3 完成两项核心升级：

1. **100% 纯本体感知可部署 Actor（非对称 Actor-Critic）**：
   - 仅从 **Actor** 移除实机不可直接测量的观测项；**Critic** 完整保留全部特权观测（`99 / 103 / 346 / 346`），确保 PPO 样本效率及 Pilot Critic 无损热启动。
   - **无需额外蒸馏**：同构 `512→256→128→23` MLP 直接从对应 **V038 Pilot** checkpoint 精确列切片热启动 Actor（`obs_normalizer` 与 `mlp.0.weight`），`Critic` 完整加载，优化器全新初始化。
   - `biped` 将旧版冻结 87 维 `HoldActor` 替换为全可训练标准 `MLPModel`（`78` 维），同步实现 `deployable_biped_augmentation` 矢状面对称增强。
2. **注入实机 BAM `head_yaw_joint` 动力学辨识参数**：
   - 物理快照：`mjlab_pikachu/src/mjlab/tasks/velocity/config/pikachu_v038/pace_v3.json`（版本 `pace-v3-20261223-bam-head-yaw-deployable`）。
   - 在 PACE V2 的 20 颗达妙实机辨识 + `Body01`（`12.13978 kg`）+ 零编码器偏置 + `tail_yaw_policy_stub` 锁死桩基础上，注入 [`configs/actuators/identified_bam.yaml`](../configs/actuators/identified_bam.yaml)（`source: HARDWARE`, `model: m1`, `rmse_deg: 0.871°`）：

| 参数项 | 数值 / 来源 |
| :--- | :--- |
| `head_yaw_link` 绕关节 Z 轴连杆惯量 $I_{\text{link},z}$ | $0.0256959 + 2.06706 \times 0.0107355^2 = 0.025934\,\text{kg}\cdot\text{m}^2$ |
| BAM 实测装配总惯量 $I_{\text{total}}$ | `0.036918 kg·m²` |
| 折算转子附加惯量 `armature_kgm2` | `0.010984 kg·m²`（$I_{\text{total}} - I_{\text{link},z}$） |
| BAM `m1` 库仑摩擦 `friction_nm` | `0.03633 N·m`（`friction_base`） |
| BAM `m1` 黏性阻尼 `damping_nms` | `0.000000 N·m·s/rad`（实测 `9.16e-10`） |
| BAM 线性化驱动 `kp / kd / effort_limit` | `80.0 / 0.40 / 2.0`（$2.0 \times 40.0$, $2.0 / 5.0$, `stall_torque_nm = 2.0`） |
| 延迟 `delay_steps / delay_s` | `0 / 0.0 s` |
| 其余舵机 | 按用户要求暂保留 V2 `tail_pitch` 代理与 `tail_yaw` 锁死桩 |

---

## 2. 训练配置与预训练起点

4 个模型全部在 R01 (`R01-deployable-bam`, `base` 单帧, `seed=42`, `2048` 环境) 一次训练通过 V2.3 严格验收（名义 seed 42 × 20 路 + 随机化 DR seed 314 × 20 路）：

| 模型 | V038 Pilot 起点（本地/4090 SHA-256 核验） | 复用的 V2 配方 | Actor 维度（V2 → V3） | Critic 维度 | 训练轮数 | 胜出权重 | ONNX 数值误差 (`parity_max_diff`) |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **`biped`** | `pilot/.../biped-stand-hold-e08-23dof/.../model_999.pt` | `Pivot`（R08） | `87 → 78` | `99` | `2500` | **`model_1500.pt`** | `3.815e-06` |
| **`crawl`** | `pilot/.../crawl-posture-refine-e03-23dof/.../model_2250.pt` | `PhaseStop`（R04） | `83 → 80` | `103` | `2000` | **`model_1750.pt`** | `1.907e-06` |
| **`transition_down`** | `pilot/.../transition-down-stand225-e03-23dof/.../model_250.pt` | `HoldMotion` | `130 → 124` | `346` | `1500` | **`model_1250.pt`** | `9.537e-06` |
| **`transition_up`** | `pilot/.../transition-up-stand225-e03-23dof/.../model_999.pt` | `HoldMotion` | `130 → 124` | `346` | `2000` | **`model_1500.pt`**（备选 `1999`） | `5.007e-06` |

- 训练随机化（DR）全部开启：机身质量 `±5%`、质心 `±5 mm`、足端接触摩擦 `[0.3, 1.2]`、全部 **21 个已辨识关节**（20 DM + `head_yaw` BAM）关节摩擦 `×[0.9, 1.1]`、Actor 观测噪声（`enable_corruption=True`）。
- 4 个任务均预注册了 `hist5`（5 帧 `term-major` 本体历史）备选变体，由于 R01 单帧已全部达标，无需启动 R02。

---

## 3. 量化验收对照表（V038 Pilot vs PACE V2 vs PACE V3）

### 3.1 `biped`（双足速度控制，20 路）

| 指标 | V038 Pilot `model_999` | PACE V2 R03 `model_2999` | PACE V2 R08 `model_2750` | **PACE V3 R01 `model_1500`** | V2.3 门槛 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| 名义 / DR 总验收 | FAIL / FAIL | FAIL / FAIL | PASS / PASS | **PASS / PASS** | PASS / PASS |
| 站立漂移 (`stand`) | `2.03 mm` | `0.94 mm` | `1.95 mm` | **`1.69 mm`** | `≤ 10 mm` |
| `start_10` 实速 / 首步 | `0.005 m/s` (`0/20`) | `0.113 m/s` / `0.554 s` | `0.103 m/s` / `0.650 s` | **`0.113 m/s` / `0.623 s`** | `≤ 0.70 s` |
| `start_15` 实速 / 偏航 / 侧移 | `0.180` / `5.71°` / `12.31 cm` | `0.161` / `0.62°` / `3.61 cm` | `0.147` / `1.43°` / `1.16 cm` | **`0.163` / `2.26°` / `1.00 cm`** | `≤ 5°` / `≤ 3 cm` |
| `start_15` DR 实速 / 偏航 / 侧移 | `0.089` / `70.11°` / `12.21 cm` | `0.161` / `0.72°` / `3.80 cm` | `0.146` / `1.40°` / `1.33 cm` | **`0.164` / `1.75°` / `1.01 cm`** | `≤ 8°` / `≤ 5 cm` |
| `start_15` 首步 / 停漂 | `0.992 s` / `15.41 mm` | `0.476 s` / `0.06 mm` | `0.595 s` / `0.20 mm` | **`0.445 s` / `0.18 mm`** | `≤ 0.70 s` / `≤ 5 mm` |
| `start_20` 首秒峰速 | `0.536 m/s` | `0.299 m/s` | `0.241 m/s` | **`0.254 m/s`** | `≤ 0.370 m/s` |
| `forward` 偏航 / 侧移 | `5.78°` / `22.54 cm` | `1.38°` / `8.92 cm` | `0.79°` / `1.91 cm` | **`4.36°` / `0.59 cm`** | `≤ 5°` / `≤ 3 cm` |
| `reverse` 实速 | `-0.001 m/s` (`0/20`) | `-0.151 m/s` | `-0.122 m/s` | **`-0.113 m/s`** | 诊断项 |
| `start_15` 俯仰 / 摆幅 | `-1.27°` / `8.27°` | —（R03 后仰 `-7.01°`） | `-2.29°` / `1.44°` | **`-2.14°` / `0.55°`** | 诊断项 |
| 10 方向全向诊断 | 3/10 达标 | 8/10 达标 | 10/10 达标 | **8/8 平移 20/20；右转 20/20 (`-0.184`)；左转 5/20 (`+0.136`)** | 诊断项 |

> [!NOTE]
> `biped V3 R01` 仅原地左转均值 `+0.136 rad/s`（贴近 `±50%` 诊断阈值 `0.15 rad/s`），但已接近 Pilot（`+0.072 rad/s`）的 2 倍；其余 8 个平移方向与右转均 `20/20` 命中，且在 `start_15` 首步、侧移、`forward` 侧移与俯仰摆幅（`0.55°`）上优于 V2 R08。若实机需要更快的原地左转响应，可基于 `R01` 或 `hist5` 进一步做转向强化。

### 3.2 `crawl`（四足爬行速度控制，20 路）

| 指标 | V038 Pilot `model_2250` | PACE V2 R04 `model_3250` | **PACE V3 R01 `model_1750`** | V2.3 门槛 |
| :--- | :---: | :---: | :---: | :---: |
| 名义 / DR 总验收 | FAIL / FAIL | PASS / PASS | **PASS / PASS** | PASS / PASS |
| 站立漂移 (`stand`) | `2.50 mm` | `1.19 mm` | **`1.26 mm`** | `≤ 10 mm` |
| `start_15` 实速 / 偏航 / 侧移 | `0.137` / `0.98°` / `0.12 cm` | `0.144` / `0.19°` / `0.05 cm` | **`0.144` / `0.51°` / `0.22 cm`** | `≤ 5°` / `≤ 3 cm` |
| `start_15` DR 偏航 / 侧移 | `1.24°` / `0.56 cm` | `1.20°` / `0.74 cm` | **`0.96°` / `0.65 cm`** | `≤ 8°` / `≤ 5 cm` |
| `start_15` 停漂 / 首步 | `1.51 mm` / `0.120 s` | `1.11 mm` / `0.120 s` | **`0.97 mm` / `0.120 s`** | `≤ 5 mm` / `≤ 0.70 s` |
| `reverse` 实速 | `-0.076 m/s` | `-0.079 m/s` | **`-0.088 m/s`** | 诊断项 |
| 零速回姿（RMS / 倾角 / 四点着地 / 达标） | `7.91°` / `6.27°` / `100%` / `0/20` | `1.23°` / `0.52°` / `100%` / `20/20` | **`1.35°` / `0.60°` / `100%` / `20/20`** | `≤ 4°` / `≤ 4°` / `≥95%` / `20/20` |
| 10 方向全向（存活 / 命中 / 回姿） | — | 全 20/20 | **10/10 全部 20/20 / 20/20 / 20/20** | 诊断项 |

### 3.3 `transition_down` 与 `transition_up`（双向姿态转换，20 路，含 2 s 保持）

| 任务 / 模型 | 名义（成功 / 保持高 / 动作锚点 / 保持锚点） | DR（成功 / 保持高 / 动作锚点 / 保持锚点） | 结论 |
| :--- | :---: | :---: | :---: |
| `down` Pilot `model_250` | `0/20` / `0.0872 m` / `0.0247/0.0886` / `0.1686/0.3073` | `0/20` / `0.0845 m` / `0.0240/0.0913` / `0.1884/0.3247` | FAIL |
| `down` V2 R02 `model_1250` | `20/20` / `0.2226 m` / `0.0102/0.0418` / `0.0362/0.0470` | `20/20` / `0.2229 m` / `0.0106/0.0451` / `0.0380/0.0527` | PASS |
| **`down` V3 R01 `model_1250`** | **`20/20` / `0.2232 m` / `0.0094/0.0389` / `0.0318/0.0331`** | **`20/20` / `0.2234 m` / `0.0099/0.0400` / `0.0344/0.0382`** | **PASS（全面优于 V2）** |
| `up` Pilot `model_999` | `20/20` / `0.2109 m` / `0.0261/0.0841` / `0.0452/0.2377` | `11/20` / `0.1993 m` / `0.0299/0.0965` / `0.0810/0.3138` | DR FAIL |
| `up` V2 R02 `model_1750` | `20/20` / `0.2235 m` / `0.0179/0.0538` / `0.0194/0.0141` | `20/20` / `0.2234 m` / `0.0192/0.0573` / `0.0203/0.0125` | PASS |
| **`up` V3 R01 `model_1500`** | **`20/20` / `0.2223 m` / `0.0183/0.0428` / `0.0255/0.0138`** | **`20/20` / `0.2222 m` / `0.0191/0.0460` / `0.0259/0.0151`** | **PASS（入包）** |
| `up` V3 R01 `model_1999`（备选） | `20/20` / `0.2250 m` / `0.0197/0.0507` / `0.0256/0.0117` | `20/20` / `0.2249 m` / `0.0203/0.0522` / `0.0256/0.0128` | PASS |

---

## 4. Stage 03 契约校验 & Stage 04 独立 MuJoCo Sim2Sim 闭环验收

- **Stage 03 契约校验**：
  - `python3 03-model-bridge/verify_contract.py --bundle 03-model-bridge/imported/v038_pace_v3` → **PASS (19/19 checks)**（含纯本体 Actor 断言 + BAM `head_yaw` 校验）。
  - 回归旧包 `v038_pace_v2` → **PASS (17/17 checks)**。
- **Stage 04 独立 MuJoCo（零 `mjlab` / 零 `torch`，默认开启头部 `1.0°` 背隙）**：

| 场景 | 目标 / 脚本 | 结果 |
| :--- | :--- | :--- |
| `biped stand` | 400 步（8 s） | `base_z = 0.225 m` 稳定，`latched=False` |
| `quad stand` | 400 步（8 s） | `base_z = 0.223 m`、`v = 0.000`，`latched=False` |
| `quad walk +0.15` | heading 系 `vx=+0.15` | **`vx=+0.146, vy=+0.001, wz=+0.001`**，`latched=False` |
| `biped walk +0.15` | `vx=+0.15` | **`vx=+0.161, vy=-0.004, wz=+0.005`**，`latched=False` |
| `biped reverse -0.10` | `vx=-0.10` | **`vx=-0.112, vy=-0.002, wz=+0.023`**，`latched=False` |
| `biped left +0.10` | `vy=+0.10` | **`vx=-0.005, vy=+0.114, wz=+0.017`**，`latched=False` |
| `biped turn right -0.30` | `wz=-0.30` | **`wz=-0.232`**，`latched=False` |
| **四模型连续门控串联** | `biped → down → crawl → up → biped`（1000 步 / 20 s） | `0.225 → 0.169 → 0.222 → 0.151 → 0.225 m`，**零摔倒、零安全触发** |

---

## 5. 日志与复现路径

- 本地归档（`mjlab_pikachu`）：
  - `logs/pace/pikachu_v038/velocity/V3/biped/R01-deployable-bam/`
  - `logs/pace/pikachu_v038/velocity/V3/crawl/R01-deployable-bam/`
  - `logs/pace/pikachu_v038/tracking/V3/transition-down/R01-deployable-bam/`
  - `logs/pace/pikachu_v038/tracking/V3/transition-up/R01-deployable-bam/`
- 4090 远端队列日志：`finnox-4090@192.168.0.30:/home/finnox-4090/RL/Pikachu/mjlab_pikachu/logs/pace/pikachu_v038/.v3_jobs/R01-deployable-bam/`
- ONNX 部署包：`03-model-bridge/imported/v038_pace_v3/`
