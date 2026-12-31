# Pikachu V0385（PACE V5 / V5.1）实机与仿真结构分析数据包 (`logs/`)

本目录汇集了 **Pikachu V0385（23 DoF，实机称重 `11.833 kg`）** 机器人的 **2026-12-30 PACE V5 九模型实机遥测录包** 与 **对应 PACE V5 / V5.1 MuJoCo 闭环仿真数据**（已清理全部旧版 V3 / V4 数据），面向**结构工程师**用于：
- 关节峰值/持续力矩校核（静强度、螺栓/支架剪切与弯矩、齿轮与轴承选型）
- 疲劳载荷谱分析（RMS / P95 / P99 交变力矩与角速度统计）
- 四肢着地冲击载荷分析（仿真补齐 200 Hz 三维地面接触反力 GRF `[Fx, Fy, Fz]`）
- 姿态转换（双转四/四转双）与扩展技能（起身 `getup` / 趴卧 `getdown` / 倒地恢复 `recovery` / 上肢与四足技能 `motion_*`）极限载荷与运动包络（ROM）核查

> **数据合规与物理口径（2026-12-31 纯 V5 版）**：
> - 全部 **19 份数据集（8 份 2026-12-30 PACE V5 实机 + 11 份 PACE V5 / V5.1 仿真）** 均严格对齐实机称重终版 **`pikachu_v0385` Body01** 物理模型（总质量 **`11.833 kg`**，静重 `116.08 N`，`base_link = 3.000 kg`、头部 `2.647 kg`、单腿 `1.803 kg`、单臂 `1.245 kg`、尾根 `0.089 kg`，左右惯量对称）。
> - 所有关节索引、执行器量程与外置减速比严格对齐仓库唯一真源 `configs/robot_topology.yaml` 与 `configs/actuators/nominal_actuators.yaml`。全部 19 份 `.npz` 均通过 `NaN/Inf` 全量完整性校验（0 异常），全部 11 份仿真均零摔倒完成。

---

## 1. 目录结构与文件格式

```text
logs/
├── README.md                                  # 本文档：目录说明、完整数据字典、载荷速览与读数示例
├── summary/                                   # 【建议优先查阅】结构工程载荷汇总表（基于全 200 Hz 原始数据统计）
│   ├── dataset_catalog.csv                    # 全部 19 份（8 份 V5 实机 + 11 份 V5/V5.1 仿真）数据集总清单
│   ├── robot_joint_spec.csv                   # 23 关节拓扑、电机型号、减速比、MIT 限幅、软限位与 v0385 连杆质量表
│   ├── joint_load_envelope_quadruped.csv      # 四足工况 23 关节：V5 实机 (crawl) vs V5/V5.1 仿真载荷包络对比表
│   ├── joint_load_envelope_biped.csv          # 双足工况 23 关节：V5 实机 (biped) vs V5/V5.1 仿真载荷包络对比表
│   ├── joint_load_envelope_transition_v5.csv  # 双向姿态转换 23 关节：V5 实机 (transition_up/down) vs V5/V5.1 仿真对比表
│   ├── joint_load_envelope_ext_skills_v5.csv  # 扩展技能 23 关节：V5 实机 (getup/getdown/motion_*/recovery) 载荷包络表
│   └── sim_grf_envelope.csv                   # 全部 11 份 V5/V5.1 仿真四肢与整机 3D 地面接触反力 GRF 汇总表
├── real/                                      # 2026-12-30 实机 PACE V5 黑匣子遥测（8 份完整任务录包，累计 998.2 s RL）
│   └── v5/
│       └── real_v5_01..08_20261230_*.{npz, json, _rl_50hz.csv}
├── sim/                                       # 对应 PACE V5 / V5.1 MuJoCo 闭环仿真（11 份，11.833 kg，含 3D GRF）
│   ├── quadruped/                             # 仿真四足 (crawl) — 4 份（V5/V5.1 标准全向谱 + 昨日实机 78 s 同指令复现）
│   │   └── sim_quad_01..04_*.{npz, json, _200hz.csv}
│   ├── biped/                                 # 仿真双足 (biped) — 5 份（V5/V5.1 标准/全向谱 + 昨日实机 92 s 同指令复现）
│   │   └── sim_biped_01..05_*.{npz, json, _200hz.csv}
│   └── transition/                            # 仿真连续姿态转换 — 2 份（V5/V5.1 biped→down→crawl→up→biped 全周期）
│       └── sim_trans_01..02_*.{npz, json, _200hz.csv}
└── 261230/                                    # 2026-12-30 17:17:05 V5 实机步态复盘交互报告（视频 + SVG 曲线）
```

### 三种配套文件格式说明
每份数据集均同时提供三种格式，按分析工具按需取用：
1. **`*.npz`（200 Hz 无损全量原始数组）**：采样周期 `dt = 5 ms`（200 Hz），保留实机完整录包（含 `STAND_UP` 慢起、`RL_POLICY` 运动、`DAMPING/E_STOP` 停机）及全部诊断通道（温度、错误码、CAN 帧龄、PD 增益等）。**做冲击峰值、频谱/FFT 或高精度积分计算请务必使用 `.npz`**。
2. **`*.csv`（展平结构力学时间序列）**：可直接用 Excel / Origin / MATLAB / Python `pandas` 打开。
   - 实机 CSV（`*_rl_50hz.csv`）：自动截取 `RL_POLICY` 运动段（含前 `1.0 s` 预滚动负时间 `time_s < 0`），按策略频率 **50 Hz**（`stride=4`）导出，共 **138 列**，通过 `active_policy` 列可按模态（`crawl` / `biped` / `transition_up` / `transition_down` / `getup` / `getdown` / `motion_biped` / `motion_crawl` / `recovery`）任意切分。
   - 仿真 CSV（`*_200hz.csv`）：保留 **完整 200 Hz** 物理步长（`dt = 5 ms`），共 **162 列**（前 138 列与实机完全一致，后 24 列补齐机身真值、质心与四肢/总 3D GRF）。
3. **`*.json`（单份元数据卡片）**：记录该文件的采集/仿真时间、策略版本、各模态时长分布、速度范围、峰值力矩/温升/GRF、停机原因及实机-仿真对照关系。

---

## 2. 数据集总清单（8 份 V5 实机 + 11 份 V5 / V5.1 仿真）

> 完整数值清单见 [`summary/dataset_catalog.csv`](summary/dataset_catalog.csv)。标 ★ 者为建议优先分析的**主力/旗舰数据集**。

### 2.1 实机 PACE V5 数据（`real/v5/`，采集于 `2026-12-30`，策略 `v0385_pace_v5` 九模型编排器）

| 数据集 ID | 总时长 / RL 时长 | 覆盖模态 (`active_policy`) | 指令范围 `vx / vy / wz` | RL 峰值力矩 (DM20) | 最高温度 (MOS/转子) | 说明 |
| :--- | :---: | :--- | :---: | :---: | :---: | :--- |
| `real_v5_01_20261230_161022` | 61.7 s / 21.7 s | `getup`, `crawl`, `transition_up`, `biped` | `[-0.10,+0.14] / 0 / 0` | 10.00 N·m | 30 / 37 °C | 首次 V5 趴起→四足→四转双测试 |
| `real_v5_02_20261230_162104` | 63.3 s / 28.0 s | `getup`, `crawl`, `getdown`, `shutdown` | `[-0.09,+0.18] / 0 / 0` | 10.00 N·m | 30 / 36 °C | 完整开机起立→四足行走→关机趴卧 |
| `real_v5_03_20261230_164600` | 123.2 s / 107.5 s | `getup`, `crawl`, `motion_crawl`, `transition_up/down`, `biped` | `[-0.15,+0.20] / ±0.08 / 0` | 9.99 N·m | 30 / 42 °C | 四足/双足/技能/双向转换联调 |
| ★ `real_v5_04_20261230_165036` | 281.4 s / **259.1 s** | `getup`, `crawl`(130s), `biped`(108s), `transition_up/down`(18s) | `[-0.20,+0.30] / ±0.20 / ±0.30` | **10.00 N·m** | 34 / 49 °C | **双足+四足长时全向主力集**（对应 `sim_quad_03/04` 与 `sim_biped_04/05`） |
| `real_v5_05_20261230_165606` | 72.8 s / 55.4 s | `getup`, `crawl`, `biped`, `transition_up/down` | `[-0.20,+0.30] / [0,0.02] / [0,0.04]` | 10.00 N·m | **37 / 58 °C** | 高热态双/四足与转换测试（全场最高转子温升） |
| ★ `real_v5_06_20261230_171705` | 236.4 s / 106.8 s | `getup`, `crawl`, `biped`(60s), `transition_up/down`, `getdown`, `shutdown` | `[-0.20,+0.30] / ±0.20 / [-0.08,+0.30]` | 10.00 N·m | 35 / 51 °C | **步态复盘视频对应录包**（详见 [`261230/index.html`](261230/index.html)） |
| ★ `real_v5_07_20261230_172449` | 180.8 s / 117.7 s | `crawl`(87s), `getup`(17.5s), `recovery`(12s), `prone` | `[0,+0.30] / 0 / 0` | 9.68 N·m | 35.7 / 41.6 °C | **含倒地恢复 `recovery` 与多次 `getup`** + 四足长走 |
| ★ `real_v5_08_20261230_200923` | 300.0 s / **302.0 s** | `biped`(123s), `crawl`(82s), `motion_crawl`(39s), `motion_biped`(38s), `transition_up/down`, `getdown`, `shutdown` | `[-0.40,+0.50] / [0,+0.32] / ±0.30` | **10.00 N·m** | 31 / 52 °C | **9 模型全技能旗舰数据集**（含高速双足与全套挥手/伸展技能） |

### 2.2 对应 PACE V5 / V5.1 仿真数据（`sim/`，均为 200 Hz，`pikachu_v0385` 称重 **`11.833 kg`**，`mg = 116.08 N`，含 1.0° 头部背隙）

| 数据集 ID | 姿态 | 策略版本 | 时长 (200 Hz) | 峰值力矩 (DM20) | 总 GRF `Fz` 峰值 | 工况与实机对照 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `sim_quad_01_std_omni_v5` | 四足 | `v0385_pace_v5` | 30.0 s | 6.78 N·m | 302.5 N (2.61×mg) | V5 四足标准全向谱：静立3s→前0.15/0.30→后-0.10→横移±0.06→转±0.20→停 |
| ★ `sim_quad_02_std_omni_v5_1` | 四足 | `v0385_pace_v5_1` | 30.0 s | 10.00 N·m | 332.4 N (2.86×mg) | V5.1 最新四足标准全向谱 |
| ★ `sim_quad_03_cmd_replay_20261230_165036_v5` | 四足 | `v0385_pace_v5` | 78.0 s | 6.55 N·m | 303.5 N (2.61×mg) | **同策略同指令复现** `real_v5_04` 四足长走段（`178.8..256.8 s`） |
| `sim_quad_04_cmd_replay_20261230_165036_v5_1` | 四足 | `v0385_pace_v5_1` | 78.0 s | 10.00 N·m | 335.8 N (2.89×mg) | V5.1 同指令复现 `real_v5_04` 四足长走段 |
| `sim_biped_01_std_walk_v5` | 双足 | `v0385_pace_v5` | 30.0 s | 10.00 N·m | 334.0 N (2.88×mg) | V5 双足标准工况谱：静立3s→前0.15/0.30→停3s→后-0.15→转±0.30→停 |
| ★ `sim_biped_02_std_walk_v5_1` | 双足 | `v0385_pace_v5_1` | 30.0 s | 10.00 N·m | 306.4 N (2.64×mg) | V5.1 最新双足标准工况谱（低速平顺起步版） |
| ★ `sim_biped_03_std_omni_v5_1` | 双足 | `v0385_pace_v5_1` | 30.0 s | 7.94 N·m | 331.2 N (2.85×mg) | V5.1 双足全向谱（含低速 `0.12`、高速 `0.35`、**侧移 `±0.15 m/s`**、后退、转向） |
| ★ `sim_biped_04_cmd_replay_20261230_165036_v5` | 双足 | `v0385_pace_v5` | 92.0 s | 10.00 N·m | 391.8 N (3.38×mg) | **同策略同指令复现** `real_v5_04` 双足全向段（`82.4..174.4 s`） |
| ★ `sim_biped_05_cmd_replay_20261230_165036_v5_1` | 双足 | `v0385_pace_v5_1` | 92.0 s | 9.84 N·m | 324.8 N (2.80×mg) | V5.1 同指令复现 `real_v5_04` 双足全向段（冲击较 V5 降 ~17%） |
| `sim_trans_01_full_cycle_v5` | 转换 | `v0385_pace_v5` | 24.0 s | 7.70 N·m | 330.3 N (2.85×mg) | V5 连续门控全周期：`biped → transition_down → crawl(0.20) → transition_up → biped` |
| ★ `sim_trans_02_full_cycle_v5_1` | 转换 | `v0385_pace_v5_1` | 24.0 s | 9.33 N·m | 300.8 N (2.59×mg) | V5.1 连续门控全周期：`biped → transition_down → crawl(0.20) → transition_up → biped` |

---

## 3. 坐标系、硬件拓扑与单位约定

### 3.1 坐标系与 IMU 约定
- **机身本体系 (`base_link`)**：采用 **ROS FLU** 右手系：`+X` 朝机器人正前方，`+Y` 朝机器人左侧，`+Z` 朝机器人头顶上方（双足直立时）。
- **世界系 (`world`，仅仿真位置与 GRF)**：`+Z` 竖直向上（重力加速度 $g = [0, 0, -9.81]\ \text{m/s}^2$）。
- **姿态四元数 (`quat_wxyz`)**：标量在前 `[w, x, y, z]`，表示机身本体系相对世界系的旋转 $R_{wb}$。双足直立静止时接近 `[1, 0, 0, 0]`；四足趴姿时躯干前倾约 `80°`，四元数接近 `[0.765, 0, 0.644, 0]`。
- **加速度 (`acc_b`)**：IMU 输出本体系**比力加速度（Specific Force）** $\mathbf{a}_{\text{meas}} = R_{wb}^T(\mathbf{a}_w - \mathbf{g}_w)$，单位 **`m/s²`**（含重力项）：双足静止时 `≈ [0, 0, +9.81]`，四足静止时 `≈ [-9.65, 0, +1.05]`。

### 3.2 23 关节数组顺序（`policy_joint_order`）与执行器规格
所有 `.npz` 中第 2 维长度为 23 的数组均严格按以下 **策略索引 `0..22`** 排列（详见 [`summary/robot_joint_spec.csv`](summary/robot_joint_spec.csv)，连杆质量已同步为 `pikachu_v0385` 称重值）：

| 索引 (`policy_idx`) | 关节名 (`mjcf_joint_name`) | 分组 | 执行器型号 | 内置×外置减速比 | 关节侧力矩限幅 | 关节侧速度限幅 | 软限位 `[min, max]` | `v0385` 子连杆质量 |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `0` | `left_arm_pitch_joint` | 左臂 | DM4310P | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-120°, +120°]` | `0.3865 kg` |
| `1` | `left_arm_roll_joint` | 左臂 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-85°, +27°]` | `0.2657 kg` |
| `2` | `left_arm_yaw_joint` | 左臂 | **DM3507** | `7 × 1.0` | **`±5.0 N·m`** | **`±50 rad/s`** | `[-120°, +120°]` | `0.3872 kg` |
| `3` | `left_elbow_joint` | 左臂 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-80°, +80°]` | `0.2085 kg` |
| `4` | `right_arm_pitch_joint` | 右臂 | DM4310P | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-120°, +120°]` | `0.3808 kg` |
| `5` | `right_arm_roll_joint` | 右臂 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-27°, +85°]` | `0.2657 kg` |
| `6` | `right_arm_yaw_joint` | 右臂 | **DM3507** | `7 × 1.0` | **`±5.0 N·m`** | **`±50 rad/s`** | `[-120°, +120°]` | `0.3872 kg` |
| `7` | `right_elbow_joint` | 右臂 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-80°, +80°]` | `0.2085 kg` |
| `8` | `left_hip_pitch_joint` | 左腿 | DM4310P | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-45°, +115°]` | `0.3824 kg` |
| `9` | `left_hip_roll_joint` | 左腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-5°, +14°]` | `0.4285 kg` |
| `10` | `left_hip_yaw_joint` | 左腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-14°, +14°]` | `0.3909 kg` |
| `11` | `left_knee_joint` | 左腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-25°, +80°]` | `0.4974 kg` |
| `12` | `left_ankle_joint` | 左腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-40°, +55°]` | `0.1042 kg` |
| `13` | `right_hip_pitch_joint` | 右腿 | DM4310P | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-115°, +45°]` | `0.3824 kg` |
| `14` | `right_hip_roll_joint` | 右腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-14°, +5°]` | `0.4285 kg` |
| `15` | `right_hip_yaw_joint` | 右腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-14°, +14°]` | `0.3909 kg` |
| `16` | `right_knee_joint` | 右腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-80°, +25°]` | `0.4974 kg` |
| `17` | `right_ankle_joint` | 右腿 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-55°, +40°]` | `0.1042 kg` |
| `18` | `head_pitch_joint` | 头部 | DM4310 | **`10 × 1.5`** | **`±15.0 N·m`** | `±20 rad/s` | `[-45°, +10°]` | `0.4542 kg` |
| `19` | `head_roll_joint` | 头部 | DM4310 | `10 × 1.0` | `±10.0 N·m` | `±30 rad/s` | `[-10°, +12°]` | `0.1926 kg` |
| `20` | `head_yaw_joint` | 舵机 | DSPower | `1.0` | `±2.0 N·m` | `±5 rad/s` | `[-40°, +40°]` | `2.0000 kg` |
| `21` | `tail_pitch_joint` | 舵机 | DSPower | `1.0` | `±2.0 N·m` | `±5 rad/s` | `[-65°, +10°]` | `0.0891 kg` |
| `22` | `tail_yaw_joint` | 舵机 | DSPower | `1.0` | `±2.0 N·m` | `±5 rad/s` | `[-80°, +80°]` | `0.0000 kg` |

> **关键换算提醒（`head_pitch_joint`）**：日志中 `q / dq / tau` 均为**关节输出轴侧**数值。分析 `head_pitch` 电机本体的轴载与外置小齿轮（20T:30T，1.5:1）齿面载荷时，请按：
> $$\tau_{\text{motor}} = \frac{\tau_{\text{joint}}}{1.5}, \qquad \dot{q}_{\text{motor}} = 1.5\,\dot{q}_{\text{joint}}, \qquad q_{\text{motor}} = 1.5\,q_{\text{joint}}$$

---

## 4. 完整数据字典

### 4.1 `.npz` 200 Hz 原始数组字段
- **公共核心字段**：`t (N,)`, `joint_names (23,)`, `fsm_state (N,)`, `active_policy (N,)`, `estop (N,)`, `q (N,23)`, `q_des (N,23)`, `dq (N,23)`, `dq_des (N,23)`, `tau (N,23)`, `tau_ff (N,23)`, `kp (N,23)`, `kd (N,23)`, `quat_wxyz (N,4)`, `gyro_b (N,3)`, `acc_b (N,3)`, `cmd_vel (N,3)`。
- **仅实机独有字段**：`t_mos (N,23) [°C]`, `t_rotor (N,23) [°C]`, `err_code (N,23)`, `data_age_ms (N,23) [ms]`, `imu_age_ms (N,) [ms]`, `servo_torque (N,3)`, `servo_ticks (N,3)`, `servo_passive (N,)`, `reason (N,)`。
- **仅仿真独有字段**：`ddq (N,23) [rad/s²]`, `power (N,23) [W]`, `base_pos_w (N,3) [m]`, `base_lin_vel_w (N,3) [m/s]`, `base_lin_vel_b (N,3) [m/s]`, `com_pos_w (N,3) [m]`, `grf_left_foot_w / grf_right_foot_w / grf_left_hand_w / grf_right_hand_w / grf_total_w (N,3) [N]`。

### 4.2 `.csv` 列结构（实机 138 列 @ 50 Hz / 仿真 162 列 @ 200 Hz）
- **时间与状态 (5 列)**：`time_s, sample_idx, fsm_state, active_policy, estop`
- **速度指令 (3 列)**：`cmd_vx_m_s, cmd_vy_m_s, cmd_wz_rad_s`
- **姿态与 IMU (13 列)**：`base_roll/pitch/yaw_deg, quat_w/x/y/z, gyro_x/y/z_rad_s, acc_x/y/z_m_s2`
- **整机功率 (2 列)**：`total_mech_power_w, total_abs_mech_power_w`
- **23 关节力学 (115 列)**：`q_rad/<j>, q_des_rad/<j>, dq_rad_s/<j>, tau_nm/<j>, power_w/<j>`
- **仿真扩展真值 (24 列，仅仿真 CSV)**：`base_x/y/z_m, base_vx/vy/vz_b_m_s, com_x/y/z_m, grf_{lf,rf,lh,rh,total}_{x,y,z}_n`

---

## 5. V5 / V5.1 核心结构载荷速览（全 200 Hz 统计）

以下数值直接提取自 `summary/*.csv`（实机按 `fsm_state == "RL_POLICY" & estop == 0` 并按 `active_policy` 分模态聚合，仿真采用 `pikachu_v0385` `11.833 kg`）：

### 5.1 四足工况（`crawl`：V5 实机 `85,043` 帧 vs V5/V5.1 仿真 `43,200` 帧）
1. **前臂肩俯仰（`left/right_arm_pitch_joint`，DM4310P）**：四足最重负载。实机左/右 RMS **`2.54 / 2.37 N·m`**、P99 **`6.04 / 6.72 N·m`**、峰值 **`10.00 / 9.98 N·m`**，转子温度最高 **`56 / 58 °C`**；仿真 RMS `2.85 / 2.63 N·m`、P99 `6.26 / 5.93 N·m` 高度吻合。
2. **前臂手端着地冲击（GRF）**：V5/V5.1 仿真单手均值 ~32–34 N（双前手承担整机约 56% 静重），单手竖向冲击峰值 **`195 ~ 262 N`**（`1.68 ~ 2.25×mg`），水平切向冲击 `66 ~ 112 N`。
3. **头部俯仰（`head_pitch_joint`，1.5:1 外置齿轮）**：称重模型头部 `2.65 kg` 下，实机 RMS **`1.92 N·m`** / P99 **`3.31 N·m`** / 峰值 `4.63 N·m`，仿真 RMS **`2.03 N·m`** / P99 **`3.47 N·m`** / 峰值 `4.19 N·m`（实机-仿真误差仅 ~5%）。

### 5.2 双足工况（`biped`：V5 实机 `66,613` 帧 vs V5/V5.1 仿真 `54,800` 帧）
1. **双腿膝关节（`left/right_knee_joint`，DM4310）**：实机 RMS **`2.44 / 2.41 N·m`**、P99 **`8.48 / 8.10 N·m`**、峰值 **`10.00 N·m`（100% 饱和）**，峰值角速度 `21.3 / 20.0 rad/s`，瞬时功率峰值 `78.2 / 82.5 W`；仿真 RMS `2.07 / 2.13 N·m`、P99 `5.89 / 6.60 N·m`。
2. **双腿髋俯仰与踝关节**：实机髋俯仰 P99 **`6.14 / 6.55 N·m`**（峰值 `10.00 N·m`）；实机左/右踝关节峰值达 **`9.97 / 9.77 N·m`**、左踝瞬时功率峰值 **`116.3 W`**（出现在零速补步与急停瞬态）。
3. **双腿髋横滚（`left/right_hip_roll_joint`）**：实机 RMS `1.31 / 1.32 N·m`、P99 `4.40 / 4.58 N·m`、峰值 `8.39 / 8.19 N·m`；仿真 RMS `1.51 / 1.48 N·m`、P99 `5.03 / 4.93 N·m`。
4. **双足落地冲击（GRF）**：V5 92 s 全向复现总 GRF `Fz` 峰值 **`391.8 N`（3.38×mg）**，单脚峰值 `369.2 N`（3.18×mg）；V5.1 柔顺起步优化后同指令总 GRF 峰值降至 **`324.8 N`（2.80×mg）**、单脚峰值 `318.0 N`（2.74×mg）。结构静强度建议按 **≥ 3.5×mg（~410 N 单足竖向冲击）** 留余量。

### 5.3 姿态转换与扩展技能（`transition_up/down` + `getup/getdown/motion_*/recovery`）
1. **双转四 / 四转双（`joint_load_envelope_transition_v5.csv`，实机 `12,751` 帧 vs 仿真 `9,600` 帧）**：
   - **双腿髋俯仰（`left/right_hip_pitch_joint`）** 承受转换期最大持续弯矩：实机 RMS 高达 **`3.35 / 3.52 N·m`**、P99 **`8.99 / 8.92 N·m`**、峰值 **`9.99 N·m`**，瞬时功率峰值 `93.6 / 99.8 W`。
   - **前臂肩俯仰** 支撑落地：实机 RMS `1.77 / 1.80 N·m`、峰值 `7.50 / 8.22 N·m`；仿真手端着地峰值 `160 ~ 204 N`（`1.38 ~ 1.76×mg`）。
2. **扩展技能（`joint_load_envelope_ext_skills_v5.csv`，实机 `32,048` 帧）**：
   - `getup` 趴起撑地与 `recovery` 倒地自恢复使上肢负载显著高于行走：左/右肩俯仰 RMS **`2.57 / 2.94 N·m`**、P99 **`8.89 / 7.23 N·m`**、峰值 **`10.00 N·m`**；**左肘关节** P99 达 **`6.59 N·m`**、峰值 **`8.53 N·m`**（远高于普通四足行走的 `4.85 N·m`），肘关节支架需按起身/恢复工况校核！
3. **口径防坑提示**：
   - `head_yaw`、`tail_pitch`、`tail_yaw` 为位置舵机，实机无力矩反馈（`tau = 0`），且**实机未安装尾部连杆**；仿真中 `tail_pitch` 的极高 `ddq` 系小虚拟尾根撞限位数值抖动，分析结构载荷时请忽略索引 `21, 22`。

---

## 6. 快速读取示例

### Python（按模态读取 200 Hz `.npz`）
```python
import numpy as np

# 读取 2026-12-30 V5 实机主力集并按模态筛选
d = np.load("logs/real/v5/real_v5_04_20261230_165036.npz", allow_pickle=False)
jnames = list(d["joint_names"])
biped_mask = (d["fsm_state"] == "RL_POLICY") & (d["estop"] == 0) & (d["active_policy"] == "biped")
tau_lk = d["tau"][biped_mask, jnames.index("left_knee_joint")]
print(f"V5 Real Biped left_knee: RMS={np.sqrt(np.mean(tau_lk**2)):.2f} Nm, Max={np.max(np.abs(tau_lk)):.2f} Nm")

# 读取对应 V5 仿真 3D 地面接触反力 (GRF, 11.833 kg)
sim = np.load("logs/sim/biped/sim_biped_04_cmd_replay_20261230_165036_v5.npz", allow_pickle=False)
fz_lf = sim["grf_left_foot_w"][:, 2]
print(f"V5 Sim Left foot Fz: mean={fz_lf.mean():.1f} N, max={fz_lf.max():.1f} N")
```

### MATLAB / Excel（直接读取 `.csv`）
```matlab
T = readtable('logs/sim/biped/sim_biped_05_cmd_replay_20261230_165036_v5_1_200hz.csv', 'VariableNamingRule', 'preserve');
plot(T.time_s, T.("tau_nm/right_knee_joint"));
xlabel('Time (s)'); ylabel('Right Knee Torque (N·m)');
```
