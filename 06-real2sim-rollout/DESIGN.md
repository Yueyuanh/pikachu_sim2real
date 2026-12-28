# 06-real2sim-rollout 详细技术方案与数学规范

本文档记录 Pikachu V038 **基于实机黑匣子日志的反向短时仿真推演（Real2Sim Short-Horizon Rollout）** 的完整工程设计、数学建模、状态初始化算法、误差指标体系以及面向 Viser 的交互式可视化架构。

---

## 1. 背景与设计目标

在 Stage 01~05 中，我们已经完成：
- Stage 02 悬吊 PACE 辨识（20 达妙 + BAM `head_yaw`）；
- Stage 03/04 纯本体感知 PACE V3 四模型包（`biped` 78D / `crawl` 80D / `down` 124D / `up` 124D）；
- Stage 05 200 Hz 实机黑匣子录包（`05-real-deploy/telemetry/recordings/*.npz`）。

但在真机联调（尤其是 `biped` 与 `crawl` 着地测试）过程中，仅靠悬吊辨识和整机视频存在四个盲区：
1. **误差归因困难**：实机晃动、顶限位或触发保护时，难以区分是部署软件链路 Bug（观测/增益/限幅）、执行器重载失配、质心/接触失配，还是 RL 策略本身在实机分布外状态（OOD）泛化不足。
2. **悬吊辨识不含接触与整机质心**：电池/线束导致的质心偏移（CoM offset）、足底摩擦、落地冲击下的齿轮箱阻尼与电流响应无法在悬吊台架辨识。
3. **长时开环仿真必然发散**：实机无外部动捕，缺少精确的浮动基世界坐标与线速度，长时开环推演会因接触相位微差迅速发散。
4. **缺少零风险的“实机高危状态回归集”**：无法在新模型上机前先用实机真实到达过的边缘状态做离线验证。

因此，本模块采用 **多打靶滑窗短时推演（Multiple-Shooting / Sliding-Window Short-Horizon Rollout）** 架构，直接复用 `04-sim2sim-onnx/policy_core` 与 `03-model-bridge/imported/v038_pace_v3/scene.xml`，零 `mjlab` 依赖，在 200 Hz 物理步长上精准对齐实机黑匣子。

---

## 2. 数据契约与通道对齐

实机黑匣子 `.npz` 由 `05-real-deploy/telemetry/blackbox.py` 以 **200 Hz（中位周期 `5.0 ms`）** 录制，与 MuJoCo `sim_dt = 0.005 s` 1:1 对齐。关键字段映射如下：

| 黑匣子字段 | 形状 | 物理含义 | MuJoCo / 策略映射说明 |
| :--- | :---: | :--- | :--- |
| `t` | `(N,)` | 单调时间戳 (s) | 步长 $\Delta t_k = t_{k+1} - t_k \approx 0.005\text{ s}$ |
| `q`, `dq`, `tau` | `(N, 23)` | 23 轴实测角/角速度/力矩（policy 序） | 对应 `qpos[qpos_adr]`, `qvel[dof_adr]`, `actuator_force[act_ids]` |
| `q_des`, `dq_des`, `tau_ff` | `(N, 23)` | 实际下发位置/速度/前馈力矩 | L1 开环控制输入 |
| `kp`, `kd` | `(N, 23)` | 实际下发 MIT 刚度/阻尼 | 0..19 为 20 达妙实发增益；20..22 为舵机（日志中恒为 0） |
| `quat_wxyz`, `gyro_b`, `acc_b` | `(N, 4/3/3)` | HI13 IMU（已旋至 `base_link` 系） | `scene.xml` 中 `imu` site 位姿为单位阵，直接对应 `qpos[3:7]` 与 `qvel[3:6]` |
| `cmd_vel` | `(N, 3)` | 遥控器指令 `[vx, vy, wz]` | L0 / L2 策略输入 |
| `servo_torque`, `servo_passive` | `(N, 3)/(N,)` | 3 颗 DSPower 舵机上电与被动标志 | 用于正确设置仿真中 3 颗舵机执行器刚度 |
| `data_age_ms`, `imu_age_ms` | `(N, 23)/(N,)` | 电机 CAN / IMU 反馈年龄 (ms) | 用于诊断通信掉线及真实延迟回放注入 |
| `fsm_state`, `active_policy` | `(N,)` | 部署状态机与激活模型名 | 自动切分 `RL_POLICY` / `STAND_UP` / `DAMPING` 连续段 |

### 关键对齐细节（防坑点）
1. **达妙 vs 舵机增益处理**：
   - 达妙 20 轴（`0..19`）：在 `log_gains` 模式下，严格将实机每帧记录的 `kp[t], kd[t], dq_des[t], tau_ff[t]` 映射到 MuJoCo 仿射执行器：
     $$\tau_i = \text{clip}\!\Big(k_{p,i}(q_{\text{des},i} - q_i) + k_{d,i}(\dot{q}_{\text{des},i} - \dot{q}_i) + \tau_{\text{ff},i},\ -\tau_{\max,i},\ \tau_{\max,i}\Big)$$
     对应 `gainprm[i, 0] = kp`, `biasprm[i, 0] = kd * dq_des + tau_ff`, `biasprm[i, 1] = -kp`, `biasprm[i, 2] = -kd`。当 `kp = 0`（如 `DAMPING` 或 `E_STOP`）时自动退化为纯阻尼或零力矩，无除零风险。
   - DSPower 3 舵机（`20..22`）：由于黑匣子中舵机的 `kp/kd` 恒记为 `0`，引擎会检查 `servo_passive[t]` 与 `servo_torque[t, k]`：
     - 若被动或扭矩关闭 → 仿真中对应执行器 `kp = 0, kd = 0`（保留被动摩擦/阻尼）；
     - 若上电使能 → 恢复 `scene.xml` 中标定的 BAM / 舵机刚度阻尼，并跟踪 `q_des[t, 20:23]`（可选支持将未装尾部 `tail_pitch/tail_yaw` 锁零，与 BUG-098 保持一致）。
2. **增益漂移自动告警**：加载日志时自动对比实机 `kp/kd` 与 `scene.xml` 训练默认增益，高亮显示偏差（例如双足日志中左右 `arm_yaw` 实发 `kp=7.0, kd=0.35` vs 训练 `11.65 / 0.742`）。

---

## 3. 浮动基缺失状态初始化（`state_init.py`）

实机黑匣子缺失两项 MuJoCo 自由关节状态：世界位置 `root_pos_w = [x, y, z]` 与机身线速度 `root_lin_vel_w = [vx, vy, vz]`。

### 3.1 精确碰撞几何 FK 贴地高度 $z_0$
在任意窗口起点 $t_0$：
1. 先置 `qpos[0:3] = [0, 0, 0.5]`、`qpos[3:7] = normalize(quat_wxyz[t0])`、`qpos[qpos_adr] = q_real[t0]`，调用 `mj_kinematics`。
2. 遍历所有属于机器人的碰撞几何体（`geom_bodyid > 0` 且 `contype | conaffinity != 0`），按精确几何类型计算世界系最低点 $z_{\min}$：
   - **Mesh (`mjGEOM_MESH`)**：将 `mesh_vert` 经 `geom_xmat` 与 `geom_xpos` 变换至世界系，取所有顶点 `z` 的最小值；
   - **Capsule (`mjGEOM_CAPSULE`，如 10 根脚底胶囊 `left/right_foot1..5_collision`)**：计算胶囊局部 $\pm h$ 轴两端点在世界系的 `z`，再减去胶囊半径 $r$；
   - **Box / Sphere / Cylinder**：分别计算 8 个角点或包络球最低点。
3. 令：
   $$z_0 = 0.5 - z_{\min} + \epsilon_{\text{clear}} \quad (\epsilon_{\text{clear}} = 0.0005\text{ m})$$
   使最低触地表面恰好轻触地面且**零深穿透**，消除第 1 步接触求解器弹出伪影。

### 3.2 支撑端无滑移初速度 $v_0$ 估计
在完成贴地放置后，提供两种模式（可在 UI 与 CLI 切换）：
- **`kinematic_contact`（默认推荐）**：
  1. 先设 `qvel[0:3] = 0`、`qvel[3:6] = gyro_b[t0]`、`qvel[dof_adr] = dq_real[t0]`，调用 `mj_forward`。
  2. 计算所有候选支撑点（`left_foot`, `right_foot`, `left_hand`, `right_hand` 站点及距地面高度 $\le 0.025\text{ m}$ 的触地连杆最低点）的离地间隙与在 `v_base = 0` 下的世界线速度 $v_{c,\text{rel}}$。
  3. 选取处于触地高度阈内的支撑点（若均离地则取最低点），按离地间隙加权求均值，由无滑移约束 $v_{\text{base}} + v_{c,\text{rel}} = 0$ 反推：
     $$v_{0,xy} = \text{clip}\!\left(-\sum_c w_c\, v_{c,\text{rel},xy},\ -1.5,\ 1.5\right), \quad v_{0,z} = \text{clip}\!\left(-\sum_c w_c\, v_{c,\text{rel},z},\ -0.3,\ 0.3\right)$$
- **`zero`**：直接令 `qvel[0:3] = 0`，适用于静态站立或排除运动学速度估计噪声的对照实验。

---

## 4. 三级推演模式（`physics_rollout.py`）

### 4.1 L0：纯策略单步一致性核对（Policy Parity）
- 在窗口 $[t_0, t_0 + H]$ 内以 50 Hz（每 4 帧）从实机日志构造 `RobotState`，调用 `policy_core.observations.ObservationBuilder` 与 `OnnxPolicySession` 计算离线策略输出 $q_{\text{des}}^{\text{onnx}}$。
- 注意：`actions` 历史项从上一控制步的实机 $q_{\text{des}}^{\text{real}}$ 按 $(q_{\text{des}} - q_{\text{default}}) / \text{scale}$ 反解（与 `gating.py` 一致）；可选屏蔽未装尾部（BUG-098）或 `hold_zero` 舵机通道。
- 对比 $e_{L0}(t) = q_{\text{des}}^{\text{onnx}}(t) - q_{\text{des}}^{\text{real}}(t)$，瞬间识别部署侧观测、归一化、坐标或钳位差异。

### 4.2 L1：开环动作短时物理推演（Open-Loop Action Replay）
- 初始化 MuJoCo 到 $t_0$ 实机状态，预填充各关节延迟环为 $q_{\text{des}}(t_0)$，初始化 `HeadPitchBacklash` 转子状态为 $(q_0, \dot{q}_0)$。
- 每个 200 Hz 物理步 $k = 0 \dots K-1$：
  1. 读取实机控制量 `q_des[k], dq_des[k], kp[k], kd[k], tau_ff[k]`（支持切换为 `bundle_gains` 做反事实对照）；
  2. 支持可选 **额外延迟步数** 或 **按实机 `data_age_ms[k]` 动态延迟查找**；
  3. 支持在线注入 **Real2Sim 物理参数覆盖**：
     - 机身 CoM 偏移 `com_offset_xyz`（平移 `base_link` 的 `body_ipos`）；
     - 地面摩擦系数 `ground_friction`；
     - 关节阻尼倍率 `damping_scale`、关节干摩擦倍率 `friction_scale`、电机增益倍率 `kp_scale / kd_scale`；
     - 头部俯仰齿隙开关与空行程角度；
  4. 调用 `mj_step` 推演 1 步（`5 ms`），记录仿真 `(q, dq, tau, root_pos, quat_wxyz, gyro_b, projected_gravity, com_pos, contact_forces)`。
- 同时计算一份 **纯运动学实机参考轨迹（Real Ghost）**：逐帧放置实机 `q_real[k]` 与 `quat_wxyz[k]`，将水平 `(x, y)` 锚定在仿真机身（或起点）以便 3D 重叠/并排直观对比动作与姿态差异。

### 4.3 L2：闭环策略短时物理推演（Closed-Loop Policy Rollout）
- 同样从实机 $t_0$ 真实状态初始化 MuJoCo，但未来 $H$ 秒不再喂入实机 `q_des`，而是每 4 个物理步（50 Hz）将**仿真自身的观测**送入 `OnnxPolicySession`（`biped.onnx` 或 `crawl.onnx`），指令 `cmd_vel` 默认沿用实机日志同步时刻的遥控器指令（也可在界面覆盖）。
- 输出宏观生存与稳定指标：是否倾倒（机身倾角 > 55° 或机身触地）、最大倾角误差、是否触发 STL 软限位、峰值力矩、与实机轨迹的步态偏离度。

---

## 5. 误差指标、滑窗批量评估与参数敏感度扫描（`metrics.py`）

### 5.1 单窗口核心指标（支持跳过前 `warmup_s = 0.05 s` 接触瞬态）
- **关节位置误差**：全局与逐轴 `q_rmse_deg`、`q_max_err_deg`，以及 Top-5 最差关节排名；
- **关节速度与力矩误差**：`dq_rmse_rad_s`、`tau_rmse_nm`、`tau_bias_nm`（区分随机误差与零点/重力偏置）；
- **机身姿态与角速度误差**：
  - `proj_grav_rmse`（$\|g_b^{\text{sim}} - g_b^{\text{real}}\|_2$ 均方根，不受 yaw 漂移影响）；
  - `tilt_rmse_deg`（重力向量夹角误差）；
  - `gyro_rmse_rad_s`（三轴角速度残差）；
- **数据质量与潜在外力提示**：计算静止/支撑期实机力矩与仿真力矩比例、增益是否偏离训练配置、是否存在 CAN 超时毛刺（`data_age_ms > 20 ms`）或急停标记。

### 5.2 滑窗批量评估（Batch Sliding Window）
- 沿选定连续段以窗口 $H$（默认 `0.8 s`）、步长 `stride`（默认 `0.4 s`）生成所有短窗并并行/顺序跑完。
- 汇总全段分布（中位数 / P90 / 最差窗口索引），支持一键定位 **误差最大窗口** 与 **急停前高危窗口**。

### 5.3 Real2Sim 物理参数敏感度扫描（Parameter Sensitivity Sweep）
- 在代表性窗口（或多窗口集合）上对关键未标定物理因子执行一维/网格扫描：
  - `com_offset_x`（前后质心偏移 `[-3, +3] cm`）
  - `com_offset_y`（左右质心偏移 `[-2, +2] cm`）
  - `ground_friction`（`[0.3, 1.4]`）
  - `damping_scale`（`[0.5, 2.0]`）
  - `extra_delay_steps`（`[0, 3]` 步 @ 200 Hz）
- 输出综合损失 $J = w_q\,\text{RMSE}_q + w_g\,\text{RMSE}_{g} + w_\omega\,\text{RMSE}_\omega + w_\tau\,\text{RMSE}_\tau$ 对各参数的敏感度排序与最优建议值，为下一轮训练（PACE V4）或硬件标定提供量化依据。

---

## 6. Viser 3D 双机器人可视化与控制界面架构

界面设计沿用 `04-sim2sim-onnx/mujoco_harness/viser_viewer.py` 的原生 Viser 架构：

1. **双机器人 3D 渲染**：
   - `/sim/geom_*`：实色 Pikachu 网格（仿真推演轨迹）；
   - `/real/geom_*`：半透明青蓝色幽灵网格（实机录包姿态），支持 **重叠（Overlay） / 并排（Side-by-Side） / 仅仿真 / 仅实机**；
   - `/markers/sim_com` & `/markers/real_com`：仿真与实机 CoM 地面投影球及偏差连线，直观观察重心前倾/侧偏。
2. **右侧 Viser 浮动控制栏**：
   - **录包与片段**：选择 `.npz` 录包、自动切分的 `RL_POLICY`/`STAND_UP` 连续段、一键跳至「急停前 2s」「最差窗口」；
   - **推演模式与时间窗**：`L1 开环` / `L2 闭环` / `L0+L1 联合`、模型版本（`v3/v4/v2`）、`t0` 起点、窗口长度 `H`、初速估计模式、增益来源；
   - **Real2Sim 物理参数**：CoM `dx/dy/dz`、摩擦 `μ`、阻尼/摩擦倍率、额外延迟步数、实机 `data_age_ms` 注入、头部背隙、一键参数灵敏度扫描与全段滑窗评估；
   - **播放与视图**：播放/暂停/单步/循环、倍速 `0.1x~2.0x`、精确到 `5 ms` 的帧进度滑条、双机显示模式、视角跟踪与复位；
   - **实时诊断卡**：HTML 摘要卡片展示当前窗口 RMSE、最差关节 Top-3、增益差异提醒与扫描结果。
3. **底部交互式数据对比面板（`web_assets/rollout_dock.*`）**：
   - 通过 Viser `RunJavascriptMessage` 注入，利用隐藏 HTML DOM 与 Text Bridge 与后端双向通信（与 `04-sim2sim-onnx` 相同机制，零额外端口）；
   - 高清 Canvas 同步绘制整段短窗曲线：**Real（青蓝实线） vs Sim（琥珀橙实线/虚线） vs `q_des`（灰色点线）**，并带实时移动的播放时间游标；
   - 支持点击画布任意时刻直接跳转 3D 机器人到该帧；支持点击 **23 轴误差排行柱状图** 直接切换对应关节波形；支持切换 `角度 q` / `速度 dq` / `力矩 tau` / `IMU 姿态 RPY` / `重力投影` / `陀螺仪` / `L0 策略偏差`。
