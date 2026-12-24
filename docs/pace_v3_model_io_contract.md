# Pikachu V038 PACE V3 模型输入输出契约与实机数据映射手册

部署包路径：[`03-model-bridge/imported/v038_pace_v3/`](../03-model-bridge/imported/v038_pace_v3/)  
单一真源：[`configs/robot_topology.yaml`](../configs/robot_topology.yaml) · [`configs/actuators/nominal_actuators.yaml`](../configs/actuators/nominal_actuators.yaml) · [`02-real2sim-pace/configs/joint_calibration.yaml`](../02-real2sim-pace/configs/joint_calibration.yaml) · [`policy_meta.yaml`](../03-model-bridge/imported/v038_pace_v3/policy_meta.yaml)

> [!IMPORTANT]
> 所有 4 个 ONNX 模型均已 **100% 移除实机无直接传感器的观测项**（`base_lin_vel`、`stand_hold`、`motion_anchor_pos_b`），运行频率统一 **50 Hz（`dt = 0.02 s`，`sim_dt = 0.005 s`, `decimation = 4`）**，四元数格式统一 **`wxyz`**，归一化层（`EmpiricalNormalization`）已内置于 ONNX 图内部，部署端**直接喂入原始物理单位的 `float32` 张量**即可。

---

## 1. 4 个 ONNX 模型总览

| 模型文件 | 输入名 / 形状 | 输出名 / 形状 | ONNX SHA-256（前 16 位） | 训练起点 & 权重 |
| :--- | :---: | :---: | :--- | :--- |
| `models/biped.onnx` | `obs`: `[1, 78]` | `actions`: `[1, 23]` | `680ceb91842c82b4...` | V3 R01 `model_1500.pt` |
| `models/crawl.onnx` | `obs`: `[1, 80]` | `actions`: `[1, 23]` | `8b2227b4e43bf415...` | V3 R01 `model_1750.pt` |
| `models/transition_down.onnx` | `obs`: `[1, 124]` | `actions`: `[1, 23]` | `62bb6fb931d7fce6...` | V3 R01 `model_1250.pt` |
| `models/transition_up.onnx` | `obs`: `[1, 124]` | `actions`: `[1, 23]` | `344463fbc0783756...` | V3 R01 `model_1500.pt` |

- 所有模型 `history_length = 1`（单帧直接推理），无循环隐藏状态。
- 实机控制主循环在 **50 Hz**（`20 ms`）调用推理，底层达妙 CAN 环推荐 **200~500 Hz** 维持最新 MIT 目标与安全看门狗。

---

## 2. 输入张量逐维定义与实机数据映射

### 2.1 `biped.onnx` — 输入 `obs [1, 78]`（`float32`）

| 索引 | 字段名 | 维度 | 单位 / 坐标系 | 实机数据来源与计算公式 |
| :---: | :--- | :---: | :--- | :--- |
| `0..2` | `base_ang_vel` | 3 | `rad/s`，`base_link` 机体系 | **HiPNUC HI13 IMU**（`/dev/usb_imu`）陀螺仪角速度 `gyro_b`（须经 `mount_rpy_deg` 旋至 `+X前/+Y左/+Z上`）。 |
| `3..5` | `projected_gravity` | 3 | 无量纲单位向量，`base_link` 系 | 由 **HiPNUC HI13 IMU** 四元数 `q_wxyz = [w, x, y, z]` 计算：`R(q)^T · [0, 0, -1]`。静止直立 ≈ `[0, 0, -1]`。 |
| `6..28` | `joint_pos` | 23 | `rad`（相对 `default_joint_pos`） | 20 达妙电机 CAN 编码器 + 3 DSPower 舵机位置反馈，按 **`policy_joint_order`** 排列后计算：`q_robot[i] - default_joint_pos_biped[i]`。其中电机换算 `q_robot = direction * (q_motor - motor_zero_rad)`。 |
| `29..51` | `joint_vel` | 23 | `rad/s` | 20 达妙 `dq_robot = direction * dq_motor`；3 DSPower 舵机取差分速度（或滤波后 `ticks/s × rad_per_tick`），`tail_yaw` 填 `0.0`。 |
| `52..74` | `actions` | 23 | 无量纲（上一帧 raw action） | 上一 50 Hz 周期实际下发给该控制器的 **raw action**（若刚由门控从其他模式切入，按 `(applied_q - default) / scale` 反解，见 `gating.py`）。 |
| `75..77` | `command` | 3 | `[vx, vy, wz]` (`m/s`, `m/s`, `rad/s`) | 遥控器/手柄速度指令。训练范围：`vx ∈ [-0.6, 0.8]`，`vy ∈ [-0.5, 0.5]`，`wz ∈ [-0.5, 0.5]`；实机首测建议限制 `vx ∈ [-0.15, 0.20]`。 |

### 2.2 `crawl.onnx` — 输入 `obs [1, 80]`（`float32`）

| 索引 | 字段名 | 维度 | 单位 / 坐标系 | 实机数据来源与计算公式 |
| :---: | :--- | :---: | :--- | :--- |
| `0..2` | `base_ang_vel` | 3 | `rad/s`，**crawl heading 系** | **注意！** 四足爬行时 `base_link` 的 `+Z` 轴朝前（俯仰 ~80°），`crawl_heading_quat(q_wxyz)` 由 `R(q)·[0,0,1]` 在水平面的 `atan2(y, x)` 构造纯 yaw 四元数 `q_h`；再算 `q_h^{-1} ⊗ (R(q) · gyro_b)`（详见 `policy_core/observations.py`）。 |
| `3..5` | `projected_gravity` | 3 | 无量纲单位向量，`base_link` 系 | 与 `biped` 相同：`R(q_wxyz)^T · [0, 0, -1]`。四足水平趴姿时 ≈ `[-1, 0, 0]` 附近（实际 `rot_wxyz = [0.7648, 0, 0.6442, 0]` 对应 `[-0.985, 0, -0.174]`）。 |
| `6..28` | `joint_pos` | 23 | `rad`（相对 `crawl` 默认姿态） | `q_robot[i] - default_joint_pos_crawl[i]`（**注意 default 与 biped 不同！**）。 |
| `29..51` | `joint_vel` | 23 | `rad/s` | 与 `biped` 相同。 |
| `52..74` | `actions` | 23 | 无量纲 | 上一帧 `crawl` 视角的 raw action。 |
| `75..77` | `command` | 3 | `[vx, vy, wz]`（crawl heading 系） | 手柄指令。训练范围：`vx ∈ [-0.15, 0.50]`，`vy ∈ [-0.08, 0.08]`，`wz ∈ [-0.20, 0.20]`。 |
| `78..79` | `crawl_phase` | 2 | 无量纲 `[-1, 1]` | 内部 50 Hz 步态时钟：`phase = (step_index * 0.02) / 0.66`，`moving = (norm(cmd[:2]) + abs(cmd[2])) > 0.04`，输出 `[sin(2π·phase)·moving, cos(2π·phase)·moving]`。零速停车时为 `[0, 0]`。 |

### 2.3 `transition_down.onnx` / `transition_up.onnx` — 输入 `obs [1, 124]`（`float32`）

| 索引 | 字段名 | 维度 | 单位 / 坐标系 | 实机数据来源与计算公式 |
| :---: | :--- | :---: | :--- | :--- |
| `0..45` | `command` | 46 | `[ref_q(23), ref_qd(23)]` (`rad`, `rad/s`) | 来自部署包本地参考轨迹 `.npz`（`down`: 200 帧 / `4.0 s`，`up`: 252 帧 / `5.04 s`，均 `50 fps`）当前帧 `frame` 的关节目标位置与目标速度（**完全不需外部定位**）。 |
| `46..51` | `motion_anchor_ori_b` | 6 | 6D 旋转矩阵前两列 | 相对参考姿态误差：`q_err = q_robot_wxyz^{-1} ⊗ q_ref_reanchored_wxyz`，取旋转矩阵 `R(q_err)[:, :2]` 按行展平为 6 维。`q_ref_reanchored` 在动作启动时用**启动瞬间的 IMU yaw** 对齐（`yaw_delta = yaw(q_robot) - yaw(q_ref[start])`），**无需任何世界位置 `root_pos_w`**！ |
| `52..54` | `base_ang_vel` | 3 | `rad/s`，`base_link` 机体系 | **HiPNUC HI13 IMU** `gyro_b`。 |
| `55..77` | `joint_pos` | 23 | `rad`（相对 `biped` 默认姿态） | `q_robot[i] - default_joint_pos_biped[i]`（`down` 与 `up` 均以 `biped` 默认角作零点偏移，见 `policy_meta.yaml`）。 |
| `78..100` | `joint_vel` | 23 | `rad/s` | 与 `biped` 相同。 |
| `101..123` | `actions` | 23 | 无量纲 | 上一帧对应过渡控制器的 raw action。 |

---

## 3. 输出张量解码与 23 关节实机下发总表

- **位置目标解码公式**：
  $$q_{\text{des},i} = q_{\text{default},i} + \text{scale}_i \cdot a_{\text{raw},i}, \quad i \in \{0,\dots,22\}$$
- **下发前强制安全钳位**：`q_des[i]` 经 `configs/robot_topology.yaml` 的 `soft_limit_rad`（及头部防撞区间）硬钳位；其中 `tail_yaw_joint`（`p_idx=22`）`action_scale = 0.0` 且训练时锁死为 `0.0 rad`。
- **坐标变换（Robot URDF → 电机侧 MIT / 舵机）**：
  - 达妙电机：`q_motor_des = motor_zero_rad + direction * q_des`，`dq_motor_des = 0.0`，`tau_motor_ff = 0.0`（`kp/kd` 见下表，首次吊装建议整体乘以安全缩放系数 `0.5 → 0.8 → 1.0`）。
  - **MIT 编解码量程红线**：严禁混用 `DM3507`（`12.566 / 50 / 5`）与 `DM4310/P`（`12.5 / 30 / 10`）。

| p_idx | r_idx | `mjcf_name` | 总线/通道 | ID | 型号 | MIT 量程 (P/V/T) | 实机 `dir` | 训练 `kp / kd / eff` | 默认 (biped / crawl) | scale (bi / cr / tr) | STL 软限位 (rad) |
| :---: | :---: | :--- | :--- | :--- | :--- | :--- | :---: | :--- | :--- | :--- | :--- |
| 0 | 10 | `left_arm_pitch_joint` | can_upper/ch0 | `0x31/0xC1` | DM4310P | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / +2.1217 | 0.35 / 0.25 / 0.35 | `[-2.094, +2.094]` |
| 1 | 11 | `left_arm_roll_joint` | can_upper/ch0 | `0x32/0xC2` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | -0.9250 / -1.4923 | 0.30 / 0.25 / 0.30 | `[-1.484, +0.471]` |
| 2 | 12 | `left_arm_yaw_joint` | can_upper/ch0 | `0x33/0xC3` | **DM3507** | **12.566/50.0/5.0** | -1 | 11.65 / 0.742 / 5.0 | +0.0000 / +1.6166 | 0.20 / 0.20 / 0.20 | `[-2.094, +2.094]` |
| 3 | 13 | `left_elbow_joint` | can_upper/ch0 | `0x34/0xC4` | DM4310 | 12.5/30.0/10.0 | **+1** | 8.71 / 0.554 / 10.0 | +0.0000 / +0.4682 | 0.30 / 0.50 / 0.30 | `[-1.396, +1.396]` |
| 4 | 14 | `right_arm_pitch_joint` | can_upper/ch1 | `0x41/0xD1` | DM4310P | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / -2.1217 | 0.35 / 0.25 / 0.35 | `[-2.094, +2.094]` |
| 5 | 15 | `right_arm_roll_joint` | can_upper/ch1 | `0x42/0xD2` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.9250 / +1.4923 | 0.30 / 0.25 / 0.30 | `[-0.471, +1.484]` |
| 6 | 16 | `right_arm_yaw_joint` | can_upper/ch1 | `0x43/0xD3` | **DM3507** | **12.566/50.0/5.0** | -1 | 11.65 / 0.742 / 5.0 | +0.0000 / -1.6166 | 0.20 / 0.20 / 0.20 | `[-2.094, +2.094]` |
| 7 | 17 | `right_elbow_joint` | can_upper/ch1 | `0x44/0xD4` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / -0.4682 | 0.30 / 0.50 / 0.30 | `[-1.396, +1.396]` |
| 8 | 0 | `left_hip_pitch_joint` | can_lower/ch0 | `0x11/0xA1` | DM4310P | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.3748 / +1.7033 | 0.50 / 0.35 / 0.50 | `[-0.785, +2.007]` |
| 9 | 1 | `left_hip_roll_joint` | can_lower/ch0 | `0x12/0xA2` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / -0.0393 | 0.20 / 0.15 / 0.20 | `[-0.087, +0.244]` |
| 10 | 2 | `left_hip_yaw_joint` | can_lower/ch0 | `0x13/0xA3` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / -0.0873 | 0.20 / 0.15 / 0.20 | `[-0.244, +0.244]` |
| 11 | 3 | `left_knee_joint` | can_lower/ch0 | `0x14/0xA4` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.7108 / +0.8009 | 0.50 / 0.30 / 0.50 | `[-0.436, +1.396]` |
| 12 | 4 | `left_ankle_joint` | can_lower/ch0 | `0x15/0xA5` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | -0.3360 / -0.4901 | 0.35 / 0.25 / 0.35 | `[-0.698, +0.960]` |
| 13 | 5 | `right_hip_pitch_joint` | can_lower/ch1 | `0x21/0xB1` | DM4310P | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | -0.3748 / -1.7033 | 0.50 / 0.35 / 0.50 | `[-2.007, +0.785]` |
| 14 | 6 | `right_hip_roll_joint` | can_lower/ch1 | `0x22/0xB2` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / +0.0393 | 0.20 / 0.15 / 0.20 | `[-0.244, +0.087]` |
| 15 | 7 | `right_hip_yaw_joint` | can_lower/ch1 | `0x23/0xB3` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / +0.0873 | 0.20 / 0.15 / 0.20 | `[-0.244, +0.244]` |
| 16 | 8 | `right_knee_joint` | can_lower/ch1 | `0x24/0xB4` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | -0.7108 / -0.8009 | 0.50 / 0.30 / 0.50 | `[-1.396, +0.436]` |
| 17 | 9 | `right_ankle_joint` | can_lower/ch1 | `0x25/0xB5` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.3360 / +0.4901 | 0.35 / 0.25 / 0.35 | `[-0.960, +0.698]` |
| 18 | 18 | `head_pitch_joint` | can_upper/ch1 | `0x51/0xE1` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / -0.7461 | 0.25 / 0.25 / 0.25 | `[-0.785, +0.174]` |
| 19 | 19 | `head_roll_joint` | can_upper/ch1 | `0x52/0xE2` | DM4310 | 12.5/30.0/10.0 | -1 | 8.71 / 0.554 / 10.0 | +0.0000 / +0.0000 | 0.25 / 0.25 / 0.25 | `[-0.174, +0.209]` |
| 20 | 20 | `head_yaw_joint` | servo_bus | `SERVO#1` | DSPOWER (BAM m1) | 位置舵机 (0..4095) | +1 (待测) | 80.00 / 0.400 / 2.0 | +0.0000 / +0.0000 | 0.25 / 0.25 / 0.25 | `[-0.698, +0.698]` |
| 21 | 21 | `tail_pitch_joint` | servo_bus | `SERVO#2` | DSPOWER | 位置舵机 (0..4095) | +1 (待测) | 11.65 / 0.742 / 3.0 | +0.0000 / -2.0071 | 0.25 / 0.25 / 0.26 | `[-1.135, +0.174]` |
| 22 | 22 | `tail_yaw_joint` (锁死桩) | servo_bus | `SERVO#3` | DSPOWER | 位置舵机 (0..4095) | +1 (待测) | 11.65 / 0.742 / 3.0 | +0.0000 / +0.0000 | 0.00 / 0.00 / 0.00 | `[-1.396, +1.396]` |

---

## 4. 上机前必查红线

1. **方向真源（已统一）**：20 颗达妙电机实机对齐方向（仅 `left_elbow = +1`，其余 19 颗 `-1`）已在 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)、[`joint_calibration.yaml`](../02-real2sim-pace/configs/joint_calibration.yaml) 与 [`real2twin_mapping.yaml`](../digital_twin/configs/real2twin_mapping.yaml) **三源一致**；3 颗 DSPower 舵机仍为待测状态（`verified_direction: false`）。
2. **IMU 安装角验证**：开机静止直立时确认 `projected_gravity ≈ [0, 0, -1]`；前倾时 `projected_gravity[0] < 0`；逆时针左转时 `base_ang_vel[2] > 0`。
3. **头部与四足安全钳位**：`head_pitch ∈ [-45°, +10°]`、`head_roll ∈ [-10°, +12°]`；四足 `crawl` 起姿有 5 处超出当前硬件 STL 软限位（BUG-055），首测建议锁定 `biped` 模式。
4. **舵机临时策略（BUG-077）**：在 `head_yaw / tail_pitch / tail_yaw` 完成角度比例（270° vs 360°）与方向标定前，部署端可暂将 `joint_pos/vel` 中 3 颗舵机通道锁零（`0.0`），并禁用舵机写入或只保持零位。
5. **物理保护**：首次吊装离地 10~20 cm、先验证 `DAMPING` 纯阻尼与单轴微幅方向，急停开关触手可及。
