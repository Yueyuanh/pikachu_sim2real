> 2026-12-19：机械与标定原理保留。当前采集、拟合和现场门禁请按 [TWIN_FIRST_WORKFLOW.md](TWIN_FIRST_WORKFLOW.md) 执行；头部/舵机暂排除，默认后端为数字孪生。

# Pikachu V038 Real2Sim-PACE 完整现场安全操作手册

> **核心原则**：**先离线演练 → 再无力矩标定方向与限位零点 → 再单关节小幅首动 → 再单肢体 → 再半身正式采集 → 最后全机联动**。
> 严禁跳过零点与方向验证直接上电，严禁跳过低级别直接整机扫频！

- **适用机型**：Pikachu V038（23-DoF：20 颗达妙电机 + 3 颗德晟 DSPower 舵机，全部 `external_gear_ratio = 1.0` 无外置减速比）
- **配置唯一真源（SSOT）**：
  - 硬件总线与 ID：[`configs/robot_topology.yaml`](../../configs/robot_topology.yaml)
  - 电机 MIT 量程：[`configs/actuators/nominal_actuators.yaml`](../../configs/actuators/nominal_actuators.yaml)
  - V038 STL 安全限位与扫频参数：[`02-real2sim-pace/configs/pace_v038.yaml`](../configs/pace_v038.yaml)
  - 实机方向与零点偏置档案：[`02-real2sim-pace/configs/joint_calibration.yaml`](../configs/joint_calibration.yaml)
- **参考工程**：`reference/pace-sim2real-mjlab` 与 `pikachu_playground/mjlab_pikachu/src/mjlab/sysid`

---

## 一、工程架构与 Real2Sim 闭环总览

本工程将双路 `USB2CANFD_D` 实机硬件采集、机械限位偏置零点标定、8 重实时安全护栏、200 Hz 严格均匀重采样与上游 `mjlab_pikachu` 的 GPU 并行 CMA-ES 拟合无缝打通：

![06 · 02-real2sim-pace 端到端工程架构与 Real2Sim 闭环数据流](images/06_pace_real2sim_architecture.png)

1. **硬件层**：直接复用 Stage 01 已通过 3 电机 `1550.6 Hz / max 0.75 ms` 实测验证的 [`01-motors/dmcan_fd/dmcan_bus.py`](../../01-motors/dmcan_fd/dmcan_bus.py)，严格隔离 `DM4310P / DM4310 (12.5/30/10)` 与 `DM3507 (12.566/50/5)` 编解码量程。
2. **数据契约**：采集后自动截取纯 Chirp 有效段并重采样到严格 `dt = 0.005 s (200 Hz)`，产出与 `pace-sim2real-mjlab` / `mjlab.sysid` 100% 兼容的纯张量 `chirp_data.pt`（`{"time", "dof_pos", "des_dof_pos"}`，支持 `weights_only=True` 安全加载），同时完整留存黑匣子 `raw_hardware_log.npz`。
3. **回灌闭环**：拟合并通过验收门禁后，自动回写 [`configs/actuators/identified_pace.yaml`](../../configs/actuators/identified_pace.yaml) 并生成 `export_to_mjlab/v038_pace_export.json` 供上游 `mjlab_pikachu` 重训策略。

---

## 二、机器人悬空摆放要求与通电前检查

PACE 系统辨识要求**固定基座悬空自由摆动**（无地面接触力干扰，以纯净激励惯量、阻尼、库伦摩擦与通信延迟）。摆姿与工装必须严格满足以下要求：

![01 · Pikachu V038 悬空吊装摆放要求与三大关键基准姿态对比](images/01_hanging_rig_and_poses.png)

### 2.1 三大基准姿态务必分清（极易踩坑！）

| 姿态名称 | 物理外观 | 关键角度 | 用途 |
| :--- | :--- | :--- | :--- |
| **姿态 A · URDF 零位 (`q = 0`)** | **直腿竖直 + 双臂水平左右平举（T-pose）**，脚底严格水平，大头正视前方 | 全部 23 关节 = `0.0°` | URDF/MJCF 坐标系数学零点；⚠️ **`arm_roll = 0°` 是平举，绝不是贴体下垂！** |
| **姿态 B · 悬空 PACE 无干涉中性态** | 抬头 `-13°`、双臂向下外展 `±30°`、双腿微外展 `±5°` + 微屈膝 `±20°`、尾巴 `-28°` | 见 `pace_v038.yaml` `chirp_center_deg` | **Stage 02 悬空扫频默认工作中心**；234 对真实凹面 STL 实测全程最小净空 `7.50 mm` |
| **姿态 C · 双足默认站立态 (`BIPED`)** | 微蹲站立、双臂贴体下垂 `∓53°` | `hip_pitch ±21.5°`, `knee ±40.7°`, `ankle ∓19.3°`, `arm_roll ∓53.0°` | 仅 Stage 05 落地站立使用，**不要直接在此姿态下做全机扫频** |

### 2.2 现场摆放 6 项硬性检查清单（每次通电前逐项确认）

- [ ] **1. 躯干刚性固定**：龙门架/工装夹具必须锁紧在 **`base_link` 躯干核心骨架**上（严禁只吊脖子、挂头部或用软绳晃荡吊挂！）；在 2.5 Hz 扫频时躯干晃动应 `< 3 mm`。
- [ ] **2. 立体安全净空**：脚底距离地面/桌面 **`≥ 25 cm`**（推荐 `base_link` 离地 `65 cm`）；机器人四周半径 **`≥ 45 cm`** 内清空立柱、桌角、工具与杂物。
- [ ] **3. 线束松弛防拉扯**：24V 主电源线与两路 CAN 线束统一从躯干后/上方引出并加装应力释放卡扣，预留 `≥ 25 cm` 柔和弧度，确认双臂摆动、大头仰俯、尾巴摆动均不会勾挂线束。
- [ ] **4. 独立硬件急停**：24V 供电干路必须串联**触手可及的机械急停拍钮或电源空开**。软件 `Ctrl+C` 和实时护栏只是第二道防线，不可替代物理断电！
- [ ] **5. 双路 CAN 硬件核对**：确认两台 `USB2CANFD_D` 均已升级至 **V2 固件**（否则会触发 `BUG-021`），并按序列号接入对应总线：
  - `can_lower` (`SN=B0CA927B448C54187977A7A4D8AA1E98`) → 下半身双腿 10 颗电机（`ch0` 左腿 `0x11~0x15`、`ch1` 右腿 `0x21~0x25`）
  - `can_upper` (`SN=987313FA003F94271B301410CE4E9CE7`) → 上半身双臂 8 颗 + 头部 2 颗（`ch0` 左臂 `0x31~0x34`、`ch1` 右臂 `0x41~0x44` + 头部 `0x51~0x52`）
  - （台架过渡期若只接 1 台双通道 `USB2CANFD_D`，可在命令行加 `--bus-mode single_adapter`，自动映射 `ch0=can_lower, ch1=can_upper`。）
- [ ] **6. 可调电源限流保护**：首次单关节/单肢体测试强烈建议使用台式可调直流稳压电源（**24.0 V**）：
  - L1 只读巡检 / 标定：限流 `3 A`
  - L2 单关节首动：限流 `5 ~ 8 A`
  - L3 单肢体分组：限流 `10 ~ 12 A`
  - L4 半身 / L5 全机：限流 `15 ~ 25 A`（或接入带过流保护的 6S 电池）

---

## 三、全机 23 关节限位分层与安全参数设置

> **为什么不能直接用 XML 硬限位？**
> 我们在 `mjlab_pikachu` 中对 234 对真实凹面 STL 网格做了 2,400 组全身随机运动蒙特卡洛扫描（详看 [`docs/v038_rom_and_interference.md`](../../docs/v038_rom_and_interference.md)）：
> - 直接在 XML 理论限位内随机运动：自碰撞率高达 **`82.7%`**（头号杀手：`手臂 ↔ 大头 68.6%`）；
> - 收紧至 1D 实测安全软限位（`Safe Box`）：单轴净空 `≥ 5 mm`，仅剩极端双肢联动；
> - 收紧至推荐悬空扫频框（`Chirp Box`）：**600 组全机 23 关节随机组合 `0.0%` 碰撞、最小净空 `7.11 mm`**！

![04 · Pikachu V038 全机 23 关节限位分层图](images/04_joint_limits_and_chirp_boxes.png)

### 3.1 全机 23 关节安全限位、扫频参数与 MIT 增益速查表

| 关节名（简名 / MJCF 名） | CAN / 舵机 | 型号 (量程 P/V/T) | XML 硬限位 [°] | **STL 安全软限位 [°]** | **悬空 Chirp 中心±幅值 [°]** | L2 首动(40%) [°] | 正式增益 `(Kp, Kd)` | 软限力矩 / 速度 | 推荐标定法 |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `left_hip_pitch` (`_joint`) | `0x11/0xA1` | DM4310P (`12.5/30/10`) | `[-139.8, +139.8]` | **`[-45, +115]`** | `+10 ± 22` (`[-12, +32]`) | `+10 ± 8.8` | `(10.0, 1.0)` | `5.0 Nm / 6.5` | 工装直腿 `0°` |
| `left_hip_roll` (`_joint`) ⚠️ | `0x12/0xA2` | DM4310 (`12.5/30/10`) | `[-14.9, +14.9]` | **`[-5, +14]`** | `+5 ± 6` (`[-1, +11]`) | `+5 ± 2.4` | `(8.0, 0.8)` | `4.0 Nm / 4.0` | 双限位 / 外限 `+14.9°` |
| `left_hip_yaw` (`_joint`) | `0x13/0xA3` | DM4310 (`12.5/30/10`) | `[-14.9, +14.9]` | **`[-14, +14]`** | `0 ± 10` (`[-10, +10]`) | `0 ± 4.0` | `(8.0, 0.8)` | `4.0 Nm / 4.0` | 双限位 / 外限 `+14.9°` |
| `left_knee` (`_joint`) | `0x14/0xA4` | DM4310 (`12.5/30/10`) | `[-30.0, +90.0]` | **`[-25, +80]`** | `+20 ± 22` (`[-2, +42]`) | `+20 ± 8.8` | `(10.0, 1.0)` | `5.0 Nm / 6.5` | 双限位 / 前限 `-30.0°` |
| `left_ankle_pitch` (`left_ankle_joint`) | `0x15/0xA5` | DM4310 (`12.5/30/10`) | `[-45.3, +60.2]` | **`[-40, +55]`** | `+5 ± 22` (`[-17, +27]`) | `+5 ± 8.8` | `(6.0, 0.6)` | `3.5 Nm / 6.5` | 双限位 / 上勾 `-45.3°` |
| `right_hip_pitch` (`_joint`) ⚠️ | `0x21/0xB1` | DM4310P (`12.5/30/10`) | `[-139.8, +139.8]` | **`[-115, +45]`** | `-10 ± 22` (`[-32, +12]`) | `-10 ± 8.8` | `(10.0, 1.0)` | `5.0 Nm / 6.5` | 工装直腿 `0°` |
| `right_hip_roll` (`_joint`) ⚠️ | `0x22/0xB2` | DM4310 (`12.5/30/10`) | `[-14.9, +14.9]` | **`[-14, +5]`** | `-5 ± 6` (`[-11, +1]`) | `-5 ± 2.4` | `(8.0, 0.8)` | `4.0 Nm / 4.0` | 双限位 / 外限 `-14.9°` |
| `right_hip_yaw` (`_joint`) | `0x23/0xB3` | DM4310 (`12.5/30/10`) | `[-14.9, +14.9]` | **`[-14, +14]`** | `0 ± 10` (`[-10, +10]`) | `0 ± 4.0` | `(8.0, 0.8)` | `4.0 Nm / 4.0` | 双限位 / 外限 `-14.9°` |
| `right_knee` (`_joint`) ⚠️ | `0x24/0xB4` | DM4310 (`12.5/30/10`) | `[-90.0, +30.0]` | **`[-80, +25]`** | `-20 ± 22` (`[-42, +2]`) | `-20 ± 8.8` | `(10.0, 1.0)` | `5.0 Nm / 6.5` | 双限位 / 前限 `+30.0°` |
| `right_ankle_pitch` (`right_ankle_joint`) ⚠️ | `0x25/0xB5` | DM4310 (`12.5/30/10`) | `[-60.2, +45.3]` | **`[-55, +40]`** | `-5 ± 22` (`[-27, +17]`) | `-5 ± 8.8` | `(6.0, 0.6)` | `3.5 Nm / 6.5` | 双限位 / 上勾 `+45.3°` |
| `left_arm_pitch` (`_joint`) | `0x31/0xC1` | DM4310P (`12.5/30/10`) | `[-135, +135]` | **`[-120, +120]`** | `0 ± 25` (`[-25, +25]`) | `0 ± 10.0` | `(8.0, 0.8)` | `4.0 Nm / 7.0` | 垂面工装 `0°` |
| `left_arm_roll` (`_joint`) 🔴 | `0x32/0xC2` | DM4310 (`12.5/30/10`) | `[-90, +90]` | **`[-70, +30]`** | `-30 ± 20` (`[-50, -10]`) | `-30 ± 8.0` | `(8.0, 0.8)` | `4.0 Nm / 6.0` | 下垂限位 `-90.0°` |
| `left_arm_yaw` (`_joint`) ⚠️ | `0x33/0xC3` | **DM3507 (`12.566/50/5`)** | `[-135, +135]` | **`[-120, +120]`** | `0 ± 25` (`[-25, +25]`) | `0 ± 10.0` | **`(4.0, 0.3)`** | **`1.8 Nm` / 7.0** | 肘轴朝前 `0°` |
| `left_elbow` (`_joint`) | `0x34/0xC4` | DM4310 (`12.5/30/10`) | `[-90, +90]` | **`[-80, +80]`** | `0 ± 25` (`[-25, +25]`) | `0 ± 10.0` | `(8.0, 0.8)` | `3.5 Nm / 7.0` | 大小臂拉直 `0°` |
| `right_arm_pitch` (`_joint`) ⚠️ | `0x41/0xD1` | DM4310P (`12.5/30/10`) | `[-135, +135]` | **`[-120, +120]`** | `0 ± 25` (`[-25, +25]`) | `0 ± 10.0` | `(8.0, 0.8)` | `4.0 Nm / 7.0` | 垂面工装 `0°` |
| `right_arm_roll` (`_joint`) 🔴 | `0x42/0xD2` | DM4310 (`12.5/30/10`) | `[-90, +90]` | **`[-30, +70]`** | `+30 ± 20` (`[+10, +50]`) | `+30 ± 8.0` | `(8.0, 0.8)` | `4.0 Nm / 6.0` | 下垂限位 `+90.0°` |
| `right_arm_yaw` (`_joint`) ⚠️ | `0x43/0xD3` | **DM3507 (`12.566/50/5`)** | `[-135, +135]` | **`[-120, +120]`** | `0 ± 25` (`[-25, +25]`) | `0 ± 10.0` | **`(4.0, 0.3)`** | **`1.8 Nm` / 7.0** | 肘轴朝前 `0°` |
| `right_elbow` (`_joint`) | `0x44/0xD4` | DM4310 (`12.5/30/10`) | `[-90, +90]` | **`[-80, +80]`** | `0 ± 25` (`[-25, +25]`) | `0 ± 10.0` | `(8.0, 0.8)` | `3.5 Nm / 7.0` | 大小臂拉直 `0°` |
| `head_pitch` (`_joint`) 🔴 | `0x51/0xE1` | DM4310 (`12.5/30/10`) | `[-45, +45]` | **`[-35, +10]`** | `-13 ± 17` (`[-30, +4]`) | `-13 ± 6.8` | **`(6.0, 0.6)`** | **`3.0 Nm` / 4.5** | 后仰限位 `-45°` / 水平仪 |
| `head_roll` (`_joint`) 🔴 | `0x52/0xE2` | DM4310 (`12.5/30/10`) | `[-45, +45]` | **`[-10, +12]`** | `+1 ± 8` (`[-7, +9]`) | `+1 ± 3.2` | **`(6.0, 0.6)`** | **`3.0 Nm` / 3.0** | 水平仪对正 `0°`（禁掰顶壳!） |
| `head_yaw` (`_joint`) | `SERVO#1` | DSPower 舵机 | `[-45, +45]` | **`[-40, +40]`** | `0 ± 25` (`[-25, +25]`) | — | 位置闭环 | `1.5 Nm / 4.5` | 面朝正前 `0°` |
| `tail_pitch` (`_joint`) | `SERVO#2` | DSPower 舵机 | `[-70, +15]` | **`[-65, +10]`** | `-28 ± 22` (`[-50, -6]`) | — | 位置闭环 | `1.5 Nm / 4.5` | 上翘止挡 `+15°` |
| `tail_yaw` (`_joint`) | `SERVO#3` | DSPower 舵机 | `[-90, +90]` | **`[-80, +80]`** | `0 ± 30` (`[-30, +30]`) | — | 位置闭环 | `1.5 Nm / 4.5` | 居中对线 `0°` |

> ⚠️ **两条不可逾越的硬件红线**：
> 1. **`DM3507` (`0x33/0xC3`, `0x43/0xD3`) 独立量程**：必须用 `12.566 / 50 / 5`，本工程 `common/hardware_io.py` 已强制从 SSOT 读取并验证固件寄存器 `PMAX/VMAX/TMAX`，不匹配立即报错拦截。
> 2. **头部防撞禁区**：`head_pitch` 绝不许低头超过 `+10°`（`+15°` 逼近躯干、`+25°` 穿模）；`head_roll` 绝不许越出 `[-10°, +12°]`；左右 `arm_roll` 绝不许上抬撞头（左 `>+30°` / 右 `<-30°`）。

---

## 四、坐标系、关节正方向与左右镜像关系梳理

所有关节正方向均已通过 MuJoCo 对 `pikachu_v038_train.xml` 做数值前向运动学（FK）实测验证（以 `base_link` 为参考：**`+X` 朝机器人正前方、`+Y` 朝机器人左侧、`+Z` 朝正上方**）：

![02 · Pikachu V038 全机 23 关节拓扑、CAN ID 与 URDF 正方向对照图](images/02_joint_axes_and_directions.png)

### 现场手掰测方向时最容易搞反的 5 个关键点（务必熟记！）

1. **右腿 Pitch / Knee / Ankle 与左腿完全镜像反号**：
   - 左腿：前抬腿（`left_hip_pitch +`）、向后屈膝（`left_knee +`）、脚尖下踩（`left_ankle +`）；
   - 右腿：**后摆腿才是 `+`**（前抬腿为 **`-`**！）、**向前伸小腿才是 `+`**（正常向后屈膝为 **`-`**！）、**脚尖上勾才是 `+`**（下踩为 **`-`**！）。
2. **左右 `hip_roll` 同为 `+X` 轴，故外展方向相反**：
   - 左腿向外展开是 `+`（安全框 `[-5°, +14°]`），右腿向外展开是 **`-`**（安全框 `[-14°, +5°]`）。
3. **左右 `arm_roll` 同为 `+X` 轴，且 `0°` 是水平平举**：
   - 左臂向上抬（朝大头方向）是 `+`、向下贴体垂落是 **`-`**；
   - 右臂向下贴体垂落是 **`+`**、向上抬（朝大头方向）是 **`-`**！
4. **头部 `head_pitch` 与 `head_roll`**：
   - `head_pitch` 向前低头是 **`+`**，向后仰头是 **`-`**；
   - `head_roll` 向机器人**右侧**歪头是 **`+`**，向左侧歪头是 **`-`**。
5. **交互工具自动兜底**：运行 `calibration/calibrate_zero_and_dir.py` 时，屏幕会针对当前关节直接打印经过 FK 校验的中文动作提示（如 *“请手掰【右小腿向前伸展 (+X方向；正常向后屈膝为负!)】”*），照着提示掰即可零出错！

---

## 五、上电后安全零点标定与「机械硬限位偏置零点」完整 SOP

### 5.1 为什么必须区分「电机零点」与「URDF 机器人零点」？

许多关节（如膝盖、脚踝、髋滚转、臂滚转、抬头限位等）在机械装配后，靠人眼目测去对“直腿 `0°` / 水平平举 `0°`”往往会产生 `±3° ~ ±8°` 的偏差；而**将关节轻抵机械硬限位（Hard Stop）** 的机械重复定位精度可达 **`±0.2°`**！

此时：
- **关节坐标系 / 电机零点** 落在机械硬限位处（例如左膝前伸硬限位 `-30.0°`，或左臂贴体下垂硬限位 `-90.0°`）；
- **机器人 URDF/XML 坐标系零点** 仍在 `q_robot = 0°`（直腿 / 水平平举）；
- 两者之间相差一个精确常数偏置 **`motor_zero_rad`**，并叠加电机实际正/反装方向 **`direction ∈ {+1, -1}`**！

![03 · 机械硬限位卡零点 vs URDF 零点偏置与正负方向换算原理图](images/03_zero_calibration_and_stop_offset.png)

### 5.2 统一数学换算公式（全仓库 Stage 02 ~ Stage 05 唯一共用）

设电机原始读数为 $q_{\text{motor}}$，方向符号为 $s \in \{+1, -1\}$，参考机械硬限位（或工装）的已知 URDF 角度为 $q_{\text{ref,urdf}}$，物理关节抵住该参考位时读回的电机角为 $q_{\text{motor,ref}}$（若你在此处向电机发了 `0xFE` 写零点，则 $q_{\text{motor,ref}} = 0$）：

1. **计算 URDF 零位对应的电机角（偏置）**：
   $$q_{\text{motor,0}} = q_{\text{motor,ref}} - s \cdot q_{\text{ref,urdf}}$$
2. **双限位自动解算（强烈推荐用于小行程双向硬限位关节）**：
   若测得物理下限位（对应 $q_{\text{urdf,lo}}$）电机读数为 $q_{m,\text{lo}}$、物理上限位（对应 $q_{\text{urdf,hi}}$）电机读数为 $q_{m,\text{hi}}$，则同时唯一算出方向与零偏：
   $$s = \operatorname{sign}(q_{m,\text{hi}} - q_{m,\text{lo}}), \qquad q_{\text{motor,0}} = \frac{q_{m,\text{lo}} + q_{m,\text{hi}}}{2} - s \cdot \frac{q_{\text{urdf,lo}} + q_{\text{urdf,hi}}}{2}$$
   程序还会自动校验实测总行程 $|q_{m,\text{hi}} - q_{m,\text{lo}}|$ 与 XML 理论行程 $q_{\text{urdf,hi}} - q_{\text{urdf,lo}}$ 之差（超过 `5°` 立刻报警，防止卡错限位或挡块设计角度与 XML 不一致！）。
3. **运行时双向换算**：
   - 读回（Motor → URDF）：$q_{\text{robot}} = s \cdot (q_{\text{motor}} - q_{\text{motor,0}})$，$\dot{q}_{\text{robot}} = s \cdot \dot{q}_{\text{motor}}$，$\tau_{\text{robot}} = s \cdot \tau_{\text{motor}}$
   - 下发（URDF → Motor）：$q_{\text{motor}}^{\text{des}} = q_{\text{motor,0}} + s \cdot q_{\text{robot}}^{\text{des}}$，$\dot{q}_{\text{motor}}^{\text{des}} = s \cdot \dot{q}_{\text{robot}}^{\text{des}}$，$\tau_{\text{motor}}^{\text{ff}} = s \cdot \tau_{\text{robot}}^{\text{ff}}$

> 💡 **工程强烈建议：关于 `0xFE` 写电机硬件零点**
> - **默认推荐「纯软件零偏模式」**（不改电机内部 Flash）：直接在机械硬限位采样 $q_{\text{motor,ref}}$，计算 `motor_zero_rad` 写入 `joint_calibration.yaml`。优点是完全无损、可随时回滚、重启后只要电机不掉多圈即可直接复现。
> - **若确实希望把硬限位烧录为电机物理 0 点（`0xFE`）**：加参数 `--allow-hw-zero`；脚本会先确认全部电机失能、让你手抵限位稳住、要求输入大写 `ZERO` 才发 `0xFE`，随后自动回读确认 `|q_motor| < 1°`，再用 `q_motor_ref ≈ 0` 计算 `motor_zero_rad = -s * q_ref_urdf` 保存。**注意：若每次开机需要重新卡限位归零，必须在无力矩状态下重新执行一次 L1 限位采样！**

### 5.3 上电后 L1 标定一步一步操作流程（全程无力矩，绝对安全）

#### Step 1：先给 24V 上电（限流 3A），执行只读巡检（绝不使能）
```bash
# 查看在线设备与 USB 权限
python3 01-motors/test/test_01_read_status.py --list-devices

# L1 只读健康巡检（例：先只查左腿 5 颗电机，核对通信/温度/PMAX/VMAX/TMAX 量程）
python3 02-real2sim-pace/calibration/verify_calibration.py --group leg_l
```
确认所有在线电机均回包、无 `ERR >= 0x8` 硬件故障、温度 `< 45°C`、且 `PMAX/VMAX/TMAX` 全部与 SSOT 一致（重点确认 `0x33/0x43` 确实是 `12.566/50/5`）。

#### Step 2：按推荐顺序逐个关节标定方向与限位偏置零点
> 建议先拿 **1 颗最好观察的关节（如 `left_knee`）** 练手熟悉流程，再逐肢体标定！

```bash
# 1) 单颗练手：左膝（推荐选 [2] dual_stop 双限位自动法，或 [1] single_stop 前伸硬限位 -30° 偏置法）
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints left_knee --jog-verify

# 2) 按肢体逐组标定（每次只标一条腿或一条臂，标完自动存盘并同步至 configs/robot_topology.yaml）
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --group leg_l --sync-topology
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --group leg_r --sync-topology
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --group arm_l --sync-topology
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --group arm_r --sync-topology
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --group head_dm --sync-topology
```
*(若希望在机械硬限位同时发送 `0xFE` 写电机零点，追加 `--allow-hw-zero`；若只接了单台双通道适配器，追加 `--bus-mode single_adapter`。)*

每颗关节标定过程中你只需跟着屏幕 3 步走：
1. **定方向 + 采限位/零位**：按屏幕提示轻掰到限位或工装位回车；
2. **实时手掰核对（3 秒）**：屏幕实时滚动显示换算后的 `q_robot(URDF)`，你把腿摆直/臂平举/头摆正，肉眼核对屏幕是否显示 `0.0° ± 1°`，且正向掰动时角度是否递增；
3. **可选 `±5°` 微幅点动复核（`--jog-verify`）**：输入 `YES` 后单关节极柔和动 `5°` 再回原位，肉眼确认 100% 方向无误，输入 `y` 锁定 `verified=true`！

#### Step 3：复跑只读总检（过关门禁）
```bash
python3 02-real2sim-pace/calibration/verify_calibration.py --group legs_10
```
看到 **`✅ 全部只读检查通过`** 后，才允许进入下一章的动态测试！

---

## 六、严禁整机直上：6 级渐进安全测试流程（L0 → L5）

**严禁跳过低级别直接跑全机扫频！** 必须按以下阶梯逐级推进，每一级全部通过才解锁下一级：

![05 · 严禁整机直上：6 级渐进安全测试阶梯与单次使能安全时序](images/05_progressive_safety_stages.png)

### Level 0 · 纯离线仿真演练（0 硬件风险，必跑！）
不接任何真机，使用内置物理动力学 `MockOfflineRig` 跑通整套流程并熟悉全部输出：
```bash
# 1) 离线演练标定工具
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints left_knee --mock-sim

# 2) 离线演练 L0 双腿 10 关节安全扫频 + 200Hz 重采样
python3 02-real2sim-pace/excitation/run_excitation.py --stage L0_offline --group legs_10 --mock-sim --duration 4.0

# 3) 运行全部离线自动化单元测试
python3 -m unittest discover -s 02-real2sim-pace/tests -v
```
**过关标准**：全部单元测试 PASS，生成 `raw_hardware_log.npz` 与 `chirp_data.pt`，重采样 QC 通过。

---

### Level 1 · 上电无力矩只读巡检 + 方向/限位零点标定
按第五章执行 `verify_calibration.py` 与 `calibrate_zero_and_dir.py`。
**过关标准**：目标关节全部 `verified_direction=true` & `verified_zero=true`，开机零点自检 0 报错、0 硬件故障。

---

### Level 2 · 单关节小幅温和首动（`--stage L2_single` · 每次仅 1 颗关节！）
- **内置硬约束**：最多只允许 **1 颗关节**（多选直接代码报错拒绝！）、幅值自动缩至 **40%**、刚度自动缩至 **60%**、最高频率封顶 **`1.5 Hz`**、跟踪误差保护收紧至 **`18°`**。
- **建议实测顺序**：先测最远离躯干、最不易干涉的远端关节（`left_ankle_pitch` → `left_knee` → `left_hip_yaw` → `left_hip_roll` → `left_hip_pitch`），确认完全掌握手感后再逐颗测右腿、双臂、最后以极谨慎态度单测 `head_pitch` 与 `head_roll`！

```bash
# 示例 1：先单动左脚踝（最安全、惯量最小）
python3 02-real2sim-pace/excitation/run_excitation.py --stage L2_single --joints left_ankle_pitch --duration 4.0

# 示例 2：再单动左膝
python3 02-real2sim-pace/excitation/run_excitation.py --stage L2_single --joints left_knee --duration 4.0

# 示例 3：单动 DM3507 左臂 Yaw（程序自动采用柔和增益 kp=4.0*0.6=2.4, kd=0.3）
python3 02-real2sim-pace/excitation/run_excitation.py --stage L2_single --joints left_arm_yaw --duration 4.0

# 示例 4：单动头部 Pitch（肉眼紧盯下巴与躯干间隙，手放急停拍钮上！）
python3 02-real2sim-pace/excitation/run_excitation.py --stage L2_single --joints head_pitch --duration 4.0
```
**L2 过关标准**：
1. 3 秒 `Goto-Neutral` 过渡丝滑无猛甩、无方向反转；
2. 4 秒扫频全程无异响、无明显高频啸叫、无机械磕碰；
3. 终端报告 `QC PASS`、`最大跟踪误差 < 10°`、`MOS < 50°C`、停机确认 `3×0xFD` 无故障。

---

### Level 3 · 单肢体分组温和扫频（`--stage L3_limb` · 2~5 关节）
- **内置硬约束**：最多 5 关节、幅值 **70%**、默认刚度 **100%**、扫频 **20–60 s**（默认 20 s）、头部最高 1.5 Hz、频率上限 **`2.0 Hz`**。
- **操作顺序**：每次只动一条肢体（按 `leg_l` → `leg_r` → `arm_l` → `arm_r` → `head_dm` 依次验证）：

```bash
python3 02-real2sim-pace/excitation/run_excitation.py --stage L3_limb --group leg_l --duration 20
python3 02-real2sim-pace/excitation/run_excitation.py --stage L3_limb --group leg_r --duration 20
python3 02-real2sim-pace/excitation/run_excitation.py --stage L3_limb --group arm_l --duration 20
python3 02-real2sim-pace/excitation/run_excitation.py --stage L3_limb --group arm_r --duration 20
python3 02-real2sim-pace/excitation/run_excitation.py --stage L3_limb --group head_dm --duration 20
```
**L3 过关标准**：5 颗同总线电机实测采样率 `>= 180 Hz`、P99 周期抖动 `< 8 ms`、整条肢体联动无自干涉、吊装架晃动 `< 3 mm`。

---

### Level 4 · 半身正式 PACE 采集（`--stage L4_half` · 推荐主力辨识粒度！）
- **内置硬约束**：10 关节（`legs_10` 或 `arms_head_10`）、**100% 推荐 Chirp Box**、频段 `0.2 → 2.5 Hz`（头部 `1.5 Hz`）、时长 `20–60 s`。
- **强烈建议分两组采集并额外多采一组「跨增益盲测集」**：
  ```bash
  # 1) 下半身 10 关节正式训练辨识集（标准增益 kp=1.0, kd=1.0）
  python3 02-real2sim-pace/excitation/run_excitation.py \
    --stage L4_half --group legs_10 --duration 20

  # 2) 下半身 10 关节跨增益验证盲测集（kp*0.7, kd*1.0 —— 用于检验泛化性！）
  python3 02-real2sim-pace/excitation/run_excitation.py \
    --stage L4_half --group legs_10 --duration 20 --kp-scale 0.7 --kd-scale 1.0

  # 3) 上半身 10 关节（双臂 8 + 头部 2）正式辨识集（注意：先人工确认双臂已处于向下外展姿态！）
  python3 02-real2sim-pace/excitation/run_excitation.py \
    --stage L4_half --group arms_head_10 --duration 20
  ```

---

### Level 5 · 全机联动 PACE 采集（`--stage L5_full` · 仅 L4 全部通过后启用）
```bash
python3 02-real2sim-pace/excitation/run_excitation.py \
  --stage L5_full --group dm_20 --duration 6.0
```
*(全程自动在实测 0% 碰撞、最小净空 `7.11 mm` 的 `Chirp Box` 内运行；任何一帧触发耦合防撞或超时即全机 20 颗同步 `3×0xFD` 急停。)*

---

## 七、PACE GPU 拟合、验收评估与回灌 `mjlab_pikachu`

拿到 L4/L5 产出的 `chirp_data.pt` 后，按以下 3 条命令完成整个 Real2Sim 闭环：

### Step 1：RTX 4060 GPU 并行 CMA-ES 拟合（推荐 128~256 环境 × 120~180 轮）
```bash
# 拟合下半身 legs_10（达妙 MIT CAN 推荐 --delay-mode command，可对比 torque）
python3 02-real2sim-pace/pace_fit/run_pace_fit.py \
  --data 02-real2sim-pace/datasets/runs/<你的legs_10采集目录> \
  --num-envs 256 --max-iterations 150 --delay-mode command

# 拟合上半身 arms_head_10
python3 02-real2sim-pace/pace_fit/run_pace_fit.py \
  --data 02-real2sim-pace/datasets/runs/<你的arms_head_10采集目录> \
  --num-envs 256 --max-iterations 150 --delay-mode command
```
拟合完成后自动在 `02-real2sim-pace/pace_fit/runs/<run_id>/` 下生成：
- `summary.json` / `fit_result.json`（最优参数 `armature / damping / friction / bias / delay_steps`）
- 收敛曲线、逐关节 Sim vs Real 时域对比图、以及 $\Delta q - \Delta \dot{q}$ 相图！

### Step 2：运行验收门禁检查
```bash
python3 02-real2sim-pace/evaluation/evaluate_run.py \
  --run-dir 02-real2sim-pace/pace_fit/runs/<run_id>
```
**验收红线**：
- 平均拟合 RMSE `≤ 0.035 rad (~2.0°)`（理想实机目标 `< 0.015 rad`）；
- $\Delta q - \Delta \dot{q}$ 相图明显收拢至原点 `(0, 0)` 附近；
- 辨识 `bias_rad` 若某关节超过 `±4.5°`，优先回查该关节机械零点标定；
- 无关键参数大面积贴死 CMA-ES 搜索上界。

### Step 3：合并并导出至 `configs/` 与 `mjlab_pikachu`
```bash
python3 02-real2sim-pace/export_to_mjlab/export_identified.py \
  --run-dirs 02-real2sim-pace/pace_fit/runs/<legs_run_id> \
             02-real2sim-pace/pace_fit/runs/<upper_run_id>
```
该命令自动更新：
1. [`configs/actuators/identified_pace.yaml`](../../configs/actuators/identified_pace.yaml)（供 Stage 04 `04-sim2sim-onnx` 独立 MuJoCo 验收直接加载）；
2. `02-real2sim-pace/export_to_mjlab/v038_pace_export.json`（以 V038 MJCF 关节名为键，直接导入 `mjlab_pikachu` 回灌重训 23-DoF 策略）。

---

## 附录：常见故障、安全护栏报错与排障速查

| 报错 / 现象 | 常见根因 | 立即处理办法 |
| :--- | :--- | :--- |
| **`标定门禁拦截: verified=false`** | 关节尚未执行 L1 方向与零点标定 | 按 5.3 节运行 `calibrate_zero_and_dir.py` 并确认锁定 |
| **`开机换算角超出物理限位 ±8°`** | 电机重启掉多圈零点 / 卡错限位侧 / `direction` 标反 | 保持 0xFD 失能，核对当前物理姿态并重标该关节零偏 |
| **`TRACKING_DIVERGENCE`（跟踪误差急停）** | ① `direction` 装反导致正反馈跑飞；② 机械卡阻；③ `Kp` 过低带不动重力 | 立刻检查 `raw_hardware_log.npz` 中 `q_robot` 与 `q_des` 趋势是否反向！ |
| **`固件 PMAX != SSOT`** | 接错了电机 ID，或 `DM3507 (0x33/0x43)` 与 `DM4310` 混配 | 检查达妙上位机参数与 `configs/robot_topology.yaml` ID 映射 |
| **`enable_channel dmcan=5 / V1 固件`** | `USB2CANFD_D` 仍为出厂 V1 固件 (`BUG-021`) 或未装 udev 规则 | 用达妙上位机刷 V2.0.0+ 固件；装 `99-pikachu-usb.rules` 并重插 USB |
| **`双限位实测行程与 XML 偏差 > 5°`** | 实机机械止挡角度与理论 XML 限位存在加工/装配差 | 用数显量角器实测真实止挡角，在标定提示时输入实测真实角度 |
| **`COUPLED_INTERFERENCE`（耦合防撞）** | 头部前低超过 `+12°` / 歪头越界 / 手臂上抬超 `32°` | 检查手臂和头部起始姿态，确保双臂处于下垂外展后再启动 |
| **状态位显示 `0x1`/`0x3` 而非故障** | 达妙固件 `D[0]=(state<<4)\|SlaveID` 正常现象（`BUG-017`） | 本工程已内置精准解码，仅 `>= 0x8` 为真实硬件故障，无需误惊 |
