# PACE：先在数字孪生演练，再现场采集

当前入口为 `python3 digital_twin/pace.py`。默认后端是 MuJoCo 数字孪生。头部尚未装好，本轮只开放四肢 18 颗达妙电机；头部增益和三个舵机参数保持原值。

可以把辨识理解成：让机器人做一段事先规定的小动作，录下“让它去哪”和“它实际去了哪”，再调整仿真里的惯量、摩擦、零偏与延迟，让两条曲线尽量重合。最后换一段动作、换一套温和增益再检查，防止只记住第一段动作。

![数字孪生优先的辨识流程](../../docs/images/05_twin_first_pace.png)

## 1. 当前实现与边界

| 项目 | 当前实现 |
| --- | --- |
| 同一个控制接口 | `BaseRigInterface`：`open/refresh_all/switch_mit_mode/enable_joints/send_mit_robot/disable_all/close` |
| 数字孪生 | `digital_twin/core/pace_rig.py:MujocoPaceRig`；真实 V038 CAD 质量和惯量、固定躯干、重力、1 ms 物理步长、5 ms 控制周期 |
| 实机 | `common/hardware_io.py:DMCanFDRig`；复用双 USB2CANFD_D 驱动，型号和 MIT 量程来自全局 SSOT |
| 命令 | 关节名 → `(Kp, Kd, q_des, dq_des, tau_ff)`；单位 rad、rad/s、Nm；本轮 `dq_des=0, tau_ff=0` |
| 时序 | 先读当前周期的反馈，再提交下一周期目标；拟合回放按同一顺序执行 |
| 增益 | 从 `digital_twin/configs/pd_tuning_profile.yaml` 读取 **real_kp / real_kd**，再乘阶段缩放；数据中冻结每关节实际请求值，拟合读取录包值 |
| 波形 | 新入口使用调参档案正弦幅值与原 PACE 幅值的较小值；ankle ≤10°；再乘阶段幅值缩放 |
| 运动流程 | 当前角预写 → 1.5 s 渐增增益接入 → ≥6 s 慢速进入中性位 → 保持 → Chirp → ≥6 s 回中性 → 阻尼 → 三次失能 |
| 固定条件 | 躯干刚性固定；**所有非测试关节由工装固定在 PACE 中性角**，模型将这些关节固定。每次更换测试组，工装布置随之改变 |
| 拟合 | 原生 MuJoCo CPU + CMA-ES；每关节惯量/粘性阻尼/库仑摩擦/编码器偏差，组内共享命令延迟；输出最佳已评估候选和对应轨迹 |
| 参考迁移 | 移植 `reference/pace-sim2real-mjlab` 的归一化搜索、参数布局、编码器残差与整数延迟语义；来源与 Apache 许可见 `third_party/pace/` |

数字孪生用理想 MIT 浮点控制律验证流程。CAN 的编码量化、电流环、供电变化、结构弹性以及工装柔性仍须通过现场数据检查。当前离线验收覆盖软件流程；实机资格还取决于方向/零点标定、工装、硬件急停、停发看门狗和现场人员确认。硬件失能后由工装承重。

本轮已完成的动作与采集检查见 [四肢仿真采集记录](TWIN_COLLECTION_ACCEPTANCE.md)。

## 2. 环境与纯仿真演练

从本工作区根目录运行。入口自动使用 `configs/pace_v038.yaml` 指定的 mjlab Python 环境。新增算法依赖为 `cmaes==0.12.0`，完整列表见 `requirements.txt`。

```bash
python3 digital_twin/pace.py smoke --geometry
```

这条命令只创建 MuJoCo 对象，完成四肢 18 关节的仿真采集、轨迹曲线和完整运动路径的 STL 表面采样净空预检。**默认不执行拟合**。报告与曲线位于 `digital_twin/logs/pace/<时间>_acceptance/`。200 Hz 是仿真时间基准，硬件带宽须另行测量。

本轮尚未采集新的实机辨识数据。当前先看动作和采集效果；后续由你现场录制真实数据，再运行第 6 节的正式拟合。开发者如需验证优化器实现，可显式添加 `--with-fit` 使用模拟数据，该产物保持仿真标记。

只演练一个关节：

```bash
python3 digital_twin/pace.py collect --backend twin --stage L2_single --joints left_knee --duration 5
```

单肢体预演：

```bash
python3 digital_twin/pace.py collect --backend twin --stage L3_limb --group leg_l --duration 6
```

在 Viser 中看刚采集的动作：

```bash
python3 digital_twin/launch.py --mode replay --replay-file <采集目录>/raw_hardware_log.npz
```

回放入口只看记录。它不会连接 CAN；不要添加 `--hw`。看目标曲线和实际曲线的相位、超调、静差，以及脚踝是否出现突然加速。`limbs_tracking.png` 同时列出 18 个关节。

## 3. 一份数据里保存什么

| 文件 | 用途 |
| --- | --- |
| `raw_hardware_log.npz` | 原始时间、目标/反馈角度、速度、力矩、温度、错误码、每关节新帧标记与反馈年龄、Kp/Kd、阶段、中止状态和首个原因 |
| `model_snapshot.xml` | 采集时的 CAD/质量/惯量模型文本；网格目录保留绝对路径，拟合使用这份快照 |
| `metadata.json` | 阶段与幅值/增益缩放、方向和零点快照、几何预检结果、实际完成步数 |
| `chirp_data_200hz.npz`、`chirp_data.pt` | 扫频段均匀采样数据，以及逐关节增益和速度目标；PT 为 tensor-only，可用 `weights_only=True` 读取 |
| `pace_meta.json` | v2 数据契约、关节顺序、控制约定、固定条件与 QC |

原始文件保留本地，Git 只收源码、配置、轻量报告。中止记录保留用于查原因，自动拟合会拒绝它。数字孪生来源和实机来源分别标记；旧 Mock 只用于软件单测。

QC 至少检查：原始频率 ≥120 Hz、最大间隔 ≤20 ms、每关节新帧比例 ≥95%、反馈年龄 ≤40 ms、无硬件故障、角度有效摆幅 ≥1.5°、时间严格递增、无 NaN/Inf。把低频日志插值成 200 Hz 后，仍须通过原始频率门槛。

## 4. 实机前准备：全部由现场人员执行

先结束数字孪生的实机 PD 控制并确认机械支撑，关闭其 CAN 连接。采集进程应独占适配器。当前整机姿态切换修复仍待现场复测（BUG-036）；本辨识流程使用独立工装承重。

1. 刚性固定躯干，活动肢体离地，防止倾倒；将非测试关节固定在 `pace_v038.yaml` 的 `chirp_center_deg`。松开待测关节，检查整个扫频框内的线束与外壳净空。
2. 确认 SSOT 中两台适配器的序列号、通道、每颗电机 ID 与型号。左右 arm_yaw 使用 DM3507 量程，其余四肢使用对应 DM4310/P 量程。
3. 在可靠支撑下，人工验证实体急停能切断驱动力；人工配置并测试每颗待测电机的停发看门狗。采集只读 `TIMEOUT` 并拒绝零值/读取失败；程序不会自动改电机寄存器。寄存器单位和响应按当前固件手册及现场测试确定，记录真实停机时间。
4. 完成方向与零点标定。当前存档仍有 `verified_zero=false`，采集会拦截。只有真实验证后才能更新标志。

只读巡检也会发送失能帧，先让工装承重：

```bash
python3 02-real2sim-pace/calibration/verify_calibration.py --joints left_knee
```

单关节工装零点标定示例；按交互提示手动调整，默认不写电机内部零点、不点动：

```bash
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints left_knee --mode fixture_zero --sync-topology
python3 02-real2sim-pace/calibration/sync_twin_mapping.py --joints left_knee --write
python3 02-real2sim-pace/calibration/verify_calibration.py --joints left_knee
```

需要机械止挡标定的关节按原手册选择 `single_stop` 或 `dual_stop`，轻触止挡，避免借助电机顶限位。新同步脚本只写已验证的方向/零偏文件；不连接硬件。完成后先在数字孪生的只读镜像中确认同向与同零位。

复制现场记录模板 `configs/operator_safety.example.yaml` 为 `operator_safety.local.yaml`，填写现场操作人、带时区的检查时间与检查结果。24 小时内有效，所有检查项须真实完成。文件默认忽略。

## 5. 首动和正式数据：逐级推进

以下命令会驱动实机，留给你现场运行。先单关节，再单肢体；每轮都重新检查支撑和非测试关节固定状态。

```bash
python3 digital_twin/pace.py collect --backend hardware --stage L2_single --joints left_knee --duration 5 --safety-record 02-real2sim-pace/configs/operator_safety.local.yaml
```

程序先检查标定一致性、反馈、温度、故障和 TIMEOUT，再做完整进入/扫频/退出路径的 STL 表面采样预检；取样角度间距 ≤1°，净空阈值 5 mm。该预检衡量采样点的表面距离，现场仍需排查软线束、外壳误差和工装干涉。预检通过后，在现场输入大写 `ENABLE` 才进入使能步骤。

L2 用 40% 幅值、60% Kp、最高 1.5 Hz，一次一颗。通过后进行 L3：

```bash
python3 digital_twin/pace.py collect --backend hardware --stage L3_limb --group leg_l --duration 6 --safety-record 02-real2sim-pace/configs/operator_safety.local.yaml
```

L3 用 70% 幅值、85% Kp、最高 2 Hz。四条肢体分别检查响应、温度和 QC；先保存 2–3 段独立 Chirp。头部未安装期间使用 `arm_l / arm_r / leg_l / leg_r`；`head_dm / dm_20 / all_23` 会被本轮入口拒绝。

L4 的 `legs_10 / arms_8` 仅在对应单肢体实测均通过、工装调整完成后人工考虑。全四肢 `limbs_18` 保留为后续阶段；首批数据建议按单肢体拟合，逐级积累现场验收记录。程序限制单轮活动关节数量；跨阶段的现场进度由操作人记录。

普通结束会缓慢回中性，再阻尼和失能。温度、过速、过力矩、通信超时、无效反馈、跟踪发散、Ctrl+C/SIGTERM 会转入停止流程并发送失能。进程崩溃或主机断电时依赖电机看门狗与实体急停；先完成这两项现场测试。

## 6. 拟合、独立验证、可视化

只拟合通过 QC 的新版录包：

```bash
python3 digital_twin/pace.py fit --data <训练采集目录> --num-envs 16 --max-iterations 120
```

这里 `--num-envs` 是一代候选数，当前 CPU 后端逐个回放。拟合用录包中的增益、模型快照和控制周期。输出 `summary.json`、`best_replay.npz` 和可供 Viser 读取的 `twin_replay.npz`。

用另外一轮采集做验证。该轮保持相同测试关节顺序、工装、来源与控制周期，改变幅值/频段，并在阶段上限内适当降低 Kp，例如 L3 的 `--kp-scale 0.70 --amp-scale 0.60 --max-freq 1.3`。降低增益仍须先在孪生检查下垂与跟踪误差，并从现场可控范围开始。

```bash
python3 digital_twin/pace.py fit --run-dir <拟合目录> --validate-data <独立验证采集目录>
python3 digital_twin/launch.py --mode replay --replay-file <拟合目录>/held_out_twin_replay.npz
python3 02-real2sim-pace/evaluation/evaluate_run.py --run-dir <拟合目录>
```

`held_out_twin_replay.npz` 显示拟合模型预测，影子目标为实测动作。默认每关节验证 RMSE ≤0.035 rad（约2°），并要求跨增益验证通过，才能进入导出。曲线还需检查尖峰、方向、延迟与偏置，结合参数贴边警告判断是否增加数据。短时低误差结果先作为候选；正式数据增加独立重复、负载/供电记录与更长扫频。

## 7. 导出与回灌

仿真演练参数始终标记 `SIMULATED`，仅可写演练目录：

```bash
python3 02-real2sim-pace/export_to_mjlab/export_identified.py --run-dirs <拟合目录> --out-yaml digital_twin/logs/pace/identified_demo.yaml --out-json digital_twin/logs/pace/mjlab_demo.json
```

实机来源且独立验收通过后，由你决定正式回灌：

```bash
python3 02-real2sim-pace/export_to_mjlab/export_identified.py --run-dirs <实机拟合目录>
```

程序拒绝用仿真/未知来源覆盖 `configs/actuators/identified_pace.yaml`，拒绝缺少独立验证的结果。回灌后先在新 PACE MuJoCo 接口验证全部五类参数，再推进训练和后续 Stage 03/04。现有交互式 PD 模式用于调参，PACE 的延迟/零偏复现以本轮 `MujocoPaceRig` 回放为准。正式拟合和回灌留待真实数据采集、验收后执行。
