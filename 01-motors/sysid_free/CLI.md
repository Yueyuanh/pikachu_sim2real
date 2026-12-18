# 空载辨识命令行与数据字段参考

常规操作请用[网页辨识台](README.md)。以下是单条命令示例，默认 500 Hz。网页按实验设计优先 1000 Hz，并将 D1 纳入推荐首轮。

本目录把现有 `Damiao_SysID_kit` 接成可逐步执行的实验。先用一颗 **DM4310（TX `0x12`）** 验证流程，再分别测 DM4310P 和 DM3507。每条命令只控制一颗电机、执行一个波形，结束后失能。程序不会自动跳到下一项。

**本轮软件验证使用合成数据和模拟串口。真机惯量、阻尼与延迟等待现场采集。** 当前截图记录的 `TIMEOUT=0` 会被运动入口拦截；请先由现场人员验证独立急停、非零硬件看门狗与断线停机，再填写安全记录。Agent 未打开物理串口，未使能电机。

## 1. 这次要测什么

可以把电机输出轴想成一个小转盘：

- **有效惯量 J**：转盘有多难加速，单位 kg·m²。
- **有效阻尼 b**：转得越快，阻力增加得有多快，单位 N·m·s/rad。
- **等效延迟**：电脑发出目标到反馈出现变化之间的综合时差，单位 ms，含传输、反馈和内部滤波。

我们让输出轴小幅左右摆动，记录“发出了什么”和“实际怎么动”，再找一组 J、b、延迟，让仿真的曲线尽量贴近记录。B、P1 用来找参数，V 留到最后检查预测能力。力矩比例固定为 1，所以结果采用这一力矩尺度；绝对力矩尺度留待已知惯量实验标定。

适用工况：**电机壳体固定，输出法兰无外接负载，线缆避开旋转区域**。关节名用于定位台架样机。装有连杆的机器人应另行设计重力、机械限位和整机停机流程。

## 2. 文件与唯一真源

| 文件 | 用途 |
|---|---|
| `run.py` | 统一入口：预览、离线演示、只读检查、单次采集、审查、拟合 |
| `experiment.py` | 读取全局配置，设计波形，精确反解 MIT 帧，检查数据质量 |
| `hardware.py` | 现有普通串口 USB2CAN 的记录与单电机控制；导入文件不会连接设备 |
| `report.py` | 生成可交互 HTML、静态 PNG、验证 CSV |
| `safety.example.yaml` | 现场记录模板；默认值会阻止运动 |
| `tests/test_workflow.py` | 本功能的定向离线检查，无硬件依赖 |
| `Damiao_SysID.md`、`Damiao_SysID_kit/` | 原始实验设计、候选矩阵和 MuJoCo 参考拟合器 |
| `runs/`、`datasets/`、`results/` | 本地记录、经人工审查的拟合副本、结果；均已忽略 Git 追踪 |

ID、型号、MIT 量程、减速比和先验参数在运行时从以下文件读取：

- [`configs/robot_topology.yaml`](../../configs/robot_topology.yaml)
- [`configs/actuators/nominal_actuators.yaml`](../../configs/actuators/nominal_actuators.yaml)

`bench.yaml` 保留原始截图与实验设计，脚本用上面的配置刷新其硬件字段。`plan.py` 也使用同样的真源。输出坐标为编码器原始方向、相对本次起点 q0 的输出轴角度，无额外减速比乘除。机器人 `direction` 和机械零位尚待独立标定。

| `--motor` | 当前样机映射 | 型号 | MIT P / V / T | 内置减速比 |
|---|---|---|---|---|
| `12` | `left_hip_roll`，`0x12 / 0xA2` | DM4310 | 12.5 / 30 / 10 | 10 |
| `11` | `left_hip_pitch`，`0x11 / 0xA1` | DM4310P | 12.5 / 30 / 10 | 10 |
| `33` | `left_arm_yaw`，`0x33 / 0xC3` | DM3507 | 12.566 / 50 / 5 | 7 |

也可以传入拓扑中的完整关节名。当前入口仅适配 `backend: dm_usb2can_serial`。新双路模块到货后，先确认接口与驱动，完成验证后再接入本实验。

## 3. 安装与第一次离线体验

下面所有命令都从仓库根目录执行。请使用独立环境，避免影响训练环境。

```bash
python3 -m venv 01-motors/sysid_free/.venv
01-motors/sysid_free/.venv/bin/python -m pip install -r 01-motors/sysid_free/requirements.txt
SYSID_PY=01-motors/sysid_free/.venv/bin/python

# 整个流程都在电脑里完成，无设备访问。
OPENBLAS_NUM_THREADS=1 "$SYSID_PY" 01-motors/sysid_free/run.py demo \
  --motor 12 --out 01-motors/sysid_free/runs/my-first-demo
```

演示生成 B、P1、V 三条完整双向轨迹。收发采用独立时间序列，叠加小噪声，使用实际 MIT 量化后的增益与输入。`demo` 与 `fit` 默认使用 `--backend cuda`，需安装 requirements 中的 Warp 和可用的 NVIDIA 驱动。无 CUDA 时可指定 `--backend cpu`，逐项回放通常需要数分钟。两种路径都计算 0–12 ms 共 13 个候选。

完成后用浏览器打开：

```text
01-motors/sysid_free/runs/my-first-demo/result/report.html
```

交互图支持切换实验、拖选缩放、单击锁定游标、图例开关与单图放大。双击恢复，Esc 解除游标。聚焦曲线后按左右键逐点查看。HTML 内嵌脚本、样式及数据，可独立打开。静态 PNG 单独保留在同目录。

- 目标、观测、三种先验和拟合结果的角度/速度对比。
- 跟踪误差、TX/RX 间隔、反馈力矩和温度。
- 延迟得分、候选惯量和阻尼。有效扫频记录还可查看幅频、相频和两类误差。
- `motor_fit.json`：J、b、延迟、每条记录误差及复核提示。
- `validation.csv`：各记录在四套参数下的误差，V 使用 `split=test`。
- `synthetic_truth.json`：演示的已知答案，单独保存在演示根目录，拟合器不读取它。

演示显示的 500 Hz 和温度是合成记录的设置。现场通信速度与温升请以真机数据为准。

### 只看准备做的小动作

```bash
"$SYSID_PY" 01-motors/sysid_free/run.py plan \
  --motor 12 --group S --kind probe --rate 500 \
  --out 01-motors/sysid_free/runs/preview-s-01
```

查看 `report.html`、`plan.json` 和 `waveform.csv`。`collect` 缺少 `--execute` 时，也只做同样的离线预览。输出目录须使用新名字，防止覆盖历史。

## 4. 现场准备：首次只做 S 探测

1. 拆除外接负载，固定电机壳体，确认法兰两侧有余量；隔开手指、衣物和线缆。
2. 核对完整型号、硬件版本、供电规格与固件。该流程沿用已有 24 V 台架设计；当前版本只接受现场记录的母线电压 `23 < V < 26`。
3. 现场验证独立急停、独立相电流保护和独立母线电压保护。标准 MIT 反馈没有相电流与母线电压通道，这两项交由独立设备保护。
4. 由现场人员用厂商工具设置并验证**非零硬件看门狗**，记录寄存器读数和断线后的实际停机时间。脚本要求记录的实测停机时间为 1–100 ms，寄存器值为 1–2000。此范围仅为本工具的准入上限，现场应选适合夹具和实测周期的更严格设置。
5. 电机预先处于 **MIT、失能、无故障**。程序只读寄存器，保留固件、模式、零位与保护设置。
6. 明确当前串口路径，关闭会抢占串口的调试软件。不要把新 CANFD 模块直接当作当前串口模块。

### 4.1 先只读核对

下面命令会发送寄存器读取/状态请求，**使能帧数量为 0，寄存器写入数量为 0**。

```bash
"$SYSID_PY" 01-motors/sysid_free/run.py inspect \
  --motor 12 --port /dev/ttyACM0 \
  --out 01-motors/sysid_free/runs/inspect-12-01
```

检查 `inspection.json` 中的 `registers`、`err` 和 `state_message`。编号、MIT 模式及 P/V/T 核对通过后，即使状态高四位非零，也会保存诊断快照。采集预检和连续监测要求失能反馈。运动还要检查非零 TIMEOUT 及实测安全记录。

[达妙 DM-J4310-2EC 手册第 6 页](https://docs.openarm.dev/assets/files/dm4310-5d089e0b013d8e2fc203c5b670008a66.pdf#page=6) 给出的首字节为 `ID | (ERR << 4)`，ID 取 CAN ID 低 8 位。若固件使用这种编码，0x11、0x12、0x33 的编号会占用状态位。请用厂商工具独立核实，也可向厂家确认当前固件的打包规则。直接去掉编号高位会同时抹去可能的状态信息。

### 4.2 填写本地安全记录

```bash
cp 01-motors/sysid_free/safety.example.yaml 01-motors/sysid_free/safety.local.yaml
```

按现场真实情况填写，保留单位：

| 字段 | 如何填写 |
|---|---|
| `joint` / `model` | 使用全局配置中的关节名和完整型号，如 `left_hip_roll`、`DM-J4310-2EC` |
| `operator` / `serial_number` / `firmware` / `hardware_revision` | 记录本次操作者与这台样机信息 |
| `ambient_C` / `bus_voltage_V` | 环境温度与开始前实测母线电压 |
| `phase_current_limit_A` | 已验证的独立相电流保护值；首次两款 4310 ≤0.5 A，3507 ≤0.4 A |
| `watchdog_register` | 现场断线验证时的非零寄存器读数，运动前还会回读核对 |
| `watchdog_stop_ms` / `watchdog_test_record` | 断线实测停机时间和测试记录位置/说明 |
| 各项 `...verified`、`...protection`、`fixed_unloaded` | 现场检查完成后填 `true` |
| `reviewed_initial_probe_run` | 首次 S 保持空；其他档位填已人工复核的 S 记录位置 |
| `reviewed_probe_group` / `reviewed_probe_run` | 扩展动作前填当前档位和已人工复核的该档 probe 记录位置 |

这些字段记录操作者的现场确认。软件无法代替夹具检查和独立保护验证。模板的 `false/null` 会阻止运动，禁止为了通过检查随意填值。

### 4.3 首次 S 小幅双向探测

**以下为你在现场确认安全后手动执行的运动命令。**

```bash
"$SYSID_PY" 01-motors/sysid_free/run.py collect \
  --motor 12 --group S --kind probe --rate 500 \
  --port /dev/ttyACM0 --safety 01-motors/sysid_free/safety.local.yaml \
  --out 01-motors/sysid_free/runs/12-s-probe-01 --execute
```

终端还会要求输入 `RUN 12 S probe`。确认前串口保持关闭。动作约为：先平滑建立刚度 0.5 s，再在约 5.84 s 内执行 **0 → +约1.1° → 0 → −约1.1° → 0**，最后失能。

运行中每 0.5 s 显示偏移、速度、反馈力矩和温度。`Ctrl+C` 会退出动作并尝试连续失能。**独立急停用于处理主机卡死、掉线或失能反馈缺失。** 失能失败时终端提示现场急停/断电；记录标记 `aborted`，退出码 2。

程序停机条件包括：实测偏移/速度越界、反馈或估计指令力矩越界、异常状态码、温度/温升越界、反馈超过 3 个目标周期未更新、主机超时等。每次运行都会保存原始字节流；异常片段保持隔离。

### 4.4 首次如何判断流程跑通

打开 `runs/12-s-probe-01/report.html`，同时检查 `metadata.json`：

- `status=completed` 且 `stop_disable_confirmed=true`。
- 图中的正反向动作平顺，轨迹、速度和温度符合现场观察，无碰线、撞击或明显抖动。
- TX/RX 时间单调递增，最大间隔低于 3 个周期；500 Hz 时为 6 ms。
- RX/TX 主机计数比接近 1。标准反馈缺少序号，额外主动反馈也会改变该比值；逐帧丢失情况仍应结合原始日志检查。
- probe 的 `eligible=false`、原因仅含“probe 仅用于流程和安全检查，排除拟合”是预期结果。probe 用来验证动作、记录和停机。

S 过关后，将这次记录位置填入 `reviewed_initial_probe_run`。若电机没有清楚地跟随，不自动增大增益或幅度；先查状态、单位、固定方式和小幅摩擦影响。

## 5. 获得第一组可拟合数据：B、P1、V

### 5.1 请求增益与幅值

单位为 Kp：N·m/rad，Kd：N·m·s/rad，角度：rad。

| 档位 | 4310 / 4310P Kp、Kd | 3507 Kp、Kd | 用途 |
|---|---|---|---|
| S | 1.0、0.060 | 0.5、0.018 | 首次 probe |
| B | 4.0、0.140 | 1.5、0.032 | 第一档拟合 |
| P1 | 2.5、0.140 | 1.0、0.032 | 第二档拟合 |
| D1 | 4.0、0.180 | 1.5、0.045 | 可选：改变阻尼复核 |
| V | 5.0、0.155 | 1.75、0.038 | 最后独立验证 |

| 波形 | 4310 / 4310P 名义幅值 | 3507 名义幅值 | 总时长 |
|---|---:|---:|---:|
| `probe` | 0.020 | 0.015 | 5.84 s |
| `step` | 0.060 | 0.050 | 5.44 s |
| `check`，仅 B | 0.100 | 0.080 | 5.60 s |
| `validation`，仅 V | 0.080 | 0.065 | 5.52 s |

每个波形都包含正反两个方向和首尾各 1 s 的静止段，转折用平滑曲线连接。实际生成时整条波形统一缩小一个位置量化格的幅值，预留取整空间；`plan.json/metadata.json` 保留 `amplitude_scale` 和 `quantization_headroom_rad`。运动前再检查全部绝对目标，越界就拒绝运行。拟合读取真实发出的量化指令。

请求速度前馈与请求前馈力矩均为 0。协议反解后可能出现很小的偏置；拟合文件保留这些实际值。Kp、Kd 同样采用驱动四舍五入后的实际值。

### 5.2 每档先 probe，再采集

先做 B 的 probe（现场记录已有已复核的 S 路径）：

```bash
"$SYSID_PY" 01-motors/sysid_free/run.py collect \
  --motor 12 --group B --kind probe --rate 500 \
  --port /dev/ttyACM0 --safety 01-motors/sysid_free/safety.local.yaml \
  --out 01-motors/sysid_free/runs/12-b-probe-01 --execute
```

人工检查这次图表与现场情况，安全记录填写 `reviewed_probe_group: B` 和对应 `reviewed_probe_run`，再做 B step：

```bash
"$SYSID_PY" 01-motors/sysid_free/run.py collect \
  --motor 12 --group B --kind step --rate 500 \
  --port /dev/ttyACM0 --safety 01-motors/sysid_free/safety.local.yaml \
  --out 01-motors/sysid_free/runs/12-b-step-01 --execute
```

P1 重复相同顺序：先 `--group P1 --kind probe`，复核并更新当前档记录，再执行 `--group P1 --kind step`。V 先做 `--group V --kind probe`，复核后做 `--group V --kind validation`。每次使用新输出目录，逐条手动运行。S 与各档 probe 都排除拟合。

第一轮 B、P1、V 各一条即可验证文件链路；正式参数至少补到各 3 次，并观察温度和重复性。D1、P2、D2、幅值 check 与高频扫频留到初轮检查通过后再评估。

### 5.3 人工批准数据副本

采集结束自动生成图表，原始 `trial.npz` 始终 `accepted=false`。人工检查后，用以下命令建立拟合副本：

```bash
"$SYSID_PY" 01-motors/sysid_free/run.py review \
  01-motors/sysid_free/runs/12-b-step-01 \
  --approve --dataset 01-motors/sysid_free/datasets/12-first

"$SYSID_PY" 01-motors/sysid_free/run.py review \
  01-motors/sysid_free/runs/12-p1-step-01 \
  --approve --dataset 01-motors/sysid_free/datasets/12-first

"$SYSID_PY" 01-motors/sysid_free/run.py review \
  01-motors/sysid_free/runs/12-v-validation-01 \
  --approve --dataset 01-motors/sysid_free/datasets/12-first
```

省略 `--approve --dataset` 可以仅重新生成图表和质量检查。程序会拒绝 probe、未完成记录、时间异常、反馈覆盖不足、明显起始运动和收发计数严重不符的数据。请先完整保留坏记录，排查后另开一轮；不要从坏片段中间剪掉异常再拼接。

### 5.4 联合拟合与验收

```bash
OPENBLAS_NUM_THREADS=1 "$SYSID_PY" 01-motors/sysid_free/run.py fit \
  01-motors/sysid_free/datasets/12-first \
  --out 01-motors/sysid_free/results/12-first
```

每个数据集只放同一颗电机。程序拒绝混合不同关节或混合合成/真机来源，要求至少两档 fit 和独立 V。V 和 check 只做最后对照。

GPU 路径由 `gpu_fit.py` 在 CUDA 上以双精度并行计算各延迟和各记录的残差，仅用于这里的固定单轴、无重力和无接触模型。CPU 上的 SciPy 对每档延迟单独优化 J、b。两条路径都用原 MuJoCo 模型复核，并复用这些轨迹画图。若改变关节动力学、积分器或执行器，需一起更新 GPU 递推公式，并用 `.venv/bin/python -m unittest discover -s tests -p test_gpu_fit.py -v` 在本目录核对。

`motor_fit.json` 的 `device` 和 `backend` 标明实际后端。`timing.search_s` 包含初始化和搜索，`fit_s` 还包含复核，`total_s` 从加载数据算到报告生成，均以秒为单位。这些时间都排除模拟记录生成。比较性能时两次 `fit` 指向同一个数据集，分别用不同的 `--out`。

拟合使用原有零重力、单轴 MuJoCo 模型，物理步长 0.25 ms，以真实发送时间零阶保持输入，并在真实 RX 时间比较输出。J、b 跨训练记录共享，延迟遍历 0–12 ms、步长 1 ms。三种固定先验为原始参数、J/b 同时乘 N²、仅 J 乘 N²。优化仅使用训练数据。

第一轮查看：

- V 的位置 RMSE / 实际目标峰峰值建议 ≤5%，同时看绝对误差与最差一次。
- 三种先验与拟合后的误差是否清楚地改善。
- 正负换向误差是否相似；持续有规律的残差可能需要加入摩擦或齿隙模型。
- 延迟分数是否有清楚的低点；边界最优、平坦分数、J/b 接近搜索边界时，报告会给出复核提示。
- 仅完成 step 时，报告会提示频段验收待补扫频。

输出不会写入 `identified_pace.yaml` 或修改训练模型。空载有效参数后续还需结合连杆惯量去重、悬空关节与真实工作轨迹验证。

## 6. 后续扫频与其他型号

低频 L 为第一扩展频段。每档仍先完成该档 probe 的现场复核，再一次运行一条：

```bash
"$SYSID_PY" 01-motors/sysid_free/run.py plan \
  --motor 12 --group B --kind L --rate 500 \
  --out 01-motors/sysid_free/runs/preview-l-01
```

| 频段 | 频率 | 有效激励时间 | 名义幅值 4310系 / 3507 |
|---|---|---:|---|
| L | 0.5–3 Hz | 20 s | 0.060 / 0.050 rad |
| M | 3–8 Hz | 14 s | 0.025 / 0.020 rad |
| H | 8–16 Hz | 12 s | 0.010 / 0.008 rad |
| X，仅3507 | 16–24 Hz | 10 s | — / 0.005 rad |

首尾另加静止段。先预览、再现场决定是否把 `plan` 改为有完整安全记录的 `collect --execute`。发送率和实测有效反馈率均须达到最高激励频率的 20 倍；频率越高，小幅摩擦和量化误差越明显。

扫频记录通过审查并加入同一数据集后，重新拟合到一个新的结果目录。报告会按已知 Chirp 相位做局部正弦/余弦回归，排除淡入淡出、不足两周期、响应不足 10 个位置量化格的窗口。有效窗口生成 `frequency.csv` 和 `frequency.png`，可比较幅频、相频及模型误差。建议筛查增益差 ≤1.5 dB、相位差 ≤10°。没有有效窗口时，会保留“频段待验收”的提示。

换测 DM4310P 时用 `--motor 11`；换测 DM3507 时用 `--motor 33`。每颗重新填写完整型号、SN、安全检查、q0 和记录目录，从 S 开始。3507 自动读取专用量程与小幅增益，禁止沿用 4310 的安全记录。

## 7. 保护、数据和常见问题

| 工况 | 4310系探测 / 扩展 | 3507探测 / 扩展 |
|---|---|---|
| 实测相对偏移停机 | 0.040 / 0.140 rad | 0.030 / 0.110 rad |
| 速度停机 | 0.7 / 3.0 rad/s | 0.6 / 2.5 rad/s |
| 估计或回读力矩停机 | 0.15 / 0.60 Nm | 0.06 / 0.16 Nm |
| 相电流独立保护上限 | 0.5 / 1.0 A | 0.4 / 0.8 A |

两种温度任一达到 50°C，或相对开始升高 10°C，立即停机。上述为原始设计中的保守筛查值，现场还应取额定与夹具允许值中更严格的一项。软件监测存在采样与执行时差，独立保护应先完成验证。

每次实机目录保存：

- `serial.jsonl`：每次 TX 的完整 30B 串口帧、主机写入起止时间；每次 RX 原始串口分块与主机接收时间。16B 反馈帧可以按协议重新组装，8B CAN 负载完整保留。
- `states.jsonl`：每个解析出的状态，包括检查、使能、刚度建立、试验和失能阶段。
- `trial.npz`：仅正式波形段，TX/RX 长度允许不同。含共享时间原点、编码后目标、实际增益/速度前馈/前馈力矩、请求值、角度/速度/力矩/故障/温度。
- `metadata.json`：型号、ID、q0、软硬件现场信息、寄存器、安全记录、代码版本、完成/失败状态和失能确认。
- `quality.json`、`report.html`、`trial_01.png`：质量结论和图表。

时间戳是**主机串口写入/帧解析时刻**。同一读取批次里的多个帧会拥有非常接近的解析时间；报告显示的是主机看到的间隔。设备发送时刻、CAN 硬件时间戳、逐帧序号、实时母线电压与相电流均列为缺失通道，保留独立设备记录供复核。

| 现象 | 处理 |
|---|---|
| 默认 collect 只生成预览 | 现场条件满足后，手动提供 `--execute`、`--safety`、`--port` 并输入确认文字 |
| TIMEOUT 不符或为 0 | 现场验证硬件看门狗，记录回读值和断线停机；采集器保持只读 |
| 未收到使能确认 | 查看日志、串口占用和实测应答时间；保持独立急停可用，先排查时序 |
| `反馈超过 3 个周期` | 检查模块、USB 调度、线缆和终端负载；降到较低发送率后重做 probe 与保护验证 |
| 量化后越界 | 保留失败记录，重新设计更小的候选波形；程序拒绝在线裁剪 |
| 小角度动作不明显 | 先检查反馈、驱动状态与摩擦，不自动加大参数 |
| 目录已存在 | 换一个带日期或轮次的新名字，保留旧记录 |
| 只有 B 数据，拟合被拒绝 | 补 P1 和独立 V；先完成各档 probe 的复核 |
| 无有效扫频窗口 | 查看实际响应幅度与反馈率；先验收低频，必要时补定频实验 |
| `aborted` 或失能未确认 | 先完成现场停机与排查，该记录排除参数拟合 |

## 8. 软件验证与实验记录

仅运行本功能的定向检查：

```bash
"$SYSID_PY" -m unittest discover -s 01-motors/sysid_free/tests -v
```

本轮 10 项检查全部通过。验证范围包括三型号与现有驱动逐字节一致、单次读取多帧完整记录、空载 probe 模拟、故障触发失能、TIMEOUT 不符提前拦截、未确认配置拦截、反馈间隔异常拒收，以及拟合结果新增列的 CSV 导出。未运行仓库全量测试。

每次真机试验结束，建议记录：日期、型号/SN、固件/硬件、适配器、供电与独立保护、命令、TX/RX 频率与 P95/P99/最大间隔、峰值角度/速度/力矩、初末温度、失能结果、图表判断及下一步。按仓库规则同步到 [`docs/HANDOVER.md`](../../docs/HANDOVER.md)，频率/延迟和跟踪数据追加到 [`bench_id/bench_log.md`](../bench_id/bench_log.md)。原始录包保存在本地，Git 中仅保留代码、说明和轻量结果摘要。
