# Stage 01 · 电机与 CAN 总线实测基准日志（Bench Log）

记录不同 CAN 适配器、挂载电机数量与收发模式下的真实刷新率、单轮耗时分布、收帧完整率及 MIT 跟踪精度，作为 Stage 02 PACE 延迟初值与 Stage 05 真机部署频率设定的依据。

---

## 记录 #1 · 2026-12-17 · 单路普通 USB2CAN（2 颗电机基线）

- **测试主机**：`finnox-Legion-R7000-APH9`
- **硬件接口**：达妙普通 USB2CAN（`/dev/ttyACM0 @ 921600 bps`）
- **被测电机（2 颗）**：
  - `left_hip_pitch`：`0x11 / 0xA1`（`DM4310P`，MIT `12.5 / 30 / 10`）
  - `left_hip_roll`：`0x12 / 0xA2`（`DM4310`，MIT `12.5 / 30 / 10`）
- **驱动版本**：[`01-motors/dm_control_python/DM_CAN.py`](../dm_control_python/DM_CAN.py)（提交 `330c1c3`）

### 1.1 通信刷新率与延迟压测（`test_04_rate_benchmark.py`，`batch` 模式，`wait-ms=0.5`，500 轮）

| 测试模式 | 电机数 | 平均频率 | mean | median | P95 | P99 | max | `0x11` 收帧率 | `0x12` 收帧率 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `refresh`（不使能） | 2 | **1202.7 Hz** | 0.81 ms | 0.78 ms | 0.89 ms | 1.10 ms | 3.93 ms | 500/500 (100.0%) | 500/500 (100.0%) |
| `MIT 零力`（使能） | 2 | **1201.5 Hz** | 0.81 ms | 0.78 ms | 0.95 ms | 1.45 ms | 2.72 ms | 500/500 (100.0%) | 500/500 (100.0%) |

- **分析**：扣除脚本中设置的 `wait_ms = 0.50 ms` 后，2 颗电机实际串口收发 + CAN 往返 + Python 耗时仅约 **`0.31 ms`**（约 `0.155 ms/颗`），收帧完整率 **100.0%**，抖动极小（P99 < 1.5 ms）。
- **扩展结论**：厂家确认普通单路 USB2CAN 无法稳定同时带 10 颗电机，后续换装新购 **双路 CAN 模块** 后，按每路 5 颗电机继续追加记录 #2。

### 1.2 MIT 正弦跟踪实测（`test_03_mit_sine.py`，`amp=0.3 rad`, `freq=0.5 Hz`, `kp=8.0`, `kd=0.8`, `rate=100 Hz`）

| 电机 | 实测循环频率 | 跟踪 RMSE | Max \|err\| | 结束 MOS 温度 | 备注 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `left_hip_roll [0x12/0xA2 DM4310]` | **99.0 Hz** (990 步) | **0.0238 rad** | **0.0326 rad** | 27 °C | 单测平滑无异常 |

---

## 待追加记录模板（新购双路 CAN 模块到货后）

- **记录 #2**：新双路 CAN 模块型号 / 接口确认、单路 5 颗（左腿 `0x11~0x15`）与双路 10 颗并发压测对比。

## 空载辨识软件验证 · 2026-12-17（离线，未接物理电机）

- 工作分支：`sysid/20261217-free-motor-workflow`。
- 运行说明：[`sysid_free/README.md`](../sysid_free/README.md)。新增 `plan / collect / inspect / review / fit / demo` 入口、单次实验原始记录与 HTML/PNG/CSV 报告。
- 环境：Python 3.12，MuJoCo 3.5.0；本地隔离虚拟环境。原参考包的固定版本环境仍保留。
- 定向检查：`01-motors/sysid_free/.venv/bin/python -m unittest discover -s 01-motors/sysid_free/tests -v`，**10/10 PASS**。覆盖三型号精确编码、同批多帧记录、完整 probe 模拟、故障失能、失能反馈缺失、看门狗不符提前拦截、未确认条件拦截、时间异常拒收、已知相位 Chirp 局部窗口。
- 三型号参考恢复：`OPENBLAS_NUM_THREADS=1 01-motors/sysid_free/.venv/bin/python 01-motors/sysid_free/Damiao_SysID_kit/identify.py --self-test`，**全部 PASS**：

| 合成型号 | 恢复 J (kg·m²) | 恢复 b (N·m·s/rad) | 恢复等效延迟 |
|---|---:|---:|---:|
| DM4310 | 0.0027871717998 | 0.0277313617565 | 3 ms |
| DM4310P | 0.0026287567980 | 0.0203071221331 | 3 ms |
| DM3507 | 0.0003715784942 | 0.0020894754310 | 3 ms |

- 离线候选入口验证：`run.py plan --motor 12`、`run.py collect --motor 33`（缺省无 `--execute`），均只生成波形和报告，无设备访问。
- 图表验证：浏览器打开合成 B 记录与 S 候选预览，已验证 6 个图表绘制、时间区间放大、鼠标读数和明确的数据来源标签。
- 本节的 J/b/延迟来自已知参数生成的合成记录，用于验证程序恢复能力。真实频率、延迟、跟踪误差与温升等待现场试验。
- 当前硬件条件沿用交接记录：截图 TIMEOUT=0；运动入口要求现场确认独立急停、独立相电流/母线保护、非零看门狗与断线停机实测，并在每次运动前只读核对模式、量程和 TIMEOUT。未修改物理设备任何参数。

### 完整含噪 B/P1/V 合成闭环结果

- 命令：`OPENBLAS_NUM_THREADS=1 01-motors/sysid_free/.venv/bin/python 01-motors/sysid_free/run.py demo --motor 12 --out 01-motors/sysid_free/runs/demo-dm4310-v2`。
- 已知答案：`J=0.0027871718 kg·m²`，`b=0.02773136 N·m·s/rad`，等效延迟 `3 ms`。
- 恢复结果：`J=0.0027870076497 kg·m²`，`b=0.0277322348971 N·m·s/rad`，等效延迟 `3 ms`。
- 独立 V：位置 RMSE `1.03175455e-5 rad`，速度 RMSE `0.000201216 rad/s`，实际指令峰峰值归一化误差 `0.0064704%`。
- 合成反馈：约 `500 Hz`，RX P99 间隔约 `2.069 ms`，最大约 `2.079 ms`，RX/TX 主机计数比 `100%`。这些值来自合成输入时间网格。
- 首轮完整导出发现 CSV 字段集合不一致（`BUG-009`）；修复为全记录字段并集，新增检查后 **10/10 PASS**，复用已保存参数重新导出完整 HTML/PNG/CSV，省去重复优化。
- 本地报告：`01-motors/sysid_free/runs/demo-dm4310-v2/result/report.html`。正式实机测试记录继续追加。

### 2026-12-17 · 网页辨识台定向验证（模拟数据）

- 通过 `sysid_free/workbench.py` 的 `Bench.action` 执行 12/A2 首轮 9 条模拟记录。1000 Hz，S、B、P1、D1、V 各一次探测，B、P1、D1 各一次阶跃，V 一次验证。9 条均可复核，5 条探测排除拟合。
- V 模拟数据的 TX 1000 Hz，RX 999.987 Hz，RX P95/P99/最大间隔 1.0543 / 1.0696 / 1.0786 ms，RX/TX 100%，峰值偏移 0.08194 rad、峰速 1.19967 rad/s。温度为合成常数 25 °C。
- 另取 500 Hz 合成 B/P1/V，0–12 ms 搜索任务运行约 13 分钟后退出 143。本次仅在验证进程内缩到 2/3/4 ms 复跑，恢复 J=0.00278701893 kg·m²、b=0.02773089537 N·m·s/rad、延迟 3 ms。V 位置 RMSE 1.02031e-5 rad，速度 RMSE 0.0002046 rad/s，相对实际指令峰峰值误差 0.00640%。本机报告在 `runs/web/20261217-190542-12-2aa485/result-bd5c0c/report.html`。
- 浏览器实点 DM3507 D1/L 合成扫频的急停。模拟串口另验跨进程中止、停止后 3 次失能帧及回包确认。本轮无真机运动、真实延迟或停机时间测量。

### 2026-12-17 · RTX 4060 全网格对照与交互报告（模拟数据）

在 `01-motors/sysid_free` 使用同一份 `runs/demo-dm4310-v2/dataset`，DM4310（12/A2），500 Hz。B、P1 各 5.44 s 参与训练，V 5.52 s 仅用于独立验证。两端均设置 `OPENBLAS_NUM_THREADS=1`，从 0 到 12 ms 每隔 1 ms 独立优化一次。计算时间取本机墙钟，不含生成模拟记录。无物理串口访问、使能或实机延迟测量。

| 路径 | 搜索结束 | 拟合含 MuJoCo 复核 | 读取至报告 | 最优延迟 | V 位置 RMSE |
|---|---:|---:|---:|---:|---:|
| 改动前 CPU，原版 MuJoCo 逐候选 | 约 702.90 s | 715.05 s | 729.10 s | 3 ms | 1.03175455e-5 rad |
| RTX 4060 Laptop 8 GiB，Warp 1.16.0，最终交互报告 | 0.632 s | 12.87 s | 15.01 s | 3 ms | 1.03175455e-5 rad |

- 原版通过包裹 `identify.fit` 与 `run.fit_dataset` 的计时脚本测得，CPU 搜索结束取从读入至 12 ms 回调的累计时间。GPU 计时从求解器初始化至首次复核，已缓存 CUDA 内核。旧版在 `runs/bench-4060-cpu-192620/{timing,motor_fit}.json`，最终版在 `runs/web/20261217-193037-12-4060ab/result-interactive/motor_fit.json`。CPU 基线期间也进行了开发验证，单机单次计时，负载与首次编译都会影响用时。
- 全流程约快 48.6 倍，含 GPU 并行残差、复用先验得分和避免绘图重复回放。另一次同数据 GPU 总耗时 15.07 s，浏览器模拟入口 15.06 s。现有 `--backend cpu` 也复用复核轨迹，复测时会节省原版的绘图回放时间。
- GPU 结果 J=0.00278700764967 kg·m²、b=0.0277322348944 N·m·s/rad，V 速度 RMSE 0.000201216 rad/s，位置误差占实际指令峰峰值 0.00647%。与原版对应 13 组解的最大绝对差为 J 1.23e-11 以内、b 8.66e-10 以内、得分 1.01e-16 以内。三型号在 0/3/12 ms、异步收发与不同长度下逐点对照 MuJoCo，容许绝对差 1e-10，全部通过。
- 另加 22 s 的 B/L 合成扫频，TX 500 Hz，RX 499.9998 Hz，RX P99 2.06891 ms，计数比 100%，温度为合成常数 25 °C。四条合计搜索 1.35 s、含报告 32.90 s，找回 3 ms。有效扫频窗口 13 个，报告 `runs/web/20261217-194115-12-c40fab/result-cuda/report.html`。浏览器核对图例、缩放、联动游标、延迟候选、扫频和验证误差。

复测命令（输出目录每次换新）如下。

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python run.py fit runs/demo-dm4310-v2/dataset --backend cuda --out runs/retest-cuda
OPENBLAS_NUM_THREADS=1 .venv/bin/python run.py fit runs/demo-dm4310-v2/dataset --backend cpu --out runs/retest-cpu
```

### 2026-12-17 20:00 · 普通 USB2CAN 三颗电机只读复核

在 `sysid_free` 执行 `.venv/bin/python run.py inspect --motor <编号> --port /dev/ttyACM0 --out runs/diagnostic-…`。每颗各 12 次读寄存器和 1 次状态查询，13 发 13 回。三组均为 MIT，编号、P/V/T 匹配配置。未执行使能、失能、清故障或写寄存器。单次快照仅供诊断。

| 记录目录 | 电机 | 状态帧数据首字节 | TIMEOUT | 驱动 / 线圈 °C |
|---|---|---|---:|---:|
| diagnostic-20261217-200005-11 | DM4310P 11/A1 | 0x11 | 0 | 27 / 25 |
| diagnostic-20261217-200006-12 | DM4310 12/A2 | 0x12 | 0 | 27 / 24 |
| diagnostic-20261217-200007-33 | DM3507 33/C3 | 0x33 | 0 | 30 / 24 |

另在浏览器点击「连接电机」两次读取 11/A1，每次 13 发 13 回，驱动 / 线圈 27 / 26 °C。原始记录在 `runs/web/20261217-200349-11-49eed7` 和 `runs/web/20261217-200405-11-746258`。高四位 1/1/3 与编号高位一致，状态待独立核实，工作台保留运动锁定。

---

## 记录 #2 · 2026-12-18 · 双路 `USB2CANFD_D` (V2 固件) · 单通道 3 颗异构电机首测

- **测试主机**：`finnox-Legion-R7000-APH9`
- **硬件接口**：达妙双路 `USB2CANFD_D`（`34b7:6632`，`SN=987313FA003F94271B301410CE4E9CE7`，已升级 V2 固件，`CAN1 = ch0`，经典 CAN `1 Mbps`，软件 120Ω 终端电阻开）
- **被测电机（3 颗同挂 ch0）**：
  - `left_hip_pitch`：`0x11 / 0xA1`（`DM4310P`，`12.5 / 30 / 10`）
  - `left_hip_roll`：`0x12 / 0xA2`（`DM4310`，`12.5 / 30 / 10`）
  - `left_arm_yaw`：`0x33 / 0xC3`（`DM3507`，`12.566 / 50 / 5`）
- **驱动版本**：[`01-motors/dmcan_fd/dmcan_bus.py`](../dmcan_fd/dmcan_bus.py)（`libdmcan.so v2.1.0` + `send_can_batch` + `LOW_LATENCY`）

### 2.1 通信刷新率与延迟压测（`test_04_rate_benchmark.py --motor all --channel 0 --cycles 500`）

| 测试模式 | 电机数 | 发帧频率 | mean | median | P95 | P99 | max | `0x11` 收帧率 | `0x12` 收帧率 | `0x33` 收帧率 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `refresh`（不使能，`wait-ms=0.5`） | 3 | **1550.6 Hz** | 0.61 ms | 0.61 ms | 0.67 ms | 0.71 ms | **0.75 ms** | 443/500 (88.6%) | 442/500 (88.4%) | 442/500 (88.4%) |

- **物理带宽分析**：
  - 经典 CAN `1 Mbps` 下单帧（8B + 帧开销/位填充）约 `0.125 ms`，3 颗电机一轮 `3 TX + 3 RX = 6 帧` 物理线速上限仅约 **`1333–1370 Hz`**；
  - `wait-ms=0.5` 时脚本发帧高达 `1550.6 Hz`，已超过 1 Mbps 经典 CAN 物理上限，实际稳定回包 `1550.6 × 88.5% ≈ 1372 Hz`（几乎跑满 1 Mbps 线速，3 颗同步均匀），且端到端抖动极低（`max = 0.75 ms`，较老单路串口 `max = 3.93 ms` 降低 >5 倍）；
  - 降低发帧至 ≤1000 Hz（`--wait-ms 0.9~1.0`）即可达到 `100%` 收帧；若后续将电机切至 `CANFD 1M/5M` 并开启 `--canfd`，可进一步突破经典 CAN 1 Mbps 物理瓶颈。
