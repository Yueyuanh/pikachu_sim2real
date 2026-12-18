# Pikachu Sim2Real 项目交接与进度总控文档（HANDOVER）

> **文档定位**：本文件是 `pikachu_sim2real` 仓库的**实时状态单一真源（Living Handover Doc）**，供人类协作者与任意新接手的 AI Agent 在 1 分钟内掌握：整体 Pipeline 跑到哪一步、已做哪些测试与数据、踩过和修过哪些 Bug、以及下一步该做什么。
> **维护约定**（已在根目录 [`AGENTS.md`](../AGENTS.md) 设为自动规则）：每次运行完测试、修复 Bug、推进阶段或用户主动要求记录时，均须同步更新本文档。

- **最后更新时间**：`2026-12-18 16:36 (+08:00)`
- **当前所处阶段**：**Stage 01 · 双路 `USB2CANFD_D` V2 固件实机跑通（`1550.6 Hz`）+ Stage 02 · `02-real2sim-pace` 完整安全标定/分级采集/拟合回灌工程与操作手册已落盘（离线 14/14 PASS）**
- **云端仓库**：<https://github.com/Yueyuanh/pikachu_sim2real.git>
- **上游训练仓**：`/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu`（已完成初版 23-DoF 模型训练与同仿真环境 Sim2Sim）
- **历史部署参考仓**：`/home/finnox/Pikachu/PikachuRobot/pikachu_deploy`（上一代 14-DoF 实机部署代码，含 `DSPowerProtocol.py` 与 `HiPNUC HI13` 驱动参考）

---

## 一、Pipeline 5 阶段总进度看板

| 阶段 | 目录 | 状态 | 已完成内容 | 当前阻塞 / 待办 | 下一步验收标准 |
| :--- | :--- | :---: | :--- | :--- | :--- |
| **Stage 01** | [`01-motors/`](../01-motors/README.md) | 🟡 **进行中 (约 70%)** | 1. 整理 3 款达妙电机空载标定参数至 `configs/`<br>2. 收编并修复 `dm_control_python/DM_CAN.py` 5 处隐患<br>3. 新增共享纯 Python 双路 `USB2CANFD_D` 驱动 [`01-motors/dmcan_fd/`](../01-motors/dmcan_fd/dmcan_bus.py)（ctypes 绑定 `libdmcan.so`，支持 ch0+ch1 同开、`send_can_batch` 批量发帧、硬件微秒时间戳与低延迟档位）<br>4. 重构 [`01-motors/test/`](../01-motors/test/README.md) 与 [`01-motors/sysid_free/`](../01-motors/sysid_free/README.md)（33/33 离线单测通过）<br>5. 同步更新 `configs/robot_topology.yaml` 与 `99-pikachu-usb.rules`（2 台 `USB2CANFD_D` 按序列号固定）<br>6. **首台 `USB2CANFD_D` 升级 V2 固件并实机跑通 3 颗异构电机（`0x11/0x12/0x33`）压测**：`1550.6 Hz`、`P99=0.71 ms`、`max=0.75 ms`（跑满经典 CAN 1 Mbps 物理带宽） | 1. 复测 `--wait-ms 1.0` 确认 1000 Hz 下 3 电机 100% 完整率，并实测 MIT 正弦与 `sysid_free` 空载辨识<br>2. 后续扩展至单路 5/10 颗与双路 20 颗压测<br>3. 3 颗德晟舵机 MJCF 关节名与 ID 待补全<br>4. 全机 23 关节零点与正方向标定 | 双路 `USB2CANFD_D` 稳定带通全机 20 颗电机 + 3 颗德晟舵机 + HI13 IMU，完成 3 型号实机空载辨识并记录真实频率/延迟基线 |
| **Stage 02** | [`02-real2sim-pace/`](../02-real2sim-pace/README.md) | 🟡 **进行中 (约 75%)** | 1. 在 `mjlab_pikachu` 完成 234 对真实凹面 STL 干涉扫描（全机 23 关节同时扫频最小净空 `7.50 mm`）与 RTX 4060 GPU 并行拟合闭环（`RMSE 0.0045 rad`）<br>2. **完整建成 [`02-real2sim-pace/`](../02-real2sim-pace/README.md) 工程**：配置 SSOT（`pace_v038.yaml`、`joint_calibration.yaml`）、核心模块（`common/` 含 Motor↔URDF 双向换算、单/双限位偏置解算、8 重实时护栏、五段式余弦轨迹、双路 `USB2CANFD_D` + 物理 `MockOfflineRig`）、L1 只读巡检与交互式方向/限位零点标定（`calibration/`）、L0~L5 渐进安全采集与 200 Hz 重采样（`excitation/`）、GPU 拟合桥接（`pace_fit/`）、验收门禁（`evaluation/`）与回灌导出（`export_to_mjlab/`）<br>3. 生成 6 张 3D 渲染/原理高清示意图并编写完整现场操作手册 [`OPERATION_MANUAL.md`](../02-real2sim-pace/docs/OPERATION_MANUAL.md)<br>4. 同步修复 `configs/robot_topology.yaml` 23 关节 V038 STL 软限位与 3 舵机真实关节名（`BUG-022`）；全链路离线测试 **14/14 PASS**（含上游 `mjlab.sysid` 校验） | 悬空工装就位后，按手册严格执行 L1 无力矩方向/限位零点标定 → L2 单关节 → L3 单肢体 → L4 半身正式实机采集 | 实机 L4 半身 Chirp 采集 + 120–180 轮 CMA-ES 拟合 + 跨增益盲测验收通过 + 回灌 `mjlab_pikachu` |
| **Stage 03** | [`03-model-bridge/`](../03-model-bridge/README.md) | ⚪ 未开始 | 已定义 `policy.onnx + policy_meta.yaml + scene.xml` 交付契约 | 待从 `mjlab_pikachu` 导出初版 23-DoF ONNX 与 MJCF 快照，并编写 `verify_contract.py` | 契约脚本 0 报错锁定 23-DoF 关节映射与 IO 签名 |
| **Stage 04** | [`04-sim2sim-onnx/`](../04-sim2sim-onnx/README.md) | ⚪ 未开始 | 已确定部署同源 `policy_core` 架构（与真机 100% 共享） | 依赖 Stage 03 策略包与 Stage 02 辨识延迟/摩擦 | 原生 MuJoCo + ONNX Runtime 独立验收通过（**上真机前强制红线**） |
| **Stage 05** | [`05-real-deploy/`](../05-real-deploy/README.md) | ⚪ 未开始 | 已完成安全检查表、6 态 FSM 设计与 `deploy_safety.yaml` 配置模板 | 依赖 Stage 01~04 全部通过；首版用 **Python** 跑通 | 吊装首测 → 轻触地站立 → 23-DoF 全身行走 + 黑匣子录包回流 |

---

## 二、当前硬件与软件基线快照

- **构型与控制范围**：**23-DoF 全身统一由 ONNX 策略联合控制**，全部关节 **无外置减速比**（`external_gear_ratio = 1.0`）。
  - **20 颗达妙电机**：腿部 10（`0x11~0x15/0xA1~0xA5`、`0x21~0x25/0xB1~0xB5`）+ 手臂 8（`0x31~0x34/0xC1~0xC4`、`0x41~0x44/0xD1~0xD4`）+ 头部 2（`0x51~0x52/0xE1~0xE2`）。
    - `DM4310P` × 4（`hip_pitch`, `arm_pitch`）：10:1，MIT `12.5 / 30 / 10`
    - `DM4310` × 14（其余腿/臂/头关节）：10:1，MIT `12.5 / 30 / 10`
    - `DM3507` × 2（左右 `arm_yaw` `0x33/0xC3`, `0x43/0xD3`）：7:1，MIT **`12.566 / 50 / 5`** ⚠️
  - **3 颗舵机**：德晟 **DSPower** 串口总线智能舵机（协议 v4.01，`/dev/ds_ttl`，`115200`，支持 `SYNC WRITE 0x83`），已对齐 V038 MJCF 关节名 `head_yaw_joint`、`tail_pitch_joint`、`tail_yaw_joint`（实装舵机 ID 1/2/3 待现场核对）。
  - **IMU**：**HiPNUC HI13**（`/dev/usb_imu`，`115200`）。
- **CAN 适配器现状（重要变更跟踪）**：
  - 已切换至 **2 台达妙双路 `USB2CANFD_D`**（`34b7:6632`，均已确认 V2 固件可用，共 4 路 CANFD，按序列号固定在 `99-pikachu-usb.rules` 与 `configs/robot_topology.yaml`）：
    - `can_lower`（Leg 下半身）：`SN=B0CA927B448C54187977A7A4D8AA1E98` → `/dev/dmcan_lower`（`ch0` 左腿 5 颗、`ch1` 右腿 5 颗）
    - `can_upper`（Arm+Head 上半身）：`SN=987313FA003F94271B301410CE4E9CE7` → `/dev/dmcan_upper`（`ch0` 左臂 4 颗、`ch1` 右臂 4 颗 + 头部 2 颗）
  - ⚠️ 系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 尚为旧版对调映射，需执行 `sudo cp 05-real-deploy/launch/99-pikachu-usb.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger` 刷新软链。

---

## 三、当前测试整体情况汇总（Test Matrix）

详细原始压测数据另存于 [`01-motors/bench_id/bench_log.md`](../01-motors/bench_id/bench_log.md)。

| 日期 | 测试项 / 脚本 | 测试对象与环境 | 状态 | 实测结果摘要 | 备注 |
| :--- | :--- | :--- | :---: | :--- | :--- |
| 2026-12-18 | `test_00_scan_robot.py --readonly` + `test_offline_dmcan_fd.py` (6项) + `test_pace_pipeline.py` (8项) | 实机双台 `USB2CANFD_D` (`B0CA..` lower ch0/1 + `9873..` upper ch0/1，均 V2 固件) 只读 4 路开启校验 + 全离线 14 项单测 | ✅ **适配器 4 路全开 / 14/14 离线 PASS** | 两台双路适配器 4 个通道全部成功打开；检出系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 序列号与现接线对调；当时整机尚未上电（0/20 回包），待用户合闸上电后实跑 `test_00_scan_robot.py` | 全程纯只读不使能；已同步更新 `robot_topology.yaml` 逐关节 `channel: 0/1` 与 `99-pikachu-usb.rules` |
| 2026-12-18 | `02-real2sim-pace/tests/test_pace_pipeline.py` (8项) + `01-motors/test/test_offline_dmcan_fd.py` (6项) + `run_excitation.py --stage L0_offline --group legs_10 --mock-sim` | 纯离线 `MockOfflineRig` (10 关节含反向+限位偏置+编码器零偏) + `mjlab.sysid.cli.validate_trajectory_data` 跨仓校验 | ✅ **14/14 PASS** | 双限位自动标定精确找回反装方向与零偏（URDF 0° 复核误差 `<=0.03°`）；标定门禁/L2单关节约束/8重护栏/`BUG-017` ID 叠加全覆盖；L4/L0 模拟采集 200 Hz 重采样产物 `chirp_data.pt` 通过上游 `mjlab.sysid` 严格校验，验收与 YAML/JSON 导出闭环全通 | 无实体电机使能；同时验证更新 `robot_topology.yaml` 对 Stage 01 零回归 |
| 2026-12-18 | `test_04_rate_benchmark.py --motor all --channel 0 --cycles 500` | 实机 `USB2CANFD_D` (V2 固件, `ch0`, 经典 CAN 1 Mbps) + 3 颗异构电机 (`0x11/0x12/0x33`) | ✅ **PASS** | 发帧 **1550.6 Hz**，`mean=0.61 ms`、`P95=0.67 ms`、`P99=0.71 ms`、`max=0.75 ms`；收帧 `443/442/442` (~88.5%，即 `1372 Hz` 跑满经典 CAN 1 Mbps 物理线速上限)；MOS 27–30 °C | 抖动较老串口 (`max 3.93 ms`) 降 5 倍+；`--wait-ms 0.9~1.0` 可 100% 收帧，详记入 `bench_log.md` |
| 2026-12-18 | `test_01_read_status.py --motor all --channel 0` & `dm-motor-sdk/build/transport_check --backend dmcan --sn B0CA927B448C54187977A7A4D8AA1E98 --channel-mask 0x1` | 实机 `USB2CANFD_D` (`34b7:6632`, `SN=B0CA927B448C54187977A7A4D8AA1E98`) | 🟡 权限已通，**固件版本不匹配 (`BUG-021`)** | USB 权限与设备打开成功，但实测模块出厂为老版 **V1 固件（`app v1.0.0.3`）**，不兼容 `libdmcan v2.1.0`（报 `tx credit sync failed` / `enable_channel dmcan=5`） | 需先用达妙上位机将 `USB2CANFD_D` 升级至 V2.0.0+ 固件；驱动已新增 V1 固件明确报错提示 |
| 2026-12-18 | `test_offline_dmcan_fd.py` (6项) + `sysid_free/tests/{test_web,test_workflow}.py` (27项) + `test_01_read_status.py --list-devices` | 双路 `USB2CANFD_D` (`34b7:6632`) 离线模拟双通道 + 真实设备枚举 | ✅ **33/33 PASS** | `libdmcan.so` 加载与只读枚举成功识别 `USB2CANFD_D`（2通道，提示 `/dev/bus/usb/001/016` 待装 udev 权限）；双通道 `ch0+ch1` 路由、批量发送、`dmcan://0/ch0` & `ch1` 端到端扫描/检查/采集/失能确认全通过 | 无物理电机使能；装好 `99-pikachu-usb.rules` 后即可实机首测 |
| 2026-12-17 | `sysid_free` 实机 `0x11/0xA1 (DM4310P)` `S_probe` 首采 (`runs/web/20261217-205745-11-43d211/S_probe_r01_20272af6`) | 实机 `DM4310P` @ `/dev/ttyACM0`, 500 Hz | 🟡 通信/使能/失能全通，原激励过小未转动 | 实测 **481.4 Hz**、**2812/2812 (100.0% 零丢包)**、P99 `2.56 ms`、失能确认通过；因旧 `bench.yaml` `kp=1.0, amp=0.02 rad` 仅产生 `0.027 N·m` 低于 10:1 行星减速静摩擦（`BUG-020`），已调升激励参数并支持前端直调 `摆幅/Kp/Kd`，待复测 | 通信链路与 `BUG-017` 实机验证闭环 |
| 2026-12-17 | `.venv/bin/python run.py inspect --motor <11/12/33> --port /dev/ttyACM0 --out runs/diagnostic-…`，网页「连接电机」另读 11/A1 | 实机 11/A1、12/A2、33/C3，普通 USB2CAN | 🟡 通信通过，运动锁定 | 各 12 条寄存器 + 1 条状态，均收到 13 条回复，MIT、编号与量程通过。状态首字节分别 0x11/12/33，TIMEOUT 均为 0，驱动/线圈温度 27/25、27/24、30/24 °C | 仅 0x33 读寄存器和 0xCC 查状态，失能与编号位重叠待核实。未使能、清故障或写入 |
| 2026-12-17 | `.venv/bin/python -m unittest discover -s tests -p test_web.py -k unverified -k readonly -k monitor_only -k no_reply -v`，浏览器实点 | 模拟状态 0、1、3、0xA 与无回包，现场 11/A1 | ✅ 4 项通过 | 非零状态可查看快照，阻止监测和运动。2494 × 1321 可用窗口下检查页宽 2295 px，无横向溢出。连接及返回保留选项通过 | 仅定向测试 |
| 2026-12-17 | `OPENBLAS_NUM_THREADS=1 .venv/bin/python run.py fit runs/demo-dm4310-v2/dataset --backend cuda --out runs/web/20261217-193037-12-4060ab/result-interactive` 对照改动前 CPU | DM4310 模拟 500 Hz B/P1/V，RTX 4060 Laptop | ✅ 13/13 | 0–12 ms 均找回 3 ms，V 位置 RMSE 1.03175e-5 rad，GPU 搜索 0.632 s，含报告 15.01 s，原版 729.10 s | 同一份数据整体约 48.6 倍，含复用回放，见 bench_log |
| 2026-12-17 | `.venv/bin/python -m unittest discover -s tests -p test_gpu_fit.py -v` 与 `-p test_workflow.py -k report_ -k chirp_known -v`，浏览器和重复启动 web.py | 三型号模拟，额外 B/L 扫频 500 Hz | ✅ 3 + 3 项通过 | 0/3/12 ms 残差与 MuJoCo 差小于 1e-10。四条含扫频 32.90 s，13 个有效窗口。进度刷新、缩放、锁定读数、图例及端口提示通过 | 无真机运动，未跑全仓测试 |
| 2026-12-17 | `sysid_free/.venv/bin/python web.py`、浏览器与 `Bench.action` 离线演练 | 12/A2 模拟首轮 9 条，33/C3 模拟探测和 D1/L 急停 | ✅ 软件通过 | 1000 Hz 首轮含 D1，V 反馈约 999.99 Hz，P99 1.070 ms，计数比 100%。另用 500 Hz 合成 B、P1、V 在 2/3/4 ms 中找回 3 ms，V RMSE 1.02031e-5 rad | 0–12 ms 长任务本轮退出 143，缩小候选后导出并打开 HTML，未改变正式搜索范围 |
| 2026-12-17 | 本目录 `.venv/bin/python -m unittest discover -s tests -p test_web.py -v` 与 `-p test_workflow.py -k probe -k missing_disable -k timeout_zero -k quality_rejects` | 模拟串口与候选矩阵 | ✅ 12 + 5 项通过 | 51/51/59 条与 manifest 一致，覆盖心跳、拒绝跳步、读数不符、只读监测、跨进程停止、3 次失能及回包缺失 | 未跑全仓测试，待现场复测 |
| 2026-12-17 | 网页枚举与已有只读日志 `191526-11-1e6b04/inspect-30fb32` | 普通 USB2CAN `/dev/ttyACM0`，11/A1 | 🟡 现场待查 | 识别到 2e88:4603。一条 CTRL_MODE 读请求，日志无 RX，未取得寄存器值 | 无运动指令，参考 BUG-013 |
| 2026-12-17 | `run.py demo --motor 12 --out .../runs/demo-dm4310-v2`，导出修复后复用已保存参数重建图表 | DM4310 完整双向 B/P1/V **合成数据**，500 Hz、独立 TX/RX 时间戳、小噪声 | ✅ **PASS** | 找回 `J=0.00278700765 kg·m²`、`b=0.02773223490 N·m·s/rad`、`delay=3 ms`；V 位置 RMSE `1.03175e-5 rad`，归一化 `0.00647%`；HTML/PNG/CSV 已生成 | 原始合成答案 `J=0.0027871718,b=0.02773136,delay=3 ms`；修复 CSV 列名 `BUG-009`，无实机动作 |
| 2026-12-17 | `sysid_free/.venv/bin/python -m unittest discover -s 01-motors/sysid_free/tests -v`；`Damiao_SysID_kit/identify.py --self-test` | 纯离线模拟串口 + 三型号单轴 MuJoCo，未打开物理串口 | ✅ **PASS** | 10 项定向检查通过；三型号合成参数恢复均找回 3 ms 延迟（DM4310 `J=0.0027871718,b=0.0277313618`；DM4310P `J=0.0026287568,b=0.0203071221`；DM3507 `J=0.0003715785,b=0.0020894754`） | 覆盖逐帧记录、编码一致、保护拦截、故障/缺失失能确认、Chirp 相位窗口；无全量测试 |
| 2026-12-17 | 离线模拟串口单元测试 | `DM_CAN.py` + 4 个测试脚本 CLI | ✅ **PASS** | 限幅防回绕、双总线缓冲隔离、拆帧重组、`DM4310P/DM4310/DM3507` 缩放、`ERR`/温度解析、多电机交错收包回归全通过 | 无硬件依赖，可随时复跑 |
| 2026-12-17 | `test_03_mit_sine.py --motor 12` | `0x12/0xA2 (DM4310)` @ `/dev/ttyACM0` | ✅ **PASS** | **99.0 Hz** (990 步)，`RMSE = 0.0238 rad`，`Max\|err\| = 0.0326 rad`，`MOS = 27°C` | 单颗跟踪非常平滑 |
| 2026-12-17 | `test_03_mit_sine.py --motor both` | `0x11/0xA1` + `0x12/0xA2` @ `/dev/ttyACM0` | 🟡 **已修复，待实机复测** | 首次运行触发 `BUG-005`（`0x11` 初始反馈被丢弃）；已在 `330c1c3` 双重修复并通过模拟串口验证 | 待用户复跑实机确认 |
| 2026-12-17 | `test_04_rate_benchmark.py --motor both --cycles 500` | 2 颗电机，`batch` 模式，`refresh`（不使能） | ✅ **PASS** | **1202.7 Hz**，`mean=0.81 ms`, `P95=0.89 ms`, `P99=1.10 ms`, `max=3.93 ms`；两颗收帧率 **500/500 (100.0%)** | 扣除 `wait_ms=0.5ms` 后纯收发仅 ~0.31 ms |
| 2026-12-17 | `test_04_rate_benchmark.py --motor both --mit-zero --cycles 500` | 2 颗电机，`batch` 模式，`MIT 零力`（使能） | ✅ **PASS** | **1201.5 Hz**，`mean=0.81 ms`, `P95=0.95 ms`, `P99=1.45 ms`, `max=2.72 ms`；两颗收帧率 **500/500 (100.0%)** | 零丢包，极低抖动 |
| 2026-12-17 | 3 电机异构模拟串口与表格输出回归测试 | `0x11 DM4310P` + `0x12 DM4310` + `0x33 DM3507` | ✅ **PASS** | 验证 `DM3507` 独立量程 (`12.566/50/5`) 解码、自动柔和增益 (`kp=4.0, kd=0.3`)、中英文等宽分栏表格渲染及 4 脚本 `{11,12,33,both,all}` CLI | 离线验证通过，待实机复测 |
| 2026-12-17 | `mjlab_pikachu` 全身随机运动蒙特卡洛 STL 扫描（2,400 组）& `render_rom.py` 3D 残影渲染 | V038 23-DoF 全身随机姿态（XML 1200 组 / Safe Box 600 组 / Chirp Box 600 组） | ✅ **PASS** | XML 满限位碰撞率 **`82.7%`**（头号：`Arm<->Head` `68.6%`）；1D Safe Box **`9.5%`**；推荐 **Chirp Box `0.0%`（0/600 碰撞，0/600 预警，最极限净空 `7.11 mm`）** | 报告与 4 张 3D 残影/热点图已归档至 [`docs/v038_rom_and_interference.md`](v038_rom_and_interference.md) |
| 2026-12-17 | `mjlab_pikachu` `pytest tests/test_sysid_v038.py` & `python -m mjlab.sysid check-safety` | 固定基座 V038 23-DoF + 234 对真实凹面 STL 净空扫描 @ RTX 4060 | ✅ **PASS** | **6/6 全通过（9.8 s）**：全机 23 关节同时无干涉扫频 6 s **最小 STL 净空 `7.50 mm`**（`base_link<->left_arm_roll_link`）；头部 2D 安全框 `pitch [-35°,+10°] / roll [-10°,+12°]` 彻底解决穿模 | 提交 `8194305`；报告与 7 张图已归档至 `src/mjlab/sysid/report/`；`ruff`/`pyright`/`ty` 全零报错 |
| 2026-12-17 | `python -m mjlab.pace verify --group legs_10` | V038 固定基座双腿 10 关节，128 并行环境 × 45 轮，200 Hz，4 s Chirp @ RTX 4060 | ✅ **PASS** | 耗时 `2m56s`（~2.6 s/轮），`max_contacts=0`，`joint_rms` 由 `0.0301 rad` 降至 **`0.0060 rad` (0.35°)**，跨增益（`kp×0.7, kd×1.2`）验证 **`RMSE = 0.00454 rad` (0.26°)** | 45 轮为快速闭环验证；正式辨识建议 100–200 轮并适当提高扫频上限以彻底解耦 5 ms 级延迟与阻尼 |
| 待执行 | 3 电机实机 MIT 跟踪与压测 (`--motor 33` / `--motor all`) | `0x11/0xA1` + `0x12/0xA2` + `0x33/0xC3` @ `/dev/ttyACM0` | ⚪ 待测 | — | 同步验证 `BUG-005` 闭环与 3 颗异构电机共存 |
| 待执行 | 新双路 CAN 模块 5 颗 / 10 颗压测 | 待新模块到货后测腿部左 5 / 右 5 | ⚪ 待测 | — | 到货后先确认 `lsusb` / 接口类型 |

---

## 四、Bug 与工程隐患台账（Bug Tracker）

| ID | 发现日期 | 模块 | 现象 / 问题描述 | 根因分析 | 修复方案与提交 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- | :--- | :---: |
| **BUG-001** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 超量程 MIT 指令会发生 `uint16` 整型回绕，可能导致电机反向猛甩 | 上游原版 `LIMIT_MIN_MAX(x, min, max)` 未 `return x`，在 Python 中对不可变 `float` 无效 | 改为返回限幅值并在 `float_to_uint` 中接回（`330c1c3`） | ✅ 已关闭 |
| **BUG-002** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 无法注册或正确编解码 `DM3507`（左右 `arm_yaw`）与 `DM4310P` | 上游 `DM_Motor_Type` 与 `Limit_Param` 缺失两款型号（`DM3507` 量程为 `12.566/50/5`） | 枚举末尾追加 `DM4310P=12` 与 `DM3507=13` 及对应量程（`330c1c3`） | ✅ 已关闭 |
| **BUG-003** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 双总线多线程并发控制时，发送帧内容会被另一线程覆写串台 | 原版 `send_data_frame` 定义为类属性而非实例属性，所有 `MotorControl` 共享同一 numpy 数组 | 改为每实例独立 `.copy()` 并加 `threading.Lock()`（`330c1c3`） | ✅ 已关闭 |
| **BUG-004** | 2026-12-17 | `01-motors/dm_control_python/DM_CAN.py` | 无法监控电机报错与过温；`MasterID/SlaveID` 混查有碰撞风险；`recv_set_param_data` 丢弃半帧 | 原版只解析 `q/dq/tau`，忽略 `data[0]` 高 4 位 `ERR` 和 `data[6..7]` 温度；`motors_map` 混存收发 ID | 拆分 `tx_motors_map / rx_motors_map`，补全 `ERR / T_mos / T_rotor / age_ms` 与 `data_save` 拼接（`330c1c3`） | ✅ 已关闭 |
| **BUG-005** | 2026-12-17 | `DM_CAN.py` & `01-motors/test/test_03_mit_sine.py` | 单颗 `--motor 11/12` 正常，但 `--motor both` 报 `0x11 未收到初始位置反馈` | 循环内 `refresh(m11)` 后紧跟 `switchControlMode(m12)`，其 `recv_set_param_data()` 读空串口缓冲却静默丢弃了 `m11` 的状态反馈帧 | 双重修复：① `recv_set_param_data()` 将非参数帧转交 `__process_packet()`；② 测试脚本分离“全部切模式 → 全部刷新 → 全部使能”阶段（`330c1c3`） | 🟡 已修复，待实机复测 |
| **BUG-006** | 2026-12-17 | 硬件选型 / 传输层 | `01-motors/dm-motor-sdk` 无法驱动普通 USB2CAN；且厂家确认单路普通 USB2CAN 无法同时带 10 颗电机 | `dm-motor-sdk` 仅支持 `USB2CANFD V2 / SocketCAN`；普通单路模块带载 10 颗能力不足 | 已到货并切换为达妙双路 **`USB2CANFD_D` (`34b7:6632`)**；新增 `01-motors/dmcan_fd/` 共享 Python 驱动并重构 `test/` 与 `sysid_free/`，更新 `robot_topology.yaml` 与 `99-pikachu-usb.rules` | 🟡 已重构，待装 udev 实机复测 |
| **BUG-007** | 2026-12-17 | `mjlab_pikachu` `src/mjlab/pace/` | 固定基座 V038 仿真初跑报 `nefc overflow` 与 `Warp CUDA error 700` | `pikachu_v038_train.xml` 所有 STL 碰撞体默认 `contype=1/conaffinity=1`，去掉 `freejoint` 后相邻共原点连杆网格产生大量虚假接触导致 `njmax` 溢出 | `get_fixed_base_v038_spec(disable_collisions=True)` 在悬空 PACE 模式下清零碰撞掩码并剥离 `keyframe`，验证 `max_contacts=0` 后彻底消除 | ✅ 已关闭 |
| **BUG-008** | 2026-12-17 | `sysid_free/Damiao_SysID_kit/plan.py` | 参考 `bench.yaml` 独立保存 ID、MIT 量程、减速比和惯量/阻尼先验，后续与全局配置修改可能脱节 | 原参考包直接从截图快照读取硬件参数 | 保留截图快照，运行时从 `robot_topology.yaml` / `nominal_actuators.yaml` 刷新相应字段；新增采集器也读取同一真源；三型号编码与拟合自测通过 | ✅ 已关闭 |
| **BUG-009** | 2026-12-17 | `sysid_free/report.py` | 完整拟合完成后，CSV 导出报 `dict contains fields not in fieldnames: q_nrmse_actual_pp` | 拟合结果新增实际指令峰峰值误差列，CSV 列名只取第一条先验记录，列集合不一致 | 改为按所有记录的字段并集导出，新增导出定向检查；10/10 检查通过，已保存参数无需重算即可生成完整报告 | ✅ 已关闭 |
| **BUG-010** | 2026-12-17 | `mjlab_pikachu` `src/mjlab/sysid/` | Viser 全机 23 关节悬空扫频时，头部与躯干/肩部发生明显穿模干涉 | 初版按 XML 理论限位 `±45°` 对称扫频 `±25.8°`，未考虑真实 CAD 壳体约束（`head_pitch > +15°` 顶身体、`head_roll < -11° / > +15°` 撞颈肩、`arm_roll` 上抬撞头） | 引入 `STLInterferenceChecker` 扫描 234 对真实凹面 STL 净空，固化 23 关节安全范围与外展悬空中性态，验证 23 关节同时扫频最小净空 `7.50 mm`（`8194305`） | ✅ 已关闭 |
| **BUG-011** | 2026-12-17 | `sysid_free/web` | 首版只展示 S，D1 缺席，扫频入口藏在拟合后 | 将最小拟合路径用作完整计划 | 由 plan.jobs 和 bench.yaml 生成可切换矩阵，补上 D1 和 1000/500 Hz，三型号按 manifest 核对 | ✅ 已关闭 |
| **BUG-012** | 2026-12-17 | `sysid_free/hardware.py` | 长波形编码后可能沿用过期的初始位置 | 预检逐点量化耗时，首条使能前缺少再读取 | 再取新反馈，检查静止与位置，校验编号和寄存器。采集中止检查独立于网页绘图，未确认失能的记录拦截复核 | 🟡 已修复，待实机复测 |
| **BUG-013** | 2026-12-17 | USB2CAN 只读检查 | 早先 11/A1 无应答 | 当时仅 TX，历史原因未知 | 电机上电后 CLI 和网页多次完整读回 11/A1，另两颗也读通 | ✅ 已关闭 |
| **BUG-016** | 2026-12-17 | sysid_free 只读检查 | 收到有效状态却统一要求清故障 | 将非零高四位都当故障并丢弃快照，编号可能占据状态位 | 读数与运动检查分开，网页分别显示通信、状态和 TIMEOUT。三颗实机可读，状态解释留待独立核实 | ✅ 误提示已关闭 |
| **BUG-017** | 2026-12-17 | `sysid_free/{experiment,hardware,workbench}.py` | 实机 `0x11/0x12/0x33` 全部无法监测与标定：`err=1/3` 与出厂 `TIMEOUT=0` 彻底锁死流程；且 `0xFC` 握手 3 ms / 1000 Hz 3 ms 抖动阈值在普通 USB2CAN 上极易误中止 | ① 达妙固件反馈 `D[0]=(state<<4)\|SlaveID` 未对 ID 掩码，导致 `0x11/12` 失能高四位恒为 `0x1`、`0x33` 恒为 `0x3`（仅真实故障置 `err>=0x8`），原代码硬判 `err==0/1` 必然拦截；② 出厂 `TIMEOUT=0` 被硬锁死且网页默认只读无解锁入口；③ 普通 USB2CAN 实测延迟 max 3.93 ms，默认 1000 Hz + 3 ms 超时必然误杀 | ① 新增 `status_info / is_valid_err` 精确区分 ID 高四位叠加与真实故障（`>=0x8`），`0xFC/0xFD` 按新收帧+合法状态确认；② `TIMEOUT=0` 改为显式勾选台架确认可继续，网页支持一键解锁/锁定与 `--readonly`；③ 实机默认改 500 Hz，握手 150 ms / 断联保护 25 ms / 质检区分 P99 与偶发抖动；30/30 单测通过 | 🟡 已修复，待实机复测 |
| **BUG-018** | 2026-12-17 | 工作台连接与大屏 | 选完串口缺少明确入口，宽屏内容挤在中间 | 操作放在页底，宽度上限 1184 px | 串口旁增加连接按钮与状态，工作台和报告按屏宽布局，按截图视口验证连接与检查页 | ✅ 已关闭 |
| **BUG-019** | 2026-12-17 | `sysid_free/web/*` & `workbench.py` | 标定操作过于繁琐：每次需手填 10 项表单+6 勾选、每条手打 `RUN XX G K`、切标签页或点停止即清空会话踢回第 2 步 | 安全表单无自动回填/记忆、未区分安全确认失能与失能失败、缺少路线导航与快捷工具 | 自动按寄存器解码回填固件/硬件/TIMEOUT 并本地记忆操作员与电压、精简为 3 项确认、新增一键扫描在线电机/`0xFD` 失能/`0xFB` 清故障、快速 4 条/标准 9 条标定路线条、免手打确认与后续免弹窗选项、安全停机保留会话、移除切标签误中止、结果页一键复制 YAML | ✅ 已关闭 |
| **BUG-020** | 2026-12-17 | `sysid_free/Damiao_SysID_kit/bench.yaml` | 实机 `0x11 DM4310P` 使能成功且 481.4 Hz / 100% 收帧，但电机几乎不转（`q=0.000 rad`, `tau=±0.027 N·m`） | 旧 `bench.yaml` 给 DM4310P/DM4310 设了 `S: kp=1.0, amp=0.02 rad`（最大力矩 `0.02 N·m`），远低于 10:1 行星减速静摩擦（~0.15–0.25 N·m），且力矩限幅仅 `0.15/0.60 N·m` | 调整 `bench.yaml` 激励增益、幅值与限幅（DM4310/P：`S` `kp=6, amp=0.20 rad`，`B/P1/V` `kp=8~15, amp=0.35~0.40 rad`；DM3507：`S` `kp=2.5, amp=0.20 rad`，`B/P1/V` `kp=3~5.5, amp=0.30~0.35 rad`），重建 `manifest.csv`，前端新增 `摆幅/Kp/Kd` 实时调节与未转动告警 | 🟡 已修复，待实机复测 |
| **BUG-021** | 2026-12-18 | `USB2CANFD_D` 固件 / `01-motors/dmcan_fd/` | 装好 udev 后 `dmcan_device_open` 成功，但 `enable_channel(ch0)` 报 `tx credit sync failed`、`initial tx credit is 0`、`DMCAN_ERR_IO(5)` | `transport_check` 实测新到货 `USB2CANFD_D` 出厂刷的是老版 **V1 固件（`app v1.0.0.3`）**，而 `libdmcan v2.1.0` 仅兼容 **V2.0.0+** 固件 | 用户已将模块刷至 V2 固件，实测 3 电机 `1550.6 Hz / max 0.75 ms` 全通；`dmcan_bus.py` 保留 V1 早期检测提示防错用 | ✅ 已关闭 |
| **BUG-022** | 2026-12-18 | `configs/robot_topology.yaml` | 旧版 `soft_limit_rad` 与 V038 XML/STL 实际安全范围不符（如 `right_knee` 镜像符号反、`hip_roll` `±0.8 rad` 远超 `±0.26 rad`、`arm_roll` 未防撞头），且 3 颗舵机仍为占位名 `servo_joint_1..3` | 建仓初期沿用粗略对称占位值，尚未与 V038 重新对齐后的 MJCF 和 STL 净空扫描结果同步 | 全面对齐 `pikachu_v038_train.xml` 与 `mjlab/sysid/safety.py`：补全 23 关节 `mjcf_name`、真实舵机名 `head_yaw/tail_pitch/tail_yaw`、`BIPED_JOINT_POS` 默认角与 STL 安全软限位，同步通过 Stage 01+02 全部 14 项离线测试 | ✅ 已关闭 |
| **BUG-014** | 2026-12-17 | 辨识台启动 | 重复启动报 Errno 98 | 8765 已有工作台监听 | 捕获端口占用，检查本机 /health 并提示地址和当前权限，其他程序占用则提示换端口。实测重复只读启动正常退出 | ✅ 已关闭 |
| **BUG-015** | 2026-12-17 | 空载辨识报告 | 延迟与扫频只能看静态图片，模型误差缺失 | 原模板未嵌入对应数据 | 内嵌延迟、扫频和残差，统一联动图，保留 PNG 导出。在模拟 B/P1/V 与 B/L 上验证 | ✅ 已关闭 |

---

## 五、接手即做（Next Actions）

- **新增：先验证空载流程**：按 [`sysid_free/README.md`](../01-motors/sysid_free/README.md) 打开合成报告，再现场手动执行只读检查与 `0x12` 的 S/probe。运动前完成独立保护和非零看门狗断线实测；采集器仅只读核对寄存器。通过后逐档 probe，再采 B/P1/D1/V，实测结果回填本文与 Bench Log。

1. **【先核实 BUG-017，运动项目暂缓】3 电机（`0x11` + `0x12` + 新接 `0x33 DM3507`）渐进联调**（同时验证 `BUG-005` 实机闭环）：
   ```bash
   # Step 1 只读核对 3 颗电机（重点确认 0x33 的 PMAX=12.566/VMAX=50/TMAX=5）
   python3 01-motors/test/test_01_read_status.py --motor all
   # Step 2 单测新接 3507 正弦跟踪（自动柔和增益 kp=4.0, kd=0.3）
   python3 01-motors/test/test_03_mit_sine.py --motor 33 --amp 0.3 --freq 0.5
   # Step 3 三颗电机同步 MIT 正弦跟踪 & 3 电机帧率压测
   python3 01-motors/test/test_03_mit_sine.py --motor all --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
   python3 01-motors/test/test_04_rate_benchmark.py --motor all --mit-zero --cycles 500
   ```
2. **【明日新双路 CAN 模块到货】**：
   - 插上电脑后运行 `lsusb`、`ls -la /dev/ttyACM* /dev/ttyUSB*`（若为达妙 CANFD 再跑 `dev_info --backend dmcan`）；
   - 确认接口类型后更新 `configs/robot_topology.yaml`、`05-real-deploy/launch/99-pikachu-usb.rules` 与驱动层，并跑单路 5 颗 / 双路 10 颗压测记录到 `01-motors/bench_id/bench_log.md`。
3. **【随时可同步】补全 3 颗德晟舵机信息 & 导出上游初版策略**：
   - 将 `mjlab_pikachu` 中 3 颗舵机的真实关节名、ID、角度范围填入 `configs/robot_topology.yaml`；
   - 从 `pikachu_playground/mjlab_pikachu` 导出初版 `policy.onnx`、`policy_meta.yaml`、`scene.xml` 至 `03-model-bridge/imported/v0.1_baseline/`，并行推进 Stage 03~04 离线 ONNX 验证。
4. **【Git 同步】**：将本地已验证提交推送至云端 `git push origin main`。

---

## 六、Git 提交基线快照

- `8f84da8` (`origin/main`) — `chore(repo): initialize pikachu 23-dof sim2real structure, configs and SOP docs`
- `356c9cc` — `chore(hardware): align configs, udev rules and diagrams to classic USB2CAN + DSPower + HI13`
- `330c1c3` — `fix(01-motors): vendor fixed dm_control_python driver and add multi-motor MIT tests`
- 当前本地另有新增日志与交接文档（`bench_log.md`、`HANDOVER.md`、`AGENTS.md`）待一并提交。

---

## 七、迭代变更日志（按时间倒序追加）

### `2026-12-18`
- **新增整机 20 电机 4 通道失能/在线扫描脚本并校准双适配器序列号与 udev 映射**：
  - 按整机实际接线同步更新 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)（逐关节写入 `channel: 0/1`）、[`05-real-deploy/launch/99-pikachu-usb.rules`](../05-real-deploy/launch/99-pikachu-usb.rules)、[`01-motors/test/_common.py`](../01-motors/test/_common.py)、[`02-real2sim-pace/common/{config,hardware_io}.py`](../02-real2sim-pace/common/hardware_io.py) 与操作手册：`can_lower = B0CA927B448C54187977A7A4D8AA1E98`（`ch0` 左腿 / `ch1` 右腿），`can_upper = 987313FA003F94271B301410CE4E9CE7`（`ch0` 左臂 / `ch1` 右臂+头）。
  - 新增 [`01-motors/test/test_00_scan_robot.py`](../01-motors/test/test_00_scan_robot.py) 并在 [`01-motors/test/README.md`](../01-motors/test/README.md) 补充 Step 0 整机在线检测说明：全程绝不使能，支持 `0xFD` 失能+`0xCC` 探测、`--readonly` 纯只读、`--check-regs` 量程核对、`--watch` 手掰查线、自动 udev 序列号校验及未登记 CAN ID 异常帧捕获。
  - 实测两台 `USB2CANFD_D` 均已升级 V2 固件且 4 通道一次性全部打开成功，同时捕获系统 `/etc/udev/rules.d/99-pikachu-usb.rules` 仍为旧对调映射待用户 `sudo cp` 刷新；14/14 离线测试全绿。
- **完整落盘 Stage 02 `02-real2sim-pace/` 工程、6 张高清示意图与现场安全操作手册（关闭 `BUG-022`）**：
  - 参考 `reference/pace-sim2real-mjlab` 与 `mjlab_pikachu/src/mjlab/sysid`，完成 [`02-real2sim-pace/`](../02-real2sim-pace/README.md) 全部模块：`configs/{pace_v038.yaml,joint_calibration.yaml}`、`common/{config,kinematics_map,safety_guard,trajectory,hardware_io}.py`、`calibration/{verify_calibration,calibrate_zero_and_dir}.py`、`excitation/{run_excitation,resample_to_pace}.py`、`pace_fit/run_pace_fit.py`、`evaluation/evaluate_run.py`、`export_to_mjlab/export_identified.py`。
  - 经 MuJoCo V038 FK 逐关节实测校验全部 23 个关节旋转轴与正方向（特别厘清右腿镜像反号、`arm_roll` 零位为水平平举 T-pose、头部防撞禁区）；实现统一 Motor↔URDF 双向换算、单限位偏置零点与双限位自动解算方向+零偏、开机零点合理性自检、标定门禁（`verified=false` 硬拒绝使能）、L0→L5 六级渐进安全测试与 8 重实时护栏（触发即 `3×0xFD` 急停）。
  - 同步更新 `configs/robot_topology.yaml` 的 23 关节 `mjcf_name`、真实舵机名（`head_yaw/tail_pitch/tail_yaw`）及 V038 STL 安全软限位（`BUG-022`），并在 `.gitignore` 忽略 `02-real2sim-pace/{datasets,pace_fit}/runs/`。
  - 新增 `02-real2sim-pace/scripts/generate_pace_diagrams.py`（结合 MuJoCo EGL 3D 渲染与 2x 超采样 PIL 矢量标注）生成 6 张高清示意图，编写详尽中文操作手册 [`02-real2sim-pace/docs/OPERATION_MANUAL.md`](../02-real2sim-pace/docs/OPERATION_MANUAL.md)。
  - 全链路离线测试（`test_pace_pipeline.py` 8 项 + `test_offline_dmcan_fd.py` 6 项 + L0 CLI 冒烟，含上游 `mjlab.sysid` 校验 `chirp_data.pt`）**14/14 全部通过**。
- **双路 `USB2CANFD_D` V2 固件实机首测通过（关闭 `BUG-021`）**：刷入 V2 固件后，单通道 `ch0` 挂载 3 颗异构电机（`0x11 DM4310P` + `0x12 DM4310` + `0x33 DM3507`）实测 `test_04_rate_benchmark.py` 达到发帧 `1550.6 Hz`、`mean=0.61 ms`、`P99=0.71 ms`、`max=0.75 ms`、有效回包 `1372 Hz`（跑满经典 CAN 1 Mbps 物理线速上限），已记录至 [`bench_log.md`](../01-motors/bench_id/bench_log.md)。
- **适配 2 台双路 `USB2CANFD_D` udev 与序列号映射**：实测两个物理口已插满两台 `USB2CANFD_D`（`1-2.1.4` `SN=987313FA003F94271B301410CE4E9CE7` → `can_lower`；`1-2.1.3` `SN=B0CA927B448C54187977A7A4D8AA1E98` → `can_upper`），按序列号更新 [`05-real-deploy/launch/99-pikachu-usb.rules`](../05-real-deploy/launch/99-pikachu-usb.rules) 与 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)（换口不漂移）；实测两台均需升级 V2 固件（`BUG-021`）。
- **定位新购 `USB2CANFD_D` 实机 `enable_channel` 失败根因（`BUG-021`）**：通过官方 `transport_check` 确认 USB 权限已就绪且能正常打开设备（`SN=B0CA927B448C54187977A7A4D8AA1E98`），但模块出厂固件为老版 **V1（`app v1.0.0.3`）**，与 `libdmcan v2.1.0`（要求 V2.0.0+ 固件）协议不兼容导致 `tx credit sync failed`；已在 `dmcan_bus.py` 增加早期 V1 固件检测与明确中文提示，待用户用达妙上位机升级至 V2 固件后复测。
- **双路 `USB2CANFD_D` (`34b7:6632`) 全面重构（`dmcan_fd/` + `01-motors/test/` + `01-motors/sysid_free/`）**：
  - 确认新到货模块为达妙双路 `USB2CANFD_D`（`34b7:6632`，`libdmcan.so v2.1.0`）；同步更新 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml)（`can_lower -> ch0`, `can_upper -> ch1`）与 [`05-real-deploy/launch/99-pikachu-usb.rules`](../05-real-deploy/launch/99-pikachu-usb.rules)（加入 `34b7:6632 / 6877` 免 sudo 权限规则）。
  - 新增共享纯 Python 驱动 [`01-motors/dmcan_fd/dmcan_bus.py`](../01-motors/dmcan_fd/dmcan_bus.py)（ctypes 绑定 `libdmcan.so`），支持单/双通道同开、硬件微秒时间戳、低延迟档位、`dmcan_device_send_can_batch` 批量发送与自动跳过重复波特率重载等待。
  - 重构 [`01-motors/test/`](../01-motors/test/README.md) 全部 4 个测试脚本与 `_common.py`：默认走双路 `USB2CANFD_D`，从 SSOT 加载全机 20 颗电机与默认通道（支持 `--channel auto/0/1`、`--motor all/legs/upper/full`、`--canfd` 与 `--backend serial` 回退），表格新增 `CH` 列并新增 `--list-devices` 设备与权限探测。
  - 重构 [`01-motors/sysid_free/`](../01-motors/sysid_free/README.md)（`hardware.py`、`workbench.py`、`run.py`、`web/app.js`）：支持 `dmcan://0/ch0` / `dmcan://0/ch1` 双通道枚举、扫描、只读检查、监测与采集（原始 JSONL 附带硬件 `hw_timestamp_us`），保留老串口兼容。
  - 新增 `01-motors/test/test_offline_dmcan_fd.py` 与 `sysid_free` 双通道端到端离线测试，总计 **33/33 项单元测试全部通过**。

### `2026-12-17`
- **修复实机激励过小不转（`BUG-020`）并校准 2.5K/1080p UI 尺寸**：查验 `0x11 DM4310P` 首次实机采集录包（481.4 Hz、100% 零丢包、使能/失能全通），定位电机不动根因为旧 `bench.yaml` 的 `kp=1.0, amp=0.02 rad` 仅产生 `0.027 N·m`，无法克服 10:1 减速静摩擦；同步调升三型号 `bench.yaml` 增益/摆幅/限幅（`±11.5°~±23°`）、更新 `manifest.csv`、前端加入 `摆幅/Kp/Kd` 快捷微调和低位移告警，并将单页 UI 调整至适中桌面比例（`14.5–15.5px`、`410–445px` 侧栏、高大图表区）。
- **空载辨识台重构为紧凑单页开发者工作台 (`01-motors/sysid_free` API v2)**：按用户反馈彻底取消 5 步繁琐向导、表单/勾选/解锁弹窗与大屏字体放大畸变（`13px` 紧凑桌面布局、`48px` 顶栏、左 348px 控制栏 + 右侧实时曲线与遥测条）。默认启动直接可测（无需 `--allow-motion`，仅保留真实硬件故障 `>=0x8` 保护、物理幅值/温度限幅与 `Esc` 急停 3×0xFD）；默认「快速 4 条」+ 500 Hz，一键点选波形直接采集，支持「质检通过自动采纳」连采；新增 `api_rev=2` 检测防止误连未重启的旧版 `web.py` 进程。29/29 单测 + API v2 冒烟测试全部通过。
- **空载辨识 Web 服务端修复与人性化重构 (`01-motors/sysid_free`)**：根治实机无法标定的 4 类阻塞（`BUG-017`、`BUG-019`）：① 兼容达妙固件 `D[0]=(state<<4)|SlaveID` 高四位叠加（`0x11/12` 为 `0x1`、`0x33` 为 `0x3`，仅 `>=0x8` 判真实故障），使能/失能握手与运行保护全线打通；② 支持出厂 `TIMEOUT=0` 显式勾选台架确认继续，网页第 2 步支持一键解锁/锁定运动（`--readonly` 可禁解锁）；③ 默认采样率改为普通 USB2CAN 最稳的 `500 Hz`，放宽 `0xFC` 握手至 `150 ms`、断联保护 `25 ms`、质检区分 P99 与偶发抖动；④ 全面优化交互：自动选中 USB2CAN、新增只读「扫描在线电机」、实时 30s 手掰监测、快捷「发送失能 (0xFD)」/「清除故障 (0xFB)」、自动按寄存器回填表单并本地记忆、支持「快速标定 4 条 / 标准首轮 9 条」进度路线条、免手打口令确认、安全停止保留会话、结果页一键复制 YAML。30/30 单元测试与 HTTP API 冒烟测试全部通过（无物理电机使能）。
- **实机连接与大屏诊断** · 三颗均已收到只读反馈，TIMEOUT 均为 0。原提示误把所有非零状态都归为故障，现可查看单次读数，保留监测与运动拦截。新增串口旁「连接电机」和待连接反馈。浏览器按截图可用宽度验证 11/A1，4 项定向测试通过。未执行运动及寄存器写入。
- **空载辨识加速与报告** · RTX 4060 并行计算单轴残差，CPU 调参与 MuJoCo 复核。500 Hz 模拟 B/P1/V 完整 0–12 ms 搜索找回 3 ms，含报告 729.10 s → 15.01 s。工作台增加模拟直达、进度和剩余时间，处理 8765 重复启动。报告支持曲线联动、拖选、图例、候选比较、扫频和误差表。额外 B/L 合成扫频 13 个窗口，6 项定向测试通过，无实机使能。
- **空载辨识网页** · 新增本机五步工作台、只读监测和单次手动确认，红色急停与 Esc 共用停止请求。首轮含 D1，完整矩阵可直接预览。README 改成上手指南，原详细说明移到 CLI.md。12 项网页与 5 项采集器定向检查通过，1000 Hz 首轮模拟 9 条通过，500 Hz 缩小延迟网格完成拟合导出。未执行真机运动，11/A1 回包与现场安全保护待核实。
- **对齐头部防干涉软限位（兼容旧模型）**：核查 `mjlab_pikachu` 全量 V038 动作库确认四足爬行需 `head_pitch` 抬头至 `-42.75°~-45°`（且真实 STL 实测 `-45°` 有 `15.7 mm` 净空），决定保持上游训练 XML 不动，改为在 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml) 与 [`configs/deploy/deploy_safety.yaml`](../configs/deploy/deploy_safety.yaml) 的部署钳位层对齐锁定 `head_pitch: [-0.7854, 0.1745]`（`[-45°, +10°]`）与 `head_roll: [-0.1745, 0.2094]`（`[-10°, +12°]`）。
- **V038 3D 运动范围残影与全身随机运动干涉专题报告**：新增 `mjlab_pikachu/src/mjlab/sysid/render_rom.py`（MuJoCo EGL 离屏渲染 + 浅色半透明残影合成 + OpenGL 相机矩阵精确 3D 碰撞点投影）；完成 2,400 组蒙特卡洛全身随机姿态真实 STL 扫描（XML 满限位碰撞率 `82.7%` → 1D 安全框 `9.5%` → 推荐 Chirp 扫频框 **`0.0%`，最小净空 `7.11 mm`**），生成 4 张高清 3D 残影/热点图并归档完整原理解析文档至 [`docs/v038_rom_and_interference.md`](v038_rom_and_interference.md)。
- **整理 `mjlab.sysid` 模块 + 解决头部自干涉 + 归档全景可视化报告**：将 `mjlab_pikachu` 中的 `src/mjlab/pace/` 整理迁移至 `src/mjlab/sysid/`（提交 `8194305` @ `exp/pikachu-v038-pace-e01-fixed-base-20261217`）；新增 `STLInterferenceChecker` 对 234 对真实凹面 STL 网格做 1D/2D 净空扫描，彻底定位并修复 `BUG-010`（`head_pitch` 限 `[-35°,+10°]`、`head_roll` 限 `[-10°,+12°]`、双臂下摆 `±30°`、双腿微外展 `±5°`），实测全机 23 关节同时扫频最小净空 **`7.50 mm`**（`pytest` 6/6 全通过）；在 `src/mjlab/sysid/report/` 归档完整中文可视化报告、7 张高清图表与 23 关节安全参数/力矩/速度总表。
- **单电机空载辨识流程**：新增 `sysid_free/{run.py,experiment.py,hardware.py,report.py}`、现场安全记录模板与完整中文运行文档；以现有候选波形/CPU MuJoCo 拟合器为基础，实现单次手动使能、主机真实 TX/RX 分时记录、协议量化反解、逐帧保护、异常失能及确认、原始记录与人工批准副本分离、三先验对照和独立 V 验证、HTML/PNG/CSV 与有效扫频窗口分析。10 项定向离线检查及三型号参考合成恢复通过；浏览器已验证图表放大和鼠标读数。完整含噪 B/P1/V 合成闭环找回 3 ms 延迟，V RMSE `1.03175e-5 rad`；修复 CSV 字段并集导出（`BUG-009`）。实机实验尚待现场执行。
- **Pikachu V038 固定基座 PACE 仿真闭环验证**：参考 `reference/pace-sim2real-mjlab`，在 `mjlab_pikachu` 独立分支 `exp/pikachu-v038-pace-e01-fixed-base-20261217` 新增零额外依赖的 `src/mjlab/pace/` 模块（支持 `legs_10 / arms_head_10 / servos_3 / all_23` 与 `torque / command` 双延迟模式）及 `tests/test_pace_v038.py`；解决 V038 固定基座 STL 虚假接触导致的 `nefc overflow`（`BUG-007`）；在 RTX 4060 上跑通 128 并行环境 `legs_10` 合成参数恢复与跨增益验证（`RMSE = 0.00454 rad`），并在本仓 `.gitignore` 忽略 `reference/` 保持仓库轻量化。
- **终端表格格式化与累计参数文档规范**：重构 `01-motors/test/` 全部 4 个脚本的终端输出为「一电机一行、按参数类别分栏且中英文等宽对齐」的表格（`_common.py` 新增 `render_table` / `MotorEntry`）；在 `01-motors/README.md` 与 `01-motors/test/README.md` 中改为**累计保留全部已接入电机（`11`/`12`/`33`）的详细测试参数与单测/联测命令**（新增电机只追加不删旧项）。
- **3 电机异构测试扩展**：将新接入的 `0x33/0xC3 (left_arm_yaw, DM3507, 12.566/50/5)` 加入 `01-motors/test/` 全部 4 个测试脚本（默认 `--motor all` 支持三颗联测，保留 `--motor 11/12/33/both`），为小惯量 `DM3507` 增加自动柔和默认增益保护，并通过 3 电机异构模拟串口回归测试。
- **架构与仓管**：搭建 `pikachu_sim2real` 5 阶段目录骨架、`configs/` 23-DoF 单一真源配置、4 张定制高清架构配图、`.gitignore` 轻量化外链策略（待提交体积从 1.35 GB 降至 ~5 MB）及 [`docs/git_workflow.md`](git_workflow.md) 分支规范。
- **硬件对齐与审查**：审查上一代 `pikachu_deploy`，确认真实硬件为 **23-DoF（20 达妙电机 + 3 德晟 DSPower 舵机 + HiPNUC HI13 IMU，无外置减速比）**，迁移 `udev` 规则模板；发现 `dm-motor-sdk` 不兼容普通 USB2CAN。
- **驱动修复与实机首测**：收编 `01-motors/dm_control_python` 并修复 `BUG-001 ~ BUG-005`；完成 `0x12/0xA2` 单颗 MIT 正弦跟踪（`99.0 Hz`, `RMSE=0.0238 rad`）与 2 颗电机 `1202 Hz / 100%` 零丢包通信压测；因厂家确认普通单路模块无法带 10 颗电机，已采购双路 CAN 模块待次日实测。
- **交接机制**：建立本文档与根目录 [`AGENTS.md`](../AGENTS.md) 常驻规则，确保后续所有 Agent 持续追踪进度、测试数据与 Bug 台账。
