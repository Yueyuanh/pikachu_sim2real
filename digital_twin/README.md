# Pikachu V038 数字孪生

## Stage 05 部署演练

用 `python3 digital_twin/launch.py --mode deploy --port 8082` 启动独立仿真。另开终端运行 `python3 05-real-deploy/launch_web.py`，在 [工作台](http://127.0.0.1:8090) 点「连接 3D 孪生」。此模式关闭硬件连接，使用本机 8083 桥接。要看外部实时镜像，先断开孪生仿真目标，再从工作台勾选同步。详见[操作手册](../05-real-deploy/README.md)。

## 1. 统一启动

在仓库根目录执行以下命令，打开数字孪生。默认检测 `/dev/ds_ttl`。找到串口时自动连接舵机并进入同步镜像，未找到时进入悬空仿真。只想跑仿真时加 `--mode in_air`。

```bash
python3 digital_twin/launch.py
```

浏览器打开 **[http://127.0.0.1:8082](http://127.0.0.1:8082)**。端口被占用时，以终端打印的地址为准。启动器会自动选择配置中的 mjlab Python 环境。

**整机同步**（20 颗达妙电机、3 颗德晟舵机和 IMU，启动时只读）

```bash
python3 digital_twin/launch.py --mode sync_mirror --hw --servos --imu
```

本机默认开放控制面板，启动不会使能电机或发送运动指令。`--hw` 连接达妙 CAN，`--servos` 连接舵机串口，`--imu` 连接姿态传感器。未接 IMU 时请省略 `--imu`。使用非本机监听地址时，舵机面板仅监看。

**按任务查阅**　[运行模式](#2-运行模式) · [界面与曲线](#3-界面与曲线) · [硬件联调与标定](#4-硬件联调与标定) · [PD 调试与整机姿态](#5-pd-调试与整机姿态) · [PACE 与回放](#6-pace-与回放) · [配置与开发](#7-配置与开发)

## 2. 运行模式

右侧「运行模式与姿态总控」可以切换模式。也可以在统一启动命令后加 `--mode` 指定初始模式。

| 模式 | 用途 |
|---|---|
| `in_air` | 固定机身，预览 23 关节姿态、步进和扫频轨迹 |
| `on_ground` | 查看脚底贴地的站立姿态。默认使用运动学定位 |
| `sync_mirror` | 将已连接硬件的实时反馈映射到 3D 模型 |
| `sim_pd_tune` | 在 MuJoCo 中测试阶跃、正弦跟踪和外力扰动 |
| `real_pd_tune` | 在吊装条件下调试达妙电机的实机 PD 参数 |
| `replay` | 回放已保存的采集数据 |

没有硬件时，可模拟达妙电机和 IMU，体验同步界面。

```bash
python3 digital_twin/launch.py --mode sync_mirror --mock-hw --mock-imu
```

可用 `--port` 更改网页端口，用 `--imu-port` 指定已确认的 IMU 串口。查看全部参数用 `python3 digital_twin/launch.py --help`。

## 3. 界面与曲线

| 位置 | 可以查看或操作的内容 |
|---|---|
| 左上状态栏 | 当前模式、帧率、IMU 姿态、整机及各部位在线数和安全告警 |
| 左侧「23 关节实时状态」 | 按左腿、右腿、左臂、右臂、头部、尾部筛选。头部 3 轴、尾部 2 轴都可勾选 |
| 中央 3D 视图 | 观察关节方向、模型姿态和干涉。按 **Z** 隐藏或显示界面 |
| 右侧控制栏 | 急停、硬件连接、运行模式、姿态、关节调试与标定 |
| 底部实时曲线 | 点击左下角展开，叠加所选关节的角度、速度、温度和 IMU 数据。舵机未标定时用 ≈ 标记相对角度，悬停可看原始计数，无力矩反馈的关节显示「—」 |
| 右侧「达妙电机 · PD 控制」与「德晟舵机 · TTL」 | 两个面板并列，分别用于 PD 调试和舵机标定、寄存器查看及控制 |

## 4. 硬件联调与标定

先看在线状态，再核对方向和零点。实机运动前请支撑好机构、清空运动路径，并准备现场断电。

### 达妙电机 · CAN

两台 `USB2CANFD_D` 提供 4 路 CAN。右侧「快捷联调与紧急急停」统一连接、同步和断开 CAN、舵机与 IMU。关节在线检测按身体部位汇总 CAN 扫描结果和舵机最近反馈。

- **检查反馈**　进入 `sync_mirror`，按肢体核对在线数量、角度和温度。原有「23 关节交互调试」滑块显示当前角度，达妙实机步进使用 ±5° 按钮。
- **设置零位**　在「电机一键设零」完成安全确认。关节位于模型零点时选择直接设零，位于已知偏置角时选择偏置设零并填写带符号角度。重启后设零功能重新锁定。
- **保存标定**　检查 [映射表](configs/real2twin_mapping.yaml) 和 [实机标定文件](../02-real2sim-pace/configs/joint_calibration.yaml)。可在界面热重载标定。

### HiPNUC IMU · 机身姿态

默认串口为 `/dev/usb_imu`。在界面核对 Roll、Pitch、Yaw，按实际安装方向调整三个轴的偏置，再执行「Yaw 归零」。同步模式可将 IMU 姿态映射到模型躯干。

### 德晟舵机 · 头部与尾部

原装板用 TTL 档，设备别名为 `/dev/ds_ttl`。数字孪生运行环境需安装 `pyserial`。串口由单独线程独占，启动前先关闭占用它的扫描脚本。改 ID 请先断开面板，再使用 [DSPower 工具](../01-motors/dspower/README.md)。

```bash
# 显式指定舵机同步。整机同步见顶部命令
python3 digital_twin/launch.py --mode sync_mirror --servos
```

打开终端显示的本地地址，展开右侧 **德晟舵机 · TTL**。启动后才插上设备时，点击「连接舵机」即可从悬空仿真进入同步镜像。也可以通过顶部「连接整机」一起连接。

| ID | 关节 | MJCF |
|---|---|---|
| 1 | 头部左右转 | head_yaw_joint |
| 2 | 尾巴上下摆 | tail_pitch_joint |
| 3 | 尾巴左右摆 | tail_yaw_joint |

- **回传** 使用 v4.01 轮询，每轮读取位置、目标、速度、电流、电压、温度和扭矩开关，并轮读其余字段。完整表显示 28 项可读寄存器和原始字节。实测刷新率与距上次回传的时间见每颗舵机的面板。电压沿用旧驱动除以 10 的估算。速度寄存器显示协议原值，模型的带符号角速度由位置差分得到。
- **曲线** 可选位置与目标、速度、电流、电压、温度、堵转保护。时间轴以最新样本为 0 秒。冻结只暂停图表，后台仍收反馈。
- **堵转** 直接使用应答状态位 `0x10`，保护时间来自 `0x06`。同时识别过流、过温、过压、欠压。告警保留最近 12 条记录。在线后失联、保护触发或达到设备温度阈值会锁住该关节的控制，并对软件已接管的关节尝试关闭扭矩。先排除故障，反馈正常后点击「确认告警已排除」。不要人为卡住舵机做测试。通信中断时软件无法保证失能，请在现场支撑机构并准备物理断电。
- **3D 镜像** 未标定时，模型以进入同步镜像后的首个位置为参考，按拓扑方向和每圈 4096 计数估算相对角度，显示范围限定在关节软限位内。临时参考不会写入标定或用于控制。断线重连后重新取参考。完成零点或偏置标定后，模型按标定角度跟随。悬空模式可用滑块预览仿真。

#### 舵机标定与手动控制

使用顶部统一命令启动即可，控制面板默认在本机开放。发送实机目标前先完成标定。先核实每颗实物的 ID 唯一、关节对应正确。支撑好头尾机构，确认活动范围内无障碍。每项写操作都要重新勾选该关节的单次确认。

1. 在对应关节下关闭扭矩，等回传显示「扭矩关」。展开「关节标定」，任选一种方式，**只采一次**。
   - **0 点标定**　把关节摆到模型 0°，角度框自动锁定为 0°。
   - **偏置标定**　把关节摆到已知姿态，填入当前带符号的模型角度。例如当前为 −30°，就填 `-30`。
2. 保持关节静止，点「采集当前位置并保存」。立即按当前读数和填写角度更新镜像，保存到 `digital_twin/configs/dspower_calibration.yaml`。不修改舵机 EEPROM 或达妙标定。更换舵机或重装舵盘后重新标定。
3. 方向来自 [机器人拓扑](../configs/robot_topology.yaml)，比例使用 [执行器配置](../configs/actuators/nominal_actuators.yaml) 的标称值 4096 计数/圈。单次采样只确定零点。保持扭矩关闭，缓慢移动核对方向和角度比例，有偏差时请勿使能。检查全部机构的实际位置，离线关节的位置无法由模型确认。准备好后点「当前位置开启扭矩」并看回传。
4. 滑到目标角度，再点「发送当前滑块目标」。也可勾选对应舵机的单次安全确认后，在「23 关节交互调试」的头部或尾部使用 ±5° 步进。每次发送一条 1 秒位置指令，单次跨度受配置的整机慢速上限约束（当前 8°）。检查拓扑软限位、舵机自身限位及模型路径干涉。实机 PD、PACE、暂停和急停期间拦截发送。
5. 结束时支撑机构，关闭扭矩并核对回传。退出程序、断开舵机、切换模式或急停时只向本次接管的舵机尝试发失能。单纯监看不会改动原有扭矩状态。

## 5. PD 调试与整机姿态

### 单关节调试

1. 在 `sim_pd_tune` 中选择关节，观察阶跃或正弦跟踪曲线。虚线表示目标，实线表示反馈。可用鼠标拖动肢体或施加脉冲扰动。
2. 将通过验证的范围记录到 [PD 调试档案](configs/pd_tuning_profile.yaml)。
3. 完成现场吊装安全确认后进入 `real_pd_tune`。控制器保持串联上游关节的位置，按电机型号限制增益，并检查堵转、限位、速度、温度、通信和模型干涉。

### 整机慢速归零与直立姿态

当 PD 档案的 `real_tuned` 达到 20/20 时，解锁「整机归 0 位 / 整机直立姿态」。在 PD 模式下，右侧整机按钮与顶部标准姿态的对应按钮统一走慢速流程，控制范围为 20 颗达妙电机；三颗串口舵机使用独立的「德晟舵机 · TTL」面板，整机 PD 姿态按钮不会向它们写位置。

- 从本次实测角度出发，五次平滑曲线缓慢起步、缓慢收尾；实机先用 1.5 s 柔和接入当前角度，再进行至少 6 s 的姿态过渡。目标速度上限 8°/s，跨度大时自动延长；参数在 `twin_config.yaml` 的 `pd_tuning` 中可继续调慢。
- 实机按钮沿用吊装安全确认，要求 20 电机在线，并按当前限位设置检查起点及约 1° 间隔的 FK 路径点；不安全时拒绝启动。进入后实时保护继续生效，到位后 20 电机保持姿态。此处直立姿态用于吊装调试，落地平衡仍等待 Stage 04 策略验收。
- 暂停时停止推进轨迹；恢复或主循环短暂停顿后按小步继续。急停、失能、切模式或回到单关节调参均结束整机轨迹，解除警报后由操作员重新启动。
- 整机姿态使用独立的临时目标，逐关节已调好的增益、中心角、幅值和保持目标档案均保留。更新程序后需现场安全退出并重启调试台，实体动作由操作员启动。
- 两个姿态按钮显示当前操作：首次点击「启动…」，当前姿态按钮变为红色「停止并失能…」，另一按钮显示「切换至…（保持使能）」。归零与直立之间切换只更新慢速轨迹，20 电机全程保持使能，切换起点沿用上一帧指令以保留支撑力矩；路径被拒绝时继续原姿态控制。
- 用户指定整机慢速姿态的肩部侧摆范围：左 `[-85°,27°]`、右 `[-27°,85°]`，写入 `configs/robot_topology.yaml` 的 `pd_pose_limit_rad`（已含余量）。该范围统一供整机起点/目标/路径/运行保护使用；PACE 扫频的原安全框保留。

## 6. PACE 与回放

### 采集与辨识

默认启动时，3D 界面使用 `8082`，PACE 接口桥使用 `8083`。外部 PACE 会话可接管仿真或硬件，界面随之切换。以下命令在孪生环境演练四肢采集和轨迹检查，默认不拟合。

```bash
python3 digital_twin/pace.py smoke --geometry
```

当前采集范围为四肢，头部和舵机保持独立。完整流程见 [孪生优先操作手册](../02-real2sim-pace/docs/TWIN_FIRST_WORKFLOW.md)。

### 数据回放

切换到 `replay`，在回放面板刷新列表，选择 `02-real2sim-pace/datasets/` 下的 `raw_hardware_log.npz` 或 `chirp_data.pt`，点击「载入并回放」。也可以在启动时用 `--mode replay --replay-file` 指定文件路径。

## 7. 配置与开发

### 配置文件与代码入口

| 文件 | 负责内容 |
|---|---|
| [launch.py](launch.py) · [twin_config.yaml](configs/twin_config.yaml) | 启动参数、端口、运行环境、IMU 偏置和安全阈值 |
| [robot_topology.yaml](../configs/robot_topology.yaml) · [nominal_actuators.yaml](../configs/actuators/nominal_actuators.yaml) | 关节、总线、硬件 ID、执行器型号和限位 |
| [state_bus.py](core/state_bus.py) | 23 关节顺序、状态快照、目标命令和运行模式 |
| [mjlab_backend.py](core/mjlab_backend.py) | V038 模型、MuJoCo 仿真、实机镜像、干涉检查和 PACE 参数加载 |
| [hardware_bridge.py](core/hardware_bridge.py) · [imu_driver.py](core/imu_driver.py) · [dspower.py](core/dspower.py) | CAN、IMU 与舵机的独立硬件接口 |
| [viser_app.py](ui/viser_app.py) · [servo_panel.py](ui/servo_panel.py) · [liquid_glass.js](ui/liquid_glass.js) | 3D 界面、舵机面板、状态栏和曲线 |
| [hanging_rig.py](ui/hanging_rig.py) · [移位机模型](assets/lifting_machine/) | 悬空吊装示意。吊绳和支撑杆仅用于显示，地面模式下隐藏 |
| [experiment_hooks.py](core/experiment_hooks.py) · [pace_rig.py](core/pace_rig.py) | 实验插件、回放和 PACE 采集接口 |
| [tests/](tests/) | 离线测试、姿态切换和舵机回归验证 |

### 接入自定义实验 / ONNX 策略示例

继承 `TwinExperiment`，在 `compute_command` 中按模型的 23 关节顺序返回目标角度。下面是接口示例，实际使用时将 `...` 替换为策略输出。

```python
from digital_twin.core.experiment_hooks import TwinExperiment
from digital_twin.core.state_bus import RobotCommand, RobotStateSnapshot

class MyOnnxPolicyExperiment(TwinExperiment):
    name = "my_onnx_policy"
    def compute_command(self, state: RobotStateSnapshot, dt: float) -> RobotCommand:
        # state.joint_pos (23,), state.joint_vel (23,), state.imu.quat_wxyz (4,), state.imu.gyro_rad_s (3,)
        q_des = ...
        return RobotCommand(q_des=q_des)
```

## PACE 采集与辨识

新增与实机 `BaseRigInterface` 同接口的 `core/pace_rig.py`，使用真实 V038 MuJoCo 动力学。运行 `python3 digital_twin/pace.py smoke --geometry` 演练四肢采集与轨迹检查，默认不拟合。完整流程见 [孪生优先操作手册](../02-real2sim-pace/docs/TWIN_FIRST_WORKFLOW.md)。头部两颗达妙已接入 PACE，舵机使用独立诊断与控制面板。
