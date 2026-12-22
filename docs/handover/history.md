# 历史接手清单与 Git 基线

[返回交接首页](../HANDOVER.md) · 原文留档。以下操作清单与版本均为当时状态。

## 五、接手即做（Next Actions）

### 2026-12-21 辨识后的执行顺序

1. **冻结四肢候选**。首版建议采用右臂 11:04:54、左臂 11:20:47、右腿 11:37:45、左腿 11:56:41。核对 18 个关节各一次。14:34:19 双臂 L4 50 轮已通过验收，作为备选。四份同包对照中 L3 角度 RMSE 均更小，L4 在双臂同时运动时的峰值更低。若改用 L4，应同时取消两个单臂结果。
2. **参数已正式导出**。14:50 工作台导出 YAML 与 JSON，覆盖四肢 18 关节。BUG-049 的误差摘要仍待修，mjlab 使用逐关节参数。两臂与两腿均拟合为 0 个额外指令帧，总线延迟另测。
3. **训练环境已接入**。新任务 `Mjlab-Velocity-Flat-Pikachu-V038-Biped-Pace-ShellOff` 和 `Mjlab-Velocity-Flat-Pikachu-V038-Crawl-Pace-ShellOff` 使用 18 个 PACE 关节参数。所有外置减速比为 1。头部和尾部末端实体载荷与几何移除，旧策略两个对应通道归零。控制增益继承 Pilot，头 pitch/roll 用标称，尾 pitch 位置环为近似。旧任务与旧 checkpoint 保留。
4. **短训与回放已完成**。各 96 环境 × 120 更新，run 为 `logs/rsl_rl/pikachu_v038/velocity-flat/{biped,crawl}-pace-shell-off/2-smoke/E01-R02-26-12-21`。初次双足中间和末轮均退化为收到行走指令后近似原地站立。奖励修正分支 `exp/pikachu-v038-pace-biped-walk-20261221` 的 model_60 通过一次站走停诊断，当时 model_90 的固定前进 RMSE 最低。随后从 model_60 续训 3000 次，13 份新权重未通过连续起步。用 model_60 作站走停基线，model_3060 和 model_3000 作固定跟踪对照。四足末轮前后向跟踪改善。正式 pilot、扰动与多 seed 检验待做。
5. **Stage 03 和 04**。先用已有策略搭桥。每版交付 ONNX、元数据与场景，补 `verify_contract.py`，用相同观测核对训练端与 ONNX 输出。实现共享 `policy_core` 和原生 MuJoCo 独立闭环，覆盖站立、变速、停车、抗扰。通过后才进入实机策略验收。
6. **硬件并行收尾及 Stage 05**。复查 BUG-036/043/045/048，核对 20 个达妙、3 个舵机及 IMU 的标定、同步时序和故障响应，更新部署模板与设备路径。实现运行循环、保护状态机和黑匣子。先零输出对照，再按现场人工确认的吊装、触地站立、低速行走逐级验收，异常回到回放排查。

### 历史接手基线（2026-12-18，Codex）

1. **当前优先：修复整机姿态切换失去支撑，按镜像肩部新范围现场复测**：用户反馈0位切站立下坠，已定位并移除切姿态先 _leave_whole_pose 的失能顺序（BUG-036）。两姿态间仅连续更新20电机目标，不失能、不重使能；候选路径失败继续原控制，当前姿态按钮再点才停止失能，另一按钮保持使能切换。用户明确确认右arm_roll [-27°,85°]、左[-85°,27°]，已作为整机姿态专用范围写入拓扑并联动运行保护；PACE安全框保留。7/7定向离线通过，尚未实机验收；现场先固定机器人支撑，再安全退出重启并人工验证。
2. **参数与正式辨识的边界**：pd_tuner.py 先建立默认值，再加载 pd_tuning_profile.yaml，当前为 Round-3 保守候选；当前落盘状态 real_tuned=20/20（用户确认）、locked_hold=0/20、sim_recorded=2/20（双脚踝）。头部未装脑袋，本轮 head_pitch/head_roll 所有参数保留原值。PACE 采集另读 pace_v038.yaml，正式拟合前须解决 BUG-034 并使仿真与实机使用同一实验增益/速度目标约定；约 60 Hz、0.5 Hz 调参 CSV 用于选参和对照，正式 Chirp 仍走至少 120 Hz 原始采样、200 Hz 输出的项目流程。
3. **校准闭环**：拓扑、型号与 MIT 量程从全局两份 SSOT 读取；digital_twin 的 hardware_bridge 还叠加 real2twin_mapping 的实测方向/零偏。目前该表 20 颗达妙电机 verified_zero 均为 false，实机 arm_pd_control 只硬检查 verified_direction，零位依靠 UI 人工确认；继续实机前核实现场零位与记录。进入 PACE 时还须落实 joint_calibration 的 verified 标记，避免将 UI 会话确认直接沿用至后续阶段。
4. **代码入口**：`launch.py` 启动并选择上游虚拟环境；`state_bus.py` 规定统一 23 关节顺序/单位；`mjlab_backend.py` 负责 MuJoCo 六模式和干涉预检；`pd_tuner.py` 负责逐关节参数、波形、录包和批次状态；`hardware_bridge.py` 负责 CAN 后台通信/实际 MIT 下发/保护；`viser_app.py` 串起 UI 与主循环。实机通信配置目标 100 Hz、UI 主循环目标 60 Hz、HUD 约 18 Hz，已有 CSV 为约 59.7 Hz；分别记录这些频率。实时干涉检查当前使用 FK 后六组身体参考点距离阈值，完整 STL 网格扫描另在上游 sysid 工具中。
5. **后续文档清理**：根 README 的普通 USB2CAN 拓扑、下方历史到货/排查步骤和部分只读模块注释仍停留在早期版本；当前接线查 configs 与本文第二节。on_ground 默认脚底贴地的运动学展示，动力学开关 enable_ground_physics 默认关闭。接手首轮仅更新交接与 Bench Log；本轮已按用户新要求更新四肢实机 PD 候选，其他控制链路保留。

<details>
<summary>历史排查步骤（保留溯源；当前任务顺序以上方接手基线为准，运动命令由现场人工执行）</summary>

- **新增：先验证空载流程**：按 [`sysid_free/README.md`](../../01-motors/sysid_free/README.md) 打开合成报告，再现场手动执行只读检查与 `0x12` 的 S/probe。运动前完成独立保护和非零看门狗断线实测；采集器仅只读核对寄存器。通过后逐档 probe，再采 B/P1/D1/V，实测结果回填本文与 Bench Log。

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

</details>

## 六、Git 提交基线快照

- 2026-12-21：PACE 首批迁移分支已快进合入 `main`，附 BUG-043 修复。撤销额外迁移工作目录，原验收日志 116 个文件保存在 `digital_twin/logs/pace-migration-20261219/`。网页、正式四肢回灌产物和当日交接记录在 `sysid/20261219-pace-digital-twin` 单独提交。

- 2026-12-19 02:34 最新同步审查：origin 使用 SSH，已成功 fetch --prune；当前 `sysid/20261219-pace-digital-twin` 与同名远端同步，迁移工作目录 `sysid/20261219-pace-migration` 也同步且干净。`main` 领先 origin/main 4 项、当前分支领先 origin/main 12 项，所有本地分支提交均已有远端分支保存；两个开发分支互有 5/4 项独有提交。主目录唯一未提交文件为 HANDOVER.md（认证排查及本轮审查记录）。原始录包/日志仍按忽略规则仅存本地；本轮未执行 commit/push/merge。

- 2026-12-19 00:17：已 fetch origin，main 本地领先远端 4 个既有功能提交；按用户授权建立 `sysid/20261219-pace-digital-twin`，分核心控制/界面验收/文档记录提交并推送。原始录包继续仅保留本地。

- 2026-12-18 接手时处于 `main`，本地 HEAD 为 `8f0f569`（左侧曲线多选与顶部急停栏）；上一提交 `bc0b8e7` 为数字孪生首版。未检查远端最新状态。
- Gemini 的 PD 工作台为未提交工作区改动；新增 `digital_twin/core/pd_tuner.py`、`digital_twin/configs/pd_tuning_profile.yaml` 仍未跟踪。`ai_pd.md` 接手初读时存在，23:20 收尾时已从工作区消失，本轮未删除或恢复该文件，保留先前读取的建议与实装参数差异说明。`digital_twin/logs/` 已忽略，原始 CSV 留在本地。本轮无 Git 提交、推送或分支切换。
- 以下为早期历史快照，保留提交溯源：

- `8f84da8` (`origin/main`) — `chore(repo): initialize pikachu 23-dof sim2real structure, configs and SOP docs`
- `356c9cc` — `chore(hardware): align configs, udev rules and diagrams to classic USB2CAN + DSPower + HI13`
- `330c1c3` — `fix(01-motors): vendor fixed dm_control_python driver and add multi-motor MIT tests`
- 当前本地另有新增日志与交接文档（`bench_log.md`、`HANDOVER.md`、`AGENTS.md`）待一并提交。

---
