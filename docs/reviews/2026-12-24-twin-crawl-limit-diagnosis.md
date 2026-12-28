# 数字孪生四足左肩软限位报警排查（BUG-055）

采样：2026-12-24 20:20–20:22（北京时间）。仅分析本地录包、代码及独立离线仿真；未操作物理硬件，未解除运行页面锁存，未修改控制代码。

## 结论

原始四足复位姿态与部署软限位冲突。数字孪生加载的训练模型允许左肩 pitch 到约 ±135°，部署仲裁使用硬件真源的约 ±120°。原始四足起姿为 +121.562245°，复位即越过部署上限。`STAND_UP` 的反馈检查会直接触发用户所见报警。

“实测位置”“检查机构”是共用仲裁和页面措辞；`target=twin` 的角度来自 MuJoCo。安全检查在仿真中有效，可用于提前暴露部署姿态冲突。

## 原始证据

| 项目 | 数值或代码路径 |
|---|---|
| 硬件真源 | `configs/robot_topology.yaml`：left_arm_pitch `soft_limit_rad=[-2.0944, 2.0944]`，约 ±120° |
| 训练模型范围 | `03-model-bridge/imported/v038_pace_v3/scene.xml`：left_arm_pitch_joint `range="-2.35619 2.35619"`，约 ±135° |
| 原始四足起姿 | 同包 `policy_meta.yaml`：`init_states.crawl.joint_pos.left_arm_pitch_joint=2.12166144` rad |
| 反馈检查 | `05-real-deploy/fsm/safety_arbiter.py::check_measured_limits`，达妙位置容差 0.001 rad；同时检查下一周期 `q+dq*dt` |
| 统一提示 | `05-real-deploy/web/static/app.js` 锁存分支固定追加“排查原因，确认安全后解除锁存” |

录包目录均为 `05-real-deploy/telemetry/recordings/`，本轮只读取已有文件：

- `20261224_201458_330484_l4_auto.json/.npz`：`target=twin, mode=full, servo_mode=full`。侧车保存了 `left_arm_pitch 实测位置越过软限位` 原因。最后一帧仿真时间从 1.5 s 归零，左肩 q=2.121661425 rad（121.562245°），dq=0；与原始四足复位值一致。该帧 FSM 字段仍为 IDLE，停止原因以侧车为证。
- `20261224_201704_021941_l4_auto.json/.npz`：四足静态阶段末帧 q=2.095219 rad（120.047200°），dq=0.268232 rad/s；下一周期预计 q=2.096560 rad，超出含容差上限 2.0954 rad。侧车记录速度外推拦截。这是运动阶段再次接近边界，与复位直接越界分开处理。
- `20261224_201823_662001_l4_auto.json/.npz`：后续 crawl 策略录包末帧左肩 133.991755°。当前交互仿真 `RL_POLICY && !real_limits` 路径会跳过该机械反馈检查，而静态阶段执行检查；因此需要按运行模式解释结果。此记录没有完成硬件范围内的四足验证。

## 当前工作区的离线检查

本轮开始时 `runtime/config.py`、`runtime/control_loop.py`、`digital_twin/core/deploy_sim_rig.py` 等文件已有未提交改动，包括 `crawl_clamped` 复位和边界余量；这些改动保留原样。

环境：`pikachu_playground/mjlab_pikachu/.venv/bin/python`，`MUJOCO_GL=egl`，`LocalSimTransport` / `DeployRuntime(target='sim')`，无串口、CAN 或外部服务。

1. `LocalSimTransport.reset_sim('crawl')` → 左肩 121.562245°；`SafetyArbiter.check_measured_limits(snapshot)` 逐字复现“left_arm_pitch 实测位置越过软限位，停止并检查机构”。
2. `reset_sim('crawl_clamped')` → 左肩 116.562534°；同一检查返回 `None`。
3. `DeployRuntime(target='sim', deploy_mode='full', servo_mode='full', enable_gamepad=False, install_process_hooks=False)`；`enter_stand_up(pose_name='crawl_clamped', duration_s=0.5, auto_enter_rl=False)`，200 个低层单步、每步 0.005 s → 1.000 s，FSM 保持 `STAND_UP`，左肩 118.486910°、dq=0.021312 rad/s，无拦截。该检查仅覆盖这段静态过程。

当前沙箱无法访问宿主机 `127.0.0.1:8090`，未确认网页服务已加载上述工作区改动。未执行全量测试或哈希核对。

## 后续处理

BUG-055 保持打开。先统一四足复位、静态目标和允许范围，再验证四足策略全过程的反馈角度、速度外推和耦合净空。交互仿真与实机配置演练应明确显示各自范围，报警应显示反馈来源、当前角度和允许范围。仅解除锁存会保留触发条件。当前未签发实机放行。
