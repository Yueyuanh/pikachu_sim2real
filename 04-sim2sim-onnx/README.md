# Stage 04 · `04-sim2sim-onnx`（4 个 PACE V2 模型的独立连续门控验收）

本目录是**完全脱离 `mjlab` 与 `torch`** 的部署同源仿真验收工程，**仅加载 PACE V2 训练得到的 4 个 ONNX 模型并通过连续门控串联**（不加载 `recovery / getup / getdown / motion_*` 等非 PACE 扩展模型）：

- **`policy_core/`**（与 Stage 05 真机 100% 共用，纯 `numpy + onnxruntime + pyyaml`）：
  - `topology.py`：23-DoF `real ↔ policy` 关节置换与软限位
  - `bundle.py`：读取 `03-model-bridge/imported/v038_pace_v2/policy_meta.yaml`
  - `math_utils.py`：`wxyz` 四元数与坐标变换
  - `onnx_runner.py`：单线程 CPU ONNX Runtime 推理封装
  - `observations.py`：严格对齐 PACE V2 的 4 套观测构造（`biped=87`, `crawl=83`, `transition_down=130`, `transition_up=130`）
  - `gating.py`：连续 4 模型门控、`up_playback_speed`、端点 S 曲线淡入、热更新 YAML 与 `tail_yaw_joint` 零缩放保护
  - `safety.py`：规则安全围栏、阻尼锁存与热更新 YAML
  - `gamepad.py`：Linux GameSir 手柄读取与映射
- **`mujoco_harness/`**：原生 `mujoco + viser` 仿真运行器，直接加载 `03-model-bridge/imported/v038_pace_v2/scene.xml`，包含玻璃侧栏 UI（**手柄实时 SVG 位于右侧侧栏「手柄」面板**）、姿态切换、安全围栏、头部齿隙、地面摩擦、键盘控制与 CSV 遥测录制。
- **`reports/`**：保存 6 阶段验收 CSV / JSON 报告与 Viser 遥测记录。

## 快速启动

```bash
# 打开 Viser（默认端口 8080，右侧侧栏含手柄实时 SVG）
python3 04-sim2sim-onnx/run_sim2sim_pace.py

# 四足起步
python3 04-sim2sim-onnx/run_sim2sim_pace.py --start-posture quad

# 无窗口闭环切换测试
python3 04-sim2sim-onnx/run_sim2sim_pace.py --viewer none --max-steps 560 \
  --script "20:quad,300:biped"

# 6 阶段脚本化验收评估（输出到 04-sim2sim-onnx/reports/）
python3 04-sim2sim-onnx/mujoco_harness/evaluate.py --trial v038_pace_v2_4model_clean
```
