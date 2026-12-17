# Stage 04 · `04-sim2sim-onnx`（部署同源的独立 MuJoCo + ONNX 闭环验收）

## 设计核心：部署同源（Shared `policy_core`）

虽然 `pikachu_playground/mjlab_pikachu` 已完成同仿真环境 Sim2Sim，但在脱离训练框架走向真机之前，**必须在原生 MuJoCo 中使用与真机完全相同的推理前端再验收一次**。

- `policy_core/`：**真机与离线验收 100% 共用的核心模块**，封装 23-DoF `real ↔ sim` 关节置换、IMU 四元数 `wxyz` 重力投影、观测拼接/历史帧缓冲、ONNX Runtime 50 Hz 推理、动作缩放与 PACE §2.3.2 位置软限位饱和。
- `mujoco_harness/`：脱离 `mjlab`，加载 `03-model-bridge/imported/<ver>/scene.xml` 与 Stage 02 辨识出的真实通信延迟、摩擦和 3 舵机限速，调用 `policy_core` 做闭环测试。
- `reports/`：保存验收曲线、抗扰测试记录与误差统计报告。

> **工程红线**：任何策略或 `policy_core` 代码修改，未通过本目录闭环验收前，严禁进入 Stage 05 真机测试。
