# 单电机空载辨识台（开发者单页版 · 支持双路 USB2CANFD_D）

面向达妙单电机（`DM4310P / DM4310 / DM3507`）空载标定：单页工作台直接完成 **CAN 通道/电机选择 → 读状态/手掰监测 → 一键采集波形 → RTX GPU 联合拟合（J / b / delay）→ 导出 YAML 与交互报告**。

## 首次使用双路 USB2CANFD_D（免 sudo 权限，仅需一次）

```bash
sudo cp ../../05-real-deploy/launch/99-pikachu-usb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
# 重新插拔 USB2CANFD_D 模块
```

## 启动（若先前开着旧服务，先 `Ctrl+C` 关掉再重启）

```bash
cd 01-motors/sysid_free
.venv/bin/python web.py
```

打开 [http://127.0.0.1:8765](http://127.0.0.1:8765)（默认直接可用，不需要额外 `--allow-motion`；如需只读模式加 `--readonly`，换端口加 `--port 8766`）。

## 单页 3 区用法

1. **左栏 1 · 电机与 CAN 通道**：顶栏切「实机」自动列出双路 `USB2CANFD_D`（`dmcan://0/ch0 (can_lower)`、`dmcan://0/ch1 (can_upper)`，同时兼容老款串口 `USB2CAN`），可点 **扫描**（只读 `0xCC`）查看在线电机；点选电机（`0x11 / 0x12 / 0x33` 或「全部 20 颗」）自动读取状态；下方直接提供 **读状态 / 监测 30s / 发失能 / 清故障**。
2. **左栏 2 · 波形与采集**：默认 **快速 4 条（`S 探测 → B 阶跃 → P1 阶跃 → V 验证`）**、**500 Hz**（双路 USB2CANFD 也可直接切 **1000 Hz** 或切「标准 9 条」「全部矩阵」含扫频）。点哪条右侧立即预览波形，点 **▶ 采集** 直接执行（无繁琐表单与弹窗，按 `Esc` 或右上角「急停」随时中断并 3 次 `0xFD` 失能）；勾选「质检通过自动采纳」可连续快速跑完。
3. **左栏 3 · GPU 联合拟合**：采纳 `B 阶跃 + P1 阶跃 + V 验证` 后点 **开始拟合**（RTX 4060 约 15 秒），结果直接显示 `J / b / delay / V RMSE`，支持 **复制 YAML** 与 **打开交互报告**。

> 达妙固件对 `TX=0x11/0x12/0x33` 会将 ID 高四位叠加到反馈状态字节，工作台已自动兼容，仅真实硬件故障（`err >= 0x8`）触发拦截，且兼容出厂 `TIMEOUT = 0`。命令行 `run.py inspect/collect` 同样支持 `--port dmcan://0/ch0`、`--port dmcan://0/ch1`（或旧串口 `/dev/ttyACM0`）。

[命令行与数据字段](CLI.md) · [完整实验设计](Damiao_SysID.md) · [交接记录](../../docs/HANDOVER.md)
