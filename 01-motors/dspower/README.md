# DSPower 舵机：通信、辨识与资料

从仓库根目录进入 `cd 01-motors/dspower`。依赖 Python 3、pyserial 和 PyYAML。
端口、波特率和默认 ID 取自 [拓扑](../../configs/robot_topology.yaml)，协议与[执行器配置](../../configs/actuators/nominal_actuators.yaml)核对。当前配置为 head_yaw 1、tail_pitch 2、tail_yaw 3，用户已确认对应关系。1 号带头，2、3 号未装尾巴，见 [BAM 仿真入口](../../02-real2sim-pace/README.md)。可加 `--port /dev/ttyUSB0 --baud 115200` 指定已确认的舵机串口。

## 目录与阅读顺序

| 位置 | 内容 |
|---|---|
| [docs/dspower_identification_bam_review.md](docs/dspower_identification_bam_review.md) | 先看：现有 PACE 与 BAM 的区别、舵机辨识路线 |
| [docs/dspower_ds_r003e_model.md](docs/dspower_ds_r003e_model.md) | 再看：DS-R003E 规格换算、候选控制模型与待测参数 |
| `records/` | 实机记录；[2026-12-21 ID 1 收发记录](records/20261221_id1.txt) |
| `examples/` | 模拟样本；[离线诊断输出](examples/example_output.txt) |
| `DSpower/` | 本地厂商原始说明书与示例，已由 Git 忽略；保留原目录结构 |
| 根目录 `*.py` | 本仓维护的命令行工具、通信模块与离线测试 |

厂商资料在本地可阅读：[产品规格书](<DSpower/doc/DS-R003E_STD_35kg TTL半铝框双轴舵机_20210609.pdf>)、[v4.01 通信协议](DSpower/doc/第四版协议.pdf)。新环境需另行准备这些原始资料。

DS-R003E 的实装型号及角度比例待确认（BUG-077）。候选模型仅供离线分析，当前配置与硬件控制参数保持原状。

| 脚本 | 用途 |
|---|---|
| `scan.py` / `dump.py` / `watch.py` | 查询在线地址、读取寄存器、连续观察反馈 |
| `set_id.py` | 单颗舵机修改 ID，默认离线预览 |
| `move_once.py` | 单颗空载运动测试，默认离线预览 |
| `ds_bus.py` / `registers.py` | 通信协议与寄存器解码，共用仓库真源配置 |
| `test_offline.py` | 使用虚拟串口验证诊断工具 |

## 连接与排查

**原装调试板使用 TTL 档。** 本次电脑通过 USB 直连调试板，舵机信号线接板上 TX。开关误拨到 485 档时，电脑仍能打开串口，扫描却收不到任何字节。断电核对档位、供电、共地和信号线。重新插拔后 ttyUSB 编号可能变化，优先使用默认别名 `/dev/ds_ttl`。

[2026-12-21 实机完整收发记录](records/20261221_id1.txt)中，ID 1 的 28 项全部读取成功。编号对应关系已于 12 月 22 日确认。

## 固定串口别名

脚本默认打开 `/dev/ds_ttl`。本机已安装 [99-pikachu-usb.rules](../../05-real-deploy/launch/99-pikachu-usb.rules)，同时匹配 CH340 的 USB 标识 `1a86:7523` 和物理端口 `1-2.1.2`。请固定使用当前集线器插口和上游连接。其他插口的同型号模块不会抢占该别名。本机这块板未报告独立序列号，若用另一块相同标识的板替换到该插口，它也会获得此别名。请勿另加只按型号匹配的全局规则。

以下检查只读取设备信息，不向舵机发指令。

```bash
readlink -e /dev/ds_ttl
udevadm info -q property -n /dev/ds_ttl | grep -E '^(DEVPATH|ID_VENDOR_ID|ID_MODEL_ID|DEVLINKS)='
```

实时曲线、零点或偏置标定和带保护的滑块控制见[数字孪生说明](../../digital_twin/README.md)。使用命令行工具前先断开数字孪生的舵机串口。

## 先读数据

```bash
python3 scan.py --all --dump    # 推荐，扫描全部地址后只读在线舵机的完整数据
python3 scan.py                 # 查询配置中的舵机
python3 scan.py --all           # 未知 ID 时逐个查询 1~250
python3 dump.py --ids 1 --trace # 全部可读字段，附十六进制收发帧
python3 dump.py                 # 所有配置 ID
python3 watch.py --ids 1 --count 20 --interval 0.5
```

以上脚本只发送 PING 和 READ。watch 每轮依次读扭矩开关、目标位置、电流、位置、速度、电压、温度，汇总保护状态。时间为启动后的秒数，各字段采样有先后。遇到超时请检查端口、波特率和 ID，多个同 ID 的舵机请分开检查。

[完整模拟输出](examples/example_output.txt)可用 `python3 test_offline.py -v` 在 Linux 虚拟串口复现。协议第 9~12 页共 28 个可读字段，含保留项 0x13、0x30。个别固件可能无应答。0x3C 只写，会触发运动，已跳过。位置保留 0~4095 计数。0x3E 电压按旧驱动除以 10 并保留原值，实测 74 暂按 7.4 V 显示，待与实际供电比对。样例中的电压和保护值仅供解码演示，请勿据此设置电源。

## 单颗改 ID

**只接目标这一颗舵机**。两颗同 ID 的舵机可能同时响应，扫描无法可靠区分。请先记录原 ID，确认新 ID 在整机中没有分配给其他舵机。以下以 1 改 2 为例。

```bash
python3 set_id.py --old 1 --new 2                          # 离线预览
python3 set_id.py --old 1 --new 2 --single-servo --apply   # 实际保存
python3 scan.py --ids 2                                    # 重新上电后复核
```

脚本先读取旧 ID 寄存器并检查保护状态，探测新地址，随后单播写一次 0x05，最后验证新地址读回值和旧地址是否静默。若写入后中断或验证失败，先用 `scan.py --all` 重新定位。脚本不改仓库配置，不发送使能、运动或复位指令。

## 单颗空载发送测试（会运动）

仅适用于已经脱离机构的单颗舵机。固定外壳，确认输出轴全程无干涉，手离开输出轴，准备随时断电。装在机器人上时请跳过此测试。没有位置反馈，首次运动幅度未知。

```bash
python3 move_once.py --id 1 --target 2000                     # 离线预览
python3 move_once.py --id 1 --target 2000 --unloaded --send   # 现场手动发送一次
```

ID 1 是试探地址。脚本仅向指定 ID 写 0x2A，运行时间请求为 3000 ms，无查询、无重试、无广播，无单独使能或失能。串口关闭后舵机仍可能保持位置。若初始位置刚好在 2000 附近，待完全静止且台架仍安全时，可单独改用 `--target 2048`。两者都是绝对位置，尚未标定机器人关节零点和方向。
