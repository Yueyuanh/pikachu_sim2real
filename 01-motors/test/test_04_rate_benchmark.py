#!/usr/bin/env python3
"""
Step 4（双路 USB2CANFD / 串口 帧率与延迟压测脚本）：
输出按「总线总体耗时」与「单电机收帧率与终温」分组的清晰表格。
默认使用 refresh（不使能电机，绝对安全）；加 --mit-zero 可测使能后的零力 MIT 帧率。

用法示例（默认双路 USB2CANFD_D）：
    python3 01-motors/test/test_04_rate_benchmark.py --motor all --cycles 500
    python3 01-motors/test/test_04_rate_benchmark.py --motor all --mit-zero --cycles 500
    python3 01-motors/test/test_04_rate_benchmark.py --motor legs --mit-zero --cycles 1000
    python3 01-motors/test/test_04_rate_benchmark.py --motor full --mit-zero --cycles 1000
    python3 01-motors/test/test_04_rate_benchmark.py --ids ch0:11:A1,ch0:12:A2,ch1:33:C3 --cycles 500
"""

from __future__ import annotations

import argparse
import time

import numpy as np

from _common import (
    Control_Type,
    DM_Motor_Type,
    Motor,
    MotorEntry,
    add_bus_args,
    create_test_motors,
    describe_bus,
    format_err,
    open_controller,
    refresh_all,
    render_table,
    safe_disable_all,
    send_mit_all,
)


def parse_custom_ids(ids_str: str, default_channel: int = 0) -> list[MotorEntry]:
    """解析自定义多电机列表：支持 `11:A1,12:A2` 或 `ch0:11:A1,ch1:33:C3`。"""
    entries = []
    for item in ids_str.split(","):
        item = item.strip()
        if not item:
            continue
        parts = item.split(":")
        if len(parts) == 3:
            ch_s, tx_s, rx_s = parts
            ch = int(ch_s.lower().removeprefix("ch"))
        elif len(parts) == 2:
            tx_s, rx_s = parts
            ch = default_channel
        else:
            raise ValueError(f"无效的 --ids 项: {item!r}（格式应为 TX:RX 或 chN:TX:RX）")
        tx_id = int(tx_s, 16)
        rx_id = int(rx_s, 16)
        if tx_id in (0x11, 0x21, 0x31, 0x41):
            mtype = DM_Motor_Type.DM4310P
        elif tx_id in (0x33, 0x43):
            mtype = DM_Motor_Type.DM3507
        else:
            mtype = DM_Motor_Type.DM4310
        entries.append(
            MotorEntry(
                key=tx_s.lower(),
                joint_name=f"motor_{tx_id:02X}",
                model_name=mtype.name,
                motor=Motor(mtype, tx_id, rx_id),
                channel=ch,
                bus_name=f"ch{ch}",
                default_damping_kd=0.2 if mtype == DM_Motor_Type.DM3507 else 0.5,
                default_sine_kp=4.0 if mtype == DM_Motor_Type.DM3507 else 8.0,
                default_sine_kd=0.3 if mtype == DM_Motor_Type.DM3507 else 0.8,
            )
        )
    return entries


def main() -> None:
    parser = argparse.ArgumentParser(description="达妙双路 USB2CANFD / 串口 刷新率与通信延迟压测")
    add_bus_args(parser)
    parser.add_argument(
        "--motor",
        default="all",
        help="电机选择：11/12/33/both/all/leg_l/leg_r/legs/arm_l/arm_r/head/upper/full 或逗号列表 (默认 all)",
    )
    parser.add_argument("--ids", default="", help="自定义多电机列表，如 ch0:11:A1,ch1:33:C3 或 11:A1,12:A2 (覆盖 --motor)")
    parser.add_argument("--cycles", type=int, default=500, help="压测轮次 (默认 500)")
    parser.add_argument("--mode", choices=["batch", "per_motor"], default="batch", help="batch=批量发帧后统一收; per_motor=逐颗发收")
    parser.add_argument("--mit-zero", action="store_true", help="使能电机并用零力 MIT (kp=0,kd=0) 压测；默认不使能仅刷状态")
    parser.add_argument("--wait-ms", type=float, default=0.5, help="batch 模式下每轮发完后等待收帧的微延迟 ms (默认 0.5)")
    args = parser.parse_args()

    default_ch = 0 if args.channel == "auto" else int(args.channel)
    entries = parse_custom_ids(args.ids, default_ch) if args.ids else create_test_motors(args.motor, channel=args.channel)
    op_desc = "MIT零力(使能)" if args.mit_zero else "refresh状态(不使能)"
    print(
        f"[INFO] 总线: {describe_bus(args, entries)} | 电机数: {len(entries)} | "
        f"收发模式: {args.mode} | 指令类型: {op_desc} | 轮次: {args.cycles}"
    )
    ctrl = open_controller(args, entries)

    try:
        if args.mit_zero:
            for e in entries:
                if not ctrl.switchControlMode(e.motor, Control_Type.MIT):
                    raise RuntimeError(f"{e.label} 切换 MIT 失败")
            for e in entries:
                ctrl.enable(e.motor)

        for e in entries:
            e.motor.rx_count = 0

        dts_ms = np.zeros(args.cycles, dtype=np.float64)
        wait_s = max(args.wait_ms, 0.0) / 1000.0
        zero_cmds = [(e.motor, 0.0, 0.0, 0.0, 0.0, 0.0) for e in entries]
        t_all_start = time.perf_counter()

        for i in range(args.cycles):
            t0 = time.perf_counter()
            if args.mode == "batch":
                if args.mit_zero:
                    send_mit_all(ctrl, zero_cmds)
                else:
                    refresh_all(ctrl, entries)
                if wait_s > 0:
                    time.sleep(wait_s)
                ctrl.recv()
            else:
                for e in entries:
                    if args.mit_zero:
                        ctrl.controlMIT(e.motor, 0.0, 0.0, 0.0, 0.0, 0.0, recv_now=True)
                    else:
                        ctrl.refresh_motor_status(e.motor, recv_now=True)
            dts_ms[i] = (time.perf_counter() - t0) * 1000.0

        time.sleep(0.015)
        ctrl.recv()
        total_s = time.perf_counter() - t_all_start

        print(f"\n=== [1/2] 总线吞吐与延迟统计 ({len(entries)} 颗电机, {args.cycles} 轮) ===")
        print(
            render_table(
                headers=["总耗时(s)", "实测频率(Hz)", "mean(ms)", "median(ms)", "P95(ms)", "P99(ms)", "max(ms)"],
                rows=[[
                    f"{total_s:.3f}",
                    f"{args.cycles / total_s:.1f}",
                    f"{dts_ms.mean():.2f}",
                    f"{np.median(dts_ms):.2f}",
                    f"{np.percentile(dts_ms, 95):.2f}",
                    f"{np.percentile(dts_ms, 99):.2f}",
                    f"{dts_ms.max():.2f}",
                ]],
                aligns=["right"] * 7,
                group_seps={2},
            )
        )

        print("\n=== [2/2] 各电机收帧率与状态 ===")
        motor_rows = []
        for e in entries:
            m = e.motor
            ratio = 100.0 * m.rx_count / args.cycles
            motor_rows.append([
                e.ch_label,
                e.id_pair,
                e.joint_name,
                e.model_name,
                f"{m.rx_count}/{args.cycles}",
                f"{ratio:5.1f}%",
                f"{m.getPosition():+8.4f}",
                f"{m.getTempMos():2.0f}/{m.getTempRotor():2.0f}C",
                format_err(m.getError(), m.SlaveID),
            ])
        print(
            render_table(
                headers=["CH", "TX/RX", "关节名", "型号", "收帧数", "完整率", "末帧q(rad)", "MOS/线圈", "状态"],
                rows=motor_rows,
                aligns=["left", "left", "left", "left", "right", "right", "right", "right", "left"],
                group_seps={4, 6},
            )
        )
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，中断压测。")
    finally:
        if args.mit_zero:
            safe_disable_all(ctrl, entries)
        else:
            ctrl.close()
        print("[INFO] 已安全关闭总线连接。")


if __name__ == "__main__":
    main()
