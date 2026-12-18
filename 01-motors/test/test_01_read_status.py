#!/usr/bin/env python3
"""
Step 1（绝对安全，不使能电机）：
按「通道/电机标识 | 通信ID | MIT量程 | 机械/固件」表格读取寄存器参数，
并按「通道/电机标识 | 运动反馈 | 温度与状态」表格持续刷新打印。手掰电机即可验证通信与解算。

用法示例（默认双路 USB2CANFD_D，按 robot_topology.yaml 自动分通道 ch0=腿 / ch1=臂头）：
    python3 01-motors/test/test_01_read_status.py --list-devices
    python3 01-motors/test/test_01_read_status.py --motor all
    python3 01-motors/test/test_01_read_status.py --motor all --channel 0
    python3 01-motors/test/test_01_read_status.py --motor legs --duration 10
    python3 01-motors/test/test_01_read_status.py --backend serial --port /dev/ttyACM0 --motor 33
"""

from __future__ import annotations

import argparse
import time

from _common import (
    DM_variable,
    add_bus_args,
    create_test_motors,
    describe_bus,
    enumerate_dmcan_devices,
    format_ctrl_mode,
    format_err,
    open_controller,
    refresh_all,
    render_table,
)


def _fmt_hex(v) -> str:
    return "-" if v is None else f"0x{int(v):02X}"


def _fmt_float(v, digits: int = 3) -> str:
    return "-" if v is None else f"{float(v):.{digits}f}"


def _print_devices() -> None:
    devs = enumerate_dmcan_devices()
    if not devs:
        print("[WARN] 未检测到在线达妙 USB2CANFD 设备。")
        return
    rows = [
        [
            str(d["index"]),
            d["type"],
            str(d["channels"]),
            d["usb"],
            d["serial"] or "-",
            "可用" if d["access"] else f"无权限({d['usb_node']})",
        ]
        for d in devs
    ]
    print(
        render_table(
            headers=["索引", "型号", "通道数", "VID:PID", "序列号", "USB权限"],
            rows=rows,
            aligns=["right", "left", "right", "left", "left", "left"],
        )
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="只读自检达妙电机寄存器与实时状态（不使能，默认双路 USB2CANFD）")
    add_bus_args(parser)
    parser.add_argument(
        "--motor",
        default="all",
        help="电机选择：11/12/33/both/all/leg_l/leg_r/legs/arm_l/arm_r/head/upper/full 或逗号列表 (默认 all)",
    )
    parser.add_argument("--rate", type=float, default=5.0, help="状态刷新与表格打印频率 Hz (默认 5)")
    parser.add_argument("--duration", type=float, default=15.0, help="持续监控时长秒，0 表示无限直至 Ctrl+C")
    parser.add_argument("--list-devices", action="store_true", help="仅枚举在线 USB2CANFD 设备后退出")
    args = parser.parse_args()

    if args.list_devices:
        _print_devices()
        return

    entries = create_test_motors(args.motor, channel=args.channel)
    print(f"[INFO] 总线: {describe_bus(args, entries)} | 模式: 只读自检(不使能) | 电机数: {len(entries)}")
    ctrl = open_controller(args, entries)

    try:
        # 1. 寄存器表（分组：通道/电机标识 | 通信ID | MIT量程 | 机械/固件）
        print("\n=== [1/2] 电机内部寄存器核对 ===")
        reg_rows = []
        for e in entries:
            m = e.motor
            mode = ctrl.read_motor_param(m, DM_variable.CTRL_MODE)
            esc = ctrl.read_motor_param(m, DM_variable.ESC_ID)
            mst = ctrl.read_motor_param(m, DM_variable.MST_ID)
            pmax = ctrl.read_motor_param(m, DM_variable.PMAX)
            vmax = ctrl.read_motor_param(m, DM_variable.VMAX)
            tmax = ctrl.read_motor_param(m, DM_variable.TMAX)
            gr = ctrl.read_motor_param(m, DM_variable.Gr)
            ver = ctrl.read_motor_param(m, DM_variable.sub_ver)
            reg_rows.append([
                e.ch_label,
                e.id_pair,
                e.joint_name,
                e.model_name,
                format_ctrl_mode(mode),
                _fmt_hex(esc),
                _fmt_hex(mst),
                _fmt_float(pmax, 3),
                _fmt_float(vmax, 1),
                _fmt_float(tmax, 1),
                _fmt_float(gr, 0),
                "-" if ver is None else str(int(ver)),
            ])
        print(
            render_table(
                headers=["CH", "TX/RX", "关节名", "型号", "模式", "ESC", "MST", "PMAX", "VMAX", "TMAX", "减速比", "子版本"],
                rows=reg_rows,
                aligns=["left", "left", "left", "left", "left", "right", "right", "right", "right", "right", "right", "right"],
                group_seps={4, 7, 10},
            )
        )

        # 2. 持续状态刷新表（分组：通道/电机标识 | 运动反馈 | 温度与状态）
        print("\n=== [2/2] 实时状态监控（可手掰电机核对角度变化，Ctrl+C 退出）===")
        period = 1.0 / max(args.rate, 0.5)
        t0 = time.monotonic()
        while True:
            loop_start = time.monotonic()
            refresh_all(ctrl, entries)
            time.sleep(0.004)
            ctrl.recv()

            elapsed = time.monotonic() - t0
            state_rows = []
            for e in entries:
                m = e.motor
                state_rows.append([
                    e.ch_label,
                    e.id_pair,
                    e.joint_name,
                    e.model_name,
                    f"{m.getPosition():+8.4f}",
                    f"{m.getVelocity():+7.3f}",
                    f"{m.getTorque():+6.3f}",
                    f"{m.getTempMos():2.0f}/{m.getTempRotor():2.0f}C",
                    format_err(m.getError(), m.SlaveID),
                    str(m.rx_count),
                ])
            print(f"\n[t = {elapsed:6.2f}s] 实时状态反馈")
            print(
                render_table(
                    headers=["CH", "TX/RX", "关节名", "型号", "q(rad)", "dq(rad/s)", "tau(Nm)", "MOS/线圈", "状态", "RX帧"],
                    rows=state_rows,
                    aligns=["left", "left", "left", "left", "right", "right", "right", "right", "left", "right"],
                    group_seps={4, 7},
                )
            )

            if args.duration > 0 and elapsed >= args.duration:
                break
            remain = period - (time.monotonic() - loop_start)
            if remain > 0:
                time.sleep(remain)
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，退出只读监控。")
    finally:
        ctrl.close()
        print("[INFO] 总线连接已关闭。")


if __name__ == "__main__":
    main()
