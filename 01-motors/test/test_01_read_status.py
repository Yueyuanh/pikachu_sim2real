#!/usr/bin/env python3
"""
Step 1（绝对安全，不使能电机）：
读取 0x11/0xA1 (DM4310P) 与 0x12/0xA2 (DM4310) 的寄存器参数，
并持续刷新打印位置、速度、力矩、错误码与 MOS/线圈温度。手掰电机即可验证通信与解算。

用法示例：
    python3 01-motors/test/test_01_read_status.py
    python3 01-motors/test/test_01_read_status.py --port /dev/ttyACM0 --motor both --duration 10
"""

from __future__ import annotations

import argparse
import time

from _common import (
    DM_variable,
    create_test_motors,
    default_can_port,
    format_err,
    open_controller,
)


def main() -> None:
    parser = argparse.ArgumentParser(description="只读自检 0x11/0xA1 与 0x12/0xA2 达妙电机状态（不使能）")
    parser.add_argument("--port", default=default_can_port(), help="USB2CAN 串口路径，默认自动探测 /dev/can_lower")
    parser.add_argument("--baud", type=int, default=921600, help="串口波特率 (默认 921600)")
    parser.add_argument("--motor", choices=["11", "12", "both"], default="both", help="选择测试电机")
    parser.add_argument("--rate", type=float, default=20.0, help="状态刷新与打印频率 Hz (默认 20)")
    parser.add_argument("--duration", type=float, default=15.0, help="持续监控时长秒，0 表示无限直至 Ctrl+C")
    args = parser.parse_args()

    motors = create_test_motors(args.motor)
    print(f"[INFO] 打开串口 {args.port} @ {args.baud} bps (只读模式，不使能电机)")
    ctrl = open_controller(args.port, args.baud, motors)

    try:
        print("\n=== 1. 读取电机内部关键寄存器 ===")
        regs = [
            ("CTRL_MODE", DM_variable.CTRL_MODE),
            ("ESC_ID", DM_variable.ESC_ID),
            ("MST_ID", DM_variable.MST_ID),
            ("PMAX", DM_variable.PMAX),
            ("VMAX", DM_variable.VMAX),
            ("TMAX", DM_variable.TMAX),
            ("Gr", DM_variable.Gr),
            ("sub_ver", DM_variable.sub_ver),
        ]
        for label, m in motors:
            vals = {}
            for rname, rid in regs:
                vals[rname] = ctrl.read_motor_param(m, rid)
            print(f"  {label}:")
            print(
                f"    CTRL_MODE={vals['CTRL_MODE']}  ESC_ID={vals['ESC_ID']}  MST_ID={vals['MST_ID']}  "
                f"PMAX={vals['PMAX']}  VMAX={vals['VMAX']}  TMAX={vals['TMAX']}  "
                f"Gr={vals['Gr']}  sub_ver={vals['sub_ver']}"
            )

        print("\n=== 2. 持续状态刷新（可手掰电机观察角度变化，Ctrl+C 退出）===")
        period = 1.0 / max(args.rate, 1.0)
        t0 = time.monotonic()
        while True:
            loop_start = time.monotonic()
            for _, m in motors:
                ctrl.refresh_motor_status(m, recv_now=False)
            time.sleep(0.004)
            ctrl.recv()

            elapsed = time.monotonic() - t0
            parts = []
            for label, m in motors:
                short = f"0x{m.SlaveID:02X}"
                parts.append(
                    f"{short}: q={m.getPosition():+7.3f} rad  dq={m.getVelocity():+6.2f}  "
                    f"tau={m.getTorque():+5.2f}  T={m.getTempMos():.0f}/{m.getTempRotor():.0f}C  "
                    f"err={format_err(m.getError())}  rx={m.rx_count}"
                )
            print(f"[{elapsed:6.2f}s] " + " | ".join(parts))

            if args.duration > 0 and elapsed >= args.duration:
                break
            remain = period - (time.monotonic() - loop_start)
            if remain > 0:
                time.sleep(remain)
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，退出只读监控。")
    finally:
        ctrl.close()
        print("[INFO] 串口已关闭。")


if __name__ == "__main__":
    main()
