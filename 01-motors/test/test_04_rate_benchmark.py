#!/usr/bin/env python3
"""
Step 4（单路普通 USB2CAN 帧率与延迟压测脚本）：
对比 `batch`（批量发送全部电机再统一 recv）与 `serial`（每发一颗立即 recv）的实际刷新率、
循环耗时均值 / P95 / P99 与收帧完整率。
默认使用 refresh_motor_status（不使能电机，绝对安全）；加 --mit-zero 可测使能后的零力 MIT 帧率。

用法示例：
    # 当前接 11a1 + 12a2（2 颗电机）安全压测
    python3 01-motors/test/test_04_rate_benchmark.py --motor both --cycles 500

    # 后续接满腿部 10 颗电机压测（直接传 10 组 TX:RX）
    python3 01-motors/test/test_04_rate_benchmark.py --mit-zero --cycles 500 \
      --ids 11:A1,12:A2,13:A3,14:A4,15:A5,21:B1,22:B2,23:B3,24:B4,25:B5
"""

from __future__ import annotations

import argparse
import time

import numpy as np

from _common import (
    Control_Type,
    DM_Motor_Type,
    Motor,
    create_test_motors,
    default_can_port,
    open_controller,
    safe_disable_all,
)


def parse_custom_ids(ids_str: str) -> list[tuple[str, Motor]]:
    motors = []
    for item in ids_str.split(","):
        item = item.strip()
        if not item:
            continue
        tx_s, rx_s = item.split(":")
        tx_id = int(tx_s, 16)
        rx_id = int(rx_s, 16)
        mtype = DM_Motor_Type.DM4310P if tx_id in (0x11, 0x21, 0x31, 0x41) else (
            DM_Motor_Type.DM3507 if tx_id in (0x33, 0x43) else DM_Motor_Type.DM4310
        )
        motors.append((f"0x{tx_id:02X}/0x{rx_id:02X} ({mtype.name})", Motor(mtype, tx_id, rx_id)))
    return motors


def main() -> None:
    parser = argparse.ArgumentParser(description="达妙普通 USB2CAN 刷新率与通信延迟压测")
    parser.add_argument("--port", default=default_can_port())
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--motor", choices=["11", "12", "both"], default="both")
    parser.add_argument("--ids", default="", help="自定义多电机列表，如 11:A1,12:A2,... (覆盖 --motor)")
    parser.add_argument("--cycles", type=int, default=500, help="压测轮次 (默认 500)")
    parser.add_argument("--mode", choices=["batch", "per_motor"], default="batch", help="batch=批量发帧后统一收; per_motor=逐颗发收")
    parser.add_argument("--mit-zero", action="store_true", help="使能电机并用零力 MIT (kp=0,kd=0) 压测；默认不使能仅刷状态")
    parser.add_argument("--wait-ms", type=float, default=0.5, help="batch 模式下每轮发完后等待收帧的微延迟 ms (默认 0.5)")
    args = parser.parse_args()

    motors = parse_custom_ids(args.ids) if args.ids else create_test_motors(args.motor)
    print(
        f"[INFO] 压测端口 {args.port} @ {args.baud} | 电机数={len(motors)} | "
        f"模式={args.mode} | {'MIT零力(使能)' if args.mit_zero else 'refresh状态(不使能)'} | cycles={args.cycles}"
    )
    ctrl = open_controller(args.port, args.baud, motors)

    try:
        if args.mit_zero:
            for label, m in motors:
                if not ctrl.switchControlMode(m, Control_Type.MIT):
                    raise RuntimeError(f"{label} 切换 MIT 失败")
            for _, m in motors:
                ctrl.enable(m)

        # 清零统计
        for _, m in motors:
            m.rx_count = 0

        dts_ms = np.zeros(args.cycles, dtype=np.float64)
        wait_s = max(args.wait_ms, 0.0) / 1000.0
        t_all_start = time.perf_counter()

        for i in range(args.cycles):
            t0 = time.perf_counter()
            if args.mode == "batch":
                for _, m in motors:
                    if args.mit_zero:
                        ctrl.controlMIT(m, 0.0, 0.0, 0.0, 0.0, 0.0, recv_now=False)
                    else:
                        ctrl.refresh_motor_status(m, recv_now=False)
                if wait_s > 0:
                    time.sleep(wait_s)
                ctrl.recv()
            else:
                for _, m in motors:
                    if args.mit_zero:
                        ctrl.controlMIT(m, 0.0, 0.0, 0.0, 0.0, 0.0, recv_now=True)
                    else:
                        ctrl.refresh_motor_status(m, recv_now=True)
            dts_ms[i] = (time.perf_counter() - t0) * 1000.0

        # 回收尾部尚未到达的最后一轮帧
        time.sleep(0.01)
        ctrl.recv()
        total_s = time.perf_counter() - t_all_start

        print(f"\n=== 压测结果 ({len(motors)} 颗电机, {args.cycles} 轮) ===")
        print(f"  总耗时: {total_s:.3f} s  |  平均实测频率: {args.cycles / total_s:.1f} Hz")
        print(
            f"  单轮耗时: mean={dts_ms.mean():.2f} ms | median={np.median(dts_ms):.2f} ms | "
            f"P95={np.percentile(dts_ms, 95):.2f} ms | P99={np.percentile(dts_ms, 99):.2f} ms | "
            f"max={dts_ms.max():.2f} ms"
        )
        print("  各电机收帧率:")
        for label, m in motors:
            ratio = 100.0 * m.rx_count / args.cycles
            print(f"    {label}: {m.rx_count}/{args.cycles} ({ratio:.1f}%)")
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，中断压测。")
    finally:
        if args.mit_zero:
            safe_disable_all(ctrl, motors)
        else:
            ctrl.close()
        print("[INFO] 已安全关闭串口。")


if __name__ == "__main__":
    main()
