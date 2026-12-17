#!/usr/bin/env python3
"""
Step 2（MIT 首次上电安全测试：零力 -> 柔和阻尼）：
将 0x11/0xA1 (DM4310P) 与 0x12/0xA2 (DM4310) 切到 MIT 模式并使能，
先运行零力 (kp=0, kd=0)，再运行柔和阻尼 (kp=0, kd=0.5)，手掰即可确认 MIT 生效且无异常。

用法示例：
    python3 01-motors/test/test_02_mit_damping.py --motor both --kd 0.5
"""

from __future__ import annotations

import argparse
import time

from _common import (
    Control_Type,
    create_test_motors,
    default_can_port,
    format_err,
    open_controller,
    safe_disable_all,
)


def run_phase(ctrl, motors, name: str, kd: float, duration: float, rate_hz: float) -> None:
    print(f"\n>>> 进入阶段 [{name}]: kp=0.0, kd={kd:.2f}, 持续 {duration:.1f}s (Ctrl+C 随时急停)")
    period = 1.0 / rate_hz
    t0 = time.monotonic()
    last_print = 0.0
    while True:
        loop_start = time.monotonic()
        for _, m in motors:
            ctrl.controlMIT(m, 0.0, kd, 0.0, 0.0, 0.0, recv_now=False)
        ctrl.recv()

        now = time.monotonic()
        elapsed = now - t0
        if now - last_print >= 0.2:
            last_print = now
            info = " | ".join(
                f"0x{m.SlaveID:02X}: q={m.getPosition():+6.3f} dq={m.getVelocity():+6.2f} "
                f"tau={m.getTorque():+5.2f} T={m.getTempMos():.0f}C {format_err(m.getError())}"
                for _, m in motors
            )
            print(f"[{elapsed:5.2f}s] {info}")

        # 温度/错误看门狗
        for label, m in motors:
            if m.getError() >= 0x8:
                raise RuntimeError(f"{label} 触发硬件错误: {format_err(m.getError())}")
            if m.getTempMos() > 70.0 or m.getTempRotor() > 80.0:
                raise RuntimeError(f"{label} 温度超限: MOS={m.getTempMos()}C Rotor={m.getTempRotor()}C")

        if elapsed >= duration:
            break
        remain = period - (time.monotonic() - loop_start)
        if remain > 0:
            time.sleep(remain)


def main() -> None:
    parser = argparse.ArgumentParser(description="MIT 零力 + 柔和阻尼安全测试")
    parser.add_argument("--port", default=default_can_port(), help="USB2CAN 串口路径")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--motor", choices=["11", "12", "both"], default="both")
    parser.add_argument("--kd", type=float, default=0.5, help="阻尼阶段 Kd (建议 0.2~1.0)")
    parser.add_argument("--zero-sec", type=float, default=3.0, help="零力阶段时长 (秒)")
    parser.add_argument("--damp-sec", type=float, default=8.0, help="阻尼阶段时长 (秒)")
    parser.add_argument("--rate", type=float, default=100.0, help="MIT 下发频率 Hz (默认 100)")
    args = parser.parse_args()

    if not (0.0 <= args.kd <= 3.0):
        raise SystemExit("安全保护：测试脚本限制 --kd 在 [0.0, 3.0] 范围内")

    motors = create_test_motors(args.motor)
    print(f"[INFO] 打开串口 {args.port} @ {args.baud}")
    ctrl = open_controller(args.port, args.baud, motors)

    try:
        # 1. 先全部切换为 MIT 模式（不与使能/状态刷新交错）
        for label, m in motors:
            ok = ctrl.switchControlMode(m, Control_Type.MIT)
            print(f"  切换 MIT 模式 {label}: {'OK' if ok else '未收到回包(请检查接线/供电)'}")
            if not ok:
                raise RuntimeError(f"{label} 切换 MIT 模式失败，中止使能")

        # 2. 再统一使能所有电机
        for label, m in motors:
            ctrl.enable(m)
            print(f"  已使能 {label}, 初始位置 q={m.getPosition():+.3f} rad, err={format_err(m.getError())}")

        if args.zero_sec > 0:
            run_phase(ctrl, motors, "ZERO_FORCE 零力", 0.0, args.zero_sec, args.rate)
        if args.damp_sec > 0:
            run_phase(ctrl, motors, "DAMPING 柔和阻尼", args.kd, args.damp_sec, args.rate)
        print("\n[OK] 零力与阻尼测试完成。")
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，立即安全失能...")
    except Exception as exc:
        print(f"\n[ERROR] 异常触发安全保护: {exc}")
    finally:
        safe_disable_all(ctrl, motors)
        print("[INFO] 全部电机已失能并关闭串口。")


if __name__ == "__main__":
    main()
