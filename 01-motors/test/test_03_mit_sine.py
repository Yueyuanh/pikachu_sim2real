#!/usr/bin/env python3
"""
Step 3（MIT 小幅正弦位置跟踪测试）：
以电机当前上电位置 q0 为中心（防止上电归零猛跳！），
先 0.5s 平滑抬升 Kp，再跟踪小幅低频正弦轨迹 q_des(t) = q0 + amp * sin(2*pi*freq*t)，
实时监控跟踪误差、力矩与温度，超限时自动紧急失能。

用法示例：
    # 先只测 11 (DM4310P)，小幅 0.3 rad (约 17°)、0.5 Hz
    python3 01-motors/test/test_03_mit_sine.py --motor 11 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8

    # 再同时测 11 + 12 两颗电机
    python3 01-motors/test/test_03_mit_sine.py --motor both --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
"""

from __future__ import annotations

import argparse
import math
import time

from _common import (
    Control_Type,
    create_test_motors,
    default_can_port,
    format_err,
    open_controller,
    safe_disable_all,
)


def main() -> None:
    parser = argparse.ArgumentParser(description="MIT 小幅低频正弦跟踪测试（基于当前位置 q0）")
    parser.add_argument("--port", default=default_can_port(), help="USB2CAN 串口路径")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--motor", choices=["11", "12", "both"], default="both")
    parser.add_argument("--amp", type=float, default=0.3, help="正弦幅值 rad (默认 0.3 rad ≈ 17°，安全上限 1.2)")
    parser.add_argument("--freq", type=float, default=0.5, help="正弦频率 Hz (默认 0.5 Hz，安全上限 2.0)")
    parser.add_argument("--kp", type=float, default=8.0, help="MIT Kp (默认 8.0，测试上限 40.0)")
    parser.add_argument("--kd", type=float, default=0.8, help="MIT Kd (默认 0.8，测试上限 3.0)")
    parser.add_argument("--duration", type=float, default=10.0, help="正弦跟踪持续时间 秒")
    parser.add_argument("--rate", type=float, default=100.0, help="控制频率 Hz (默认 100)")
    parser.add_argument("--max-err", type=float, default=0.8, help="跟踪误差保护阈值 rad (默认 0.8)")
    parser.add_argument("--no-ff-vel", action="store_true", help="关闭期望速度前馈 dq_des（默认开启）")
    args = parser.parse_args()

    # 参数安全边界防护
    if not (0.0 <= args.amp <= 1.2):
        raise SystemExit("安全保护：--amp 必须在 [0.0, 1.2] rad 内")
    if not (0.05 <= args.freq <= 2.0):
        raise SystemExit("安全保护：--freq 必须在 [0.05, 2.0] Hz 内")
    if not (0.0 <= args.kp <= 40.0):
        raise SystemExit("安全保护：--kp 必须在 [0.0, 40.0] 内")
    if not (0.05 <= args.kd <= 3.0):
        raise SystemExit("安全保护：--kd 必须在 [0.05, 3.0] 内")

    motors = create_test_motors(args.motor)
    print(
        f"[INFO] 打开串口 {args.port} @ {args.baud} | amp={args.amp} rad, freq={args.freq} Hz, "
        f"kp={args.kp}, kd={args.kd}, rate={args.rate} Hz"
    )
    ctrl = open_controller(args.port, args.baud, motors)

    try:
        # 1. 先把所有电机统一切换为 MIT 模式（避免参数帧与状态刷新交错）
        for label, m in motors:
            ok = ctrl.switchControlMode(m, Control_Type.MIT)
            if not ok:
                raise RuntimeError(f"{label} 切换 MIT 模式失败")
            print(f"  切换 MIT 模式 {label}: OK")

        # 2. 再统一刷新所有电机的初始位置（带重试，确保多电机全部收到回包）
        for _ in range(5):
            for _, m in motors:
                if m.rx_count == 0:
                    ctrl.refresh_motor_status(m, recv_now=False)
                    time.sleep(0.003)
            time.sleep(0.015)
            ctrl.recv()
            if all(m.rx_count > 0 for _, m in motors):
                break

        q0_map = {}
        for label, m in motors:
            if m.rx_count == 0:
                raise RuntimeError(f"{label} 未收到初始位置反馈，中止使能")
            ctrl.enable(m)
            q0_map[m.SlaveID] = m.getPosition()
            print(f"  已使能 {label} | 基准零点 q0={q0_map[m.SlaveID]:+.4f} rad")

        period = 1.0 / args.rate
        ramp_sec = 0.5
        omega = 2.0 * math.pi * args.freq

        # 2. 0.5s 平滑建立刚度（保持在 q0）
        print(f"\n>>> 平滑建立刚度 ({ramp_sec:.1f}s)...")
        t_ramp = time.monotonic()
        while True:
            loop_s = time.monotonic()
            alpha = min(1.0, (loop_s - t_ramp) / ramp_sec)
            kp_now = args.kp * alpha
            for _, m in motors:
                ctrl.controlMIT(m, kp_now, args.kd, q0_map[m.SlaveID], 0.0, 0.0, recv_now=False)
            ctrl.recv()
            if alpha >= 1.0:
                break
            rem = period - (time.monotonic() - loop_s)
            if rem > 0:
                time.sleep(rem)

        # 3. 正式正弦跟踪
        print(f">>> 开始 MIT 正弦跟踪 ({args.duration:.1f}s，Ctrl+C 随时急停)...")
        t0 = time.monotonic()
        last_print = 0.0
        err_sq_sum = {m.SlaveID: 0.0 for _, m in motors}
        err_max = {m.SlaveID: 0.0 for _, m in motors}
        steps = 0

        while True:
            loop_s = time.monotonic()
            t = loop_s - t0
            if t >= args.duration:
                break

            q_offset = args.amp * math.sin(omega * t)
            dq_des = 0.0 if args.no_ff_vel else (args.amp * omega * math.cos(omega * t))

            for _, m in motors:
                q_des = q0_map[m.SlaveID] + q_offset
                ctrl.controlMIT(m, args.kp, args.kd, q_des, dq_des, 0.0, recv_now=False)
            ctrl.recv()
            steps += 1

            # 看门狗与统计
            for label, m in motors:
                q_des = q0_map[m.SlaveID] + q_offset
                err = q_des - m.getPosition()
                err_sq_sum[m.SlaveID] += err * err
                err_max[m.SlaveID] = max(err_max[m.SlaveID], abs(err))

                if abs(err) > args.max_err:
                    raise RuntimeError(f"{label} 跟踪误差超限: |{err:+.3f}| > {args.max_err} rad")
                if m.getError() >= 0x8:
                    raise RuntimeError(f"{label} 硬件报错: {format_err(m.getError())}")
                if m.getTempMos() > 70.0 or m.getTempRotor() > 80.0:
                    raise RuntimeError(f"{label} 温度超限: MOS={m.getTempMos()}C Rotor={m.getTempRotor()}C")
                if m.getAgeMs() > 100.0:
                    raise RuntimeError(f"{label} 通信超时: {m.getAgeMs():.1f} ms 未收到反馈")

            if loop_s - last_print >= 0.25:
                last_print = loop_s
                parts = []
                for _, m in motors:
                    q_des = q0_map[m.SlaveID] + q_offset
                    err = q_des - m.getPosition()
                    parts.append(
                        f"0x{m.SlaveID:02X}: des={q_des:+6.3f} meas={m.getPosition():+6.3f} "
                        f"err={err:+6.3f} tau={m.getTorque():+5.2f} T={m.getTempMos():.0f}C"
                    )
                print(f"[{t:5.2f}s] " + " | ".join(parts))

            rem = period - (time.monotonic() - loop_s)
            if rem > 0:
                time.sleep(rem)

        actual_hz = steps / max(time.monotonic() - t0, 1e-6)
        print(f"\n=== 测试完成 | 实测循环频率: {actual_hz:.1f} Hz ({steps} 步) ===")
        for label, m in motors:
            rmse = math.sqrt(err_sq_sum[m.SlaveID] / max(steps, 1))
            print(f"  {label}: RMSE={rmse:.4f} rad, Max|err|={err_max[m.SlaveID]:.4f} rad, MOS={m.getTempMos():.0f}C")

    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，立即安全失能...")
    except Exception as exc:
        print(f"\n[ERROR] 异常触发安全急停: {exc}")
    finally:
        safe_disable_all(ctrl, motors)
        print("[INFO] 全部电机已失能并关闭串口。")


if __name__ == "__main__":
    main()
