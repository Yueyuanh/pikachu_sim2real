#!/usr/bin/env python3
"""
Step 3（MIT 小幅正弦位置跟踪测试）：
以电机当前上电位置 q0 为中心（防止上电归零猛跳！），
先 0.5s 平滑抬升 Kp，再跟踪小幅低频正弦轨迹 q_des(t) = q0 + amp * sin(2*pi*freq*t)，
实时按「通道/电机标识 | 位置跟踪(des/meas/err) | 速度与力矩 | 温度与状态」表格监控，结束后输出汇总表。

用法示例（默认双路 USB2CANFD_D）：
    python3 01-motors/test/test_03_mit_sine.py --motor 11 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
    python3 01-motors/test/test_03_mit_sine.py --motor 33 --amp 0.3 --freq 0.5
    python3 01-motors/test/test_03_mit_sine.py --motor all --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
    python3 01-motors/test/test_03_mit_sine.py --motor all --channel 0 --amp 0.3 --freq 0.5
"""

from __future__ import annotations

import argparse
import math
import time

from _common import (
    Control_Type,
    add_bus_args,
    create_test_motors,
    describe_bus,
    format_err,
    open_controller,
    refresh_all,
    render_table,
    resolve_motor_gains,
    safe_disable_all,
    send_mit_all,
)


def main() -> None:
    parser = argparse.ArgumentParser(description="MIT 小幅低频正弦跟踪测试（基于当前位置 q0，默认双路 USB2CANFD）")
    add_bus_args(parser)
    parser.add_argument(
        "--motor",
        default="all",
        help="电机选择：11/12/33/both/all/leg_l/leg_r/legs/arm_l/arm_r/head/upper/full 或逗号列表 (默认 all)",
    )
    parser.add_argument("--amp", type=float, default=0.3, help="正弦幅值 rad (默认 0.3 rad ≈ 17°，安全上限 1.2)")
    parser.add_argument("--freq", type=float, default=0.5, help="正弦频率 Hz (默认 0.5 Hz，安全上限 2.0)")
    parser.add_argument("--kp", type=float, default=8.0, help="DM4310/P MIT Kp (默认 8.0，测试上限 40.0)")
    parser.add_argument("--kd", type=float, default=0.8, help="DM4310/P MIT Kd (默认 0.8，测试上限 3.0)")
    parser.add_argument("--kp-3507", type=float, default=None, help="DM3507 独立 Kp (默认 min(kp, 4.0)，测试上限 20.0)")
    parser.add_argument("--kd-3507", type=float, default=None, help="DM3507 独立 Kd (默认 min(kd, 0.3)，测试上限 1.5)")
    parser.add_argument("--duration", type=float, default=10.0, help="正弦跟踪持续时间 秒")
    parser.add_argument("--rate", type=float, default=200.0, help="控制频率 Hz (默认 200)")
    parser.add_argument("--max-err", type=float, default=0.8, help="跟踪误差保护阈值 rad (默认 0.8)")
    parser.add_argument("--no-ff-vel", action="store_true", help="关闭期望速度前馈 dq_des（默认开启）")
    args = parser.parse_args()

    if not (0.0 <= args.amp <= 1.2):
        raise SystemExit("安全保护：--amp 必须在 [0.0, 1.2] rad 内")
    if not (0.05 <= args.freq <= 2.0):
        raise SystemExit("安全保护：--freq 必须在 [0.05, 2.0] Hz 内")
    if not (0.0 <= args.kp <= 40.0):
        raise SystemExit("安全保护：--kp 必须在 [0.0, 40.0] 内")
    if not (0.05 <= args.kd <= 3.0):
        raise SystemExit("安全保护：--kd 必须在 [0.05, 3.0] 内")
    if args.kp_3507 is not None and not (0.0 <= args.kp_3507 <= 20.0):
        raise SystemExit("安全保护：--kp-3507 必须在 [0.0, 20.0] 内")
    if args.kd_3507 is not None and not (0.02 <= args.kd_3507 <= 1.5):
        raise SystemExit("安全保护：--kd-3507 必须在 [0.02, 1.5] 内")

    entries = create_test_motors(args.motor, channel=args.channel)
    gains_map = {
        (e.channel, e.motor.SlaveID): resolve_motor_gains(e.motor, args.kp, args.kd, args.kp_3507, args.kd_3507)
        for e in entries
    }
    print(
        f"[INFO] 总线: {describe_bus(args, entries)} | 电机数: {len(entries)} | "
        f"轨迹: amp={args.amp:.2f} rad, freq={args.freq:.2f} Hz, rate={args.rate:.0f} Hz, "
        f"前馈速度={'关' if args.no_ff_vel else '开'}"
    )
    ctrl = open_controller(args, entries)

    try:
        # 1. 先统一切换 MIT 模式
        for e in entries:
            if not ctrl.switchControlMode(e.motor, Control_Type.MIT):
                raise RuntimeError(f"{e.label} 切换 MIT 模式失败")

        # 2. 再统一刷新初始位置（带重试）
        for _ in range(5):
            pending = [e for e in entries if e.motor.rx_count == 0]
            if not pending:
                break
            refresh_all(ctrl, pending)
            time.sleep(0.015)
            ctrl.recv()

        q0_map = {}
        init_rows = []
        for e in entries:
            m = e.motor
            key = (e.channel, m.SlaveID)
            if m.rx_count == 0:
                raise RuntimeError(f"{e.label} 未收到初始位置反馈，中止使能")
            ctrl.enable(m)
            q0_map[key] = m.getPosition()
            mkp, mkd = gains_map[key]
            pmax, vmax, tmax = ctrl.Limit_Param[int(m.MotorType)]
            init_rows.append([
                e.ch_label,
                e.id_pair,
                e.joint_name,
                e.model_name,
                f"{pmax:g}/{vmax:g}/{tmax:g}",
                f"{mkp:.1f}",
                f"{mkd:.2f}",
                f"{q0_map[key]:+8.4f}",
                format_err(m.getError(), m.SlaveID),
            ])

        print("\n=== [1/3] 电机参数与初始零点 ===")
        print(
            render_table(
                headers=["CH", "TX/RX", "关节名", "型号", "量程(P/V/T)", "Kp", "Kd", "基准q0(rad)", "状态"],
                rows=init_rows,
                aligns=["left", "left", "left", "left", "right", "right", "right", "right", "left"],
                group_seps={4, 7},
            )
        )

        period = 1.0 / args.rate
        ramp_sec = 0.5
        omega = 2.0 * math.pi * args.freq

        # 3. 0.5s 平滑建立刚度
        print(f"\n>>> [2/3] 平滑建立刚度 ({ramp_sec:.1f}s)...")
        t_ramp = time.monotonic()
        while True:
            loop_s = time.monotonic()
            alpha = min(1.0, (loop_s - t_ramp) / ramp_sec)
            cmds = []
            for e in entries:
                m = e.motor
                key = (e.channel, m.SlaveID)
                mkp, mkd = gains_map[key]
                cmds.append((m, mkp * alpha, mkd, q0_map[key], 0.0, 0.0))
            send_mit_all(ctrl, cmds)
            ctrl.recv()
            if alpha >= 1.0:
                break
            rem = period - (time.monotonic() - loop_s)
            if rem > 0:
                time.sleep(rem)

        # 4. 正式正弦跟踪
        print(f">>> [3/3] MIT 正弦跟踪 ({args.duration:.1f}s，每 0.5s 刷新表格，Ctrl+C 随时急停)...")
        t0 = time.monotonic()
        last_print = -1.0
        err_sq_sum = {(e.channel, e.motor.SlaveID): 0.0 for e in entries}
        err_max = {(e.channel, e.motor.SlaveID): 0.0 for e in entries}
        tau_max_obs = {(e.channel, e.motor.SlaveID): 0.0 for e in entries}
        steps = 0

        while True:
            loop_s = time.monotonic()
            t = loop_s - t0
            if t >= args.duration:
                break

            q_offset = args.amp * math.sin(omega * t)
            dq_des = 0.0 if args.no_ff_vel else (args.amp * omega * math.cos(omega * t))

            cmds = []
            for e in entries:
                m = e.motor
                key = (e.channel, m.SlaveID)
                mkp, mkd = gains_map[key]
                q_des = q0_map[key] + q_offset
                cmds.append((m, mkp, mkd, q_des, dq_des, 0.0))
            send_mit_all(ctrl, cmds)
            ctrl.recv()
            steps += 1

            for e in entries:
                m = e.motor
                key = (e.channel, m.SlaveID)
                q_des = q0_map[key] + q_offset
                err = q_des - m.getPosition()
                err_sq_sum[key] += err * err
                err_max[key] = max(err_max[key], abs(err))
                tau_max_obs[key] = max(tau_max_obs[key], abs(m.getTorque()))

                if abs(err) > args.max_err:
                    raise RuntimeError(f"{e.label} 跟踪误差超限: |{err:+.3f}| > {args.max_err} rad")
                if m.getError() >= 0x8:
                    raise RuntimeError(f"{e.label} 硬件报错: {format_err(m.getError(), m.SlaveID)}")
                if m.getTempMos() > 70.0 or m.getTempRotor() > 80.0:
                    raise RuntimeError(f"{e.label} 温度超限: MOS={m.getTempMos()}C Rotor={m.getTempRotor()}C")
                if m.getAgeMs() > 100.0:
                    raise RuntimeError(f"{e.label} 通信超时: {m.getAgeMs():.1f} ms 未收到反馈")

            if loop_s - last_print >= 0.5:
                last_print = loop_s
                live_rows = []
                for e in entries:
                    m = e.motor
                    key = (e.channel, m.SlaveID)
                    q_des = q0_map[key] + q_offset
                    err = q_des - m.getPosition()
                    live_rows.append([
                        e.ch_label,
                        e.id_pair,
                        e.joint_name,
                        e.model_name,
                        f"{q_des:+8.4f}",
                        f"{m.getPosition():+8.4f}",
                        f"{err:+8.4f}",
                        f"{m.getVelocity():+7.3f}",
                        f"{m.getTorque():+6.3f}",
                        f"{m.getTempMos():2.0f}/{m.getTempRotor():2.0f}C",
                        format_err(m.getError(), m.SlaveID),
                    ])
                print(f"\n[t = {t:5.2f}s / {args.duration:.1f}s] MIT 正弦跟踪实时反馈")
                print(
                    render_table(
                        headers=["CH", "TX/RX", "关节名", "型号", "q_des", "q_meas", "err(rad)", "dq(rad/s)", "tau(Nm)", "MOS/线圈", "状态"],
                        rows=live_rows,
                        aligns=["left", "left", "left", "left", "right", "right", "right", "right", "right", "right", "left"],
                        group_seps={4, 7, 9},
                    )
                )

            rem = period - (time.monotonic() - loop_s)
            if rem > 0:
                time.sleep(rem)

        actual_hz = steps / max(time.monotonic() - t0, 1e-6)
        sum_rows = []
        for e in entries:
            m = e.motor
            key = (e.channel, m.SlaveID)
            mkp, mkd = gains_map[key]
            rmse = math.sqrt(err_sq_sum[key] / max(steps, 1))
            sum_rows.append([
                e.ch_label,
                e.id_pair,
                e.joint_name,
                e.model_name,
                f"{mkp:.1f}/{mkd:.2f}",
                f"{rmse:.4f}",
                f"{err_max[key]:.4f}",
                f"{tau_max_obs[key]:.3f}",
                f"{m.getTempMos():2.0f}/{m.getTempRotor():2.0f}C",
            ])
        print(f"\n=== 测试汇总 | 实测循环频率: {actual_hz:.1f} Hz ({steps} 步) ===")
        print(
            render_table(
                headers=["CH", "TX/RX", "关节名", "型号", "Kp/Kd", "RMSE(rad)", "Max|err|", "Peak|tau|", "终温(M/R)"],
                rows=sum_rows,
                aligns=["left", "left", "left", "left", "right", "right", "right", "right", "right"],
                group_seps={4, 5, 8},
            )
        )

    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，立即安全失能...")
    except Exception as exc:
        print(f"\n[ERROR] 异常触发安全急停: {exc}")
    finally:
        safe_disable_all(ctrl, entries)
        print("[INFO] 全部电机已失能并关闭总线连接。")


if __name__ == "__main__":
    main()
