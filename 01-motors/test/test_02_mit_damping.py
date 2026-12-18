#!/usr/bin/env python3
"""
Step 2（MIT 首次上电安全测试：零力 -> 柔和阻尼）：
将选定电机切到 MIT 模式并使能，先运行零力 (kp=0, kd=0)，再运行柔和阻尼
(DM4310/P 默认 kd=0.5，DM3507 默认 kd=0.2)，手掰即可确认 MIT 生效且无异常。

用法示例（默认双路 USB2CANFD_D）：
    python3 01-motors/test/test_02_mit_damping.py --motor 33
    python3 01-motors/test/test_02_mit_damping.py --motor all --kd 0.5
    python3 01-motors/test/test_02_mit_damping.py --motor all --channel 0
"""

from __future__ import annotations

import argparse
import time

from _common import (
    Control_Type,
    add_bus_args,
    create_test_motors,
    describe_bus,
    format_err,
    open_controller,
    render_table,
    resolve_motor_gains,
    safe_disable_all,
    send_mit_all,
)


def run_phase(ctrl, entries, name: str, kd: float, kd_3507: float | None, duration: float, rate_hz: float) -> None:
    eff_3507 = 0.0 if kd == 0.0 else (min(kd, 0.2) if kd_3507 is None else kd_3507)
    print(f"\n>>> 进入阶段 [{name}] | 持续 {duration:.1f}s | 目标频率 {rate_hz:.0f} Hz (Ctrl+C 随时急停)")
    period = 1.0 / rate_hz
    t0 = time.monotonic()
    last_print = -1.0

    while True:
        loop_start = time.monotonic()
        kd_map = {}
        cmds = []
        for e in entries:
            _, m_kd = (0.0, 0.0) if kd == 0.0 else resolve_motor_gains(e.motor, 0.0, kd, 0.0, eff_3507)
            kd_map[(e.channel, e.motor.SlaveID)] = m_kd
            cmds.append((e.motor, 0.0, m_kd, 0.0, 0.0, 0.0))
        send_mit_all(ctrl, cmds)
        ctrl.recv()

        now = time.monotonic()
        elapsed = now - t0
        if now - last_print >= 0.5:
            last_print = now
            rows = []
            for e in entries:
                m = e.motor
                rows.append([
                    e.ch_label,
                    e.id_pair,
                    e.joint_name,
                    e.model_name,
                    "0.00",
                    f"{kd_map[(e.channel, m.SlaveID)]:.2f}",
                    f"{m.getPosition():+8.4f}",
                    f"{m.getVelocity():+7.3f}",
                    f"{m.getTorque():+6.3f}",
                    f"{m.getTempMos():2.0f}/{m.getTempRotor():2.0f}C",
                    format_err(m.getError(), m.SlaveID),
                ])
            print(f"\n[t = {elapsed:5.2f}s] {name}")
            print(
                render_table(
                    headers=["CH", "TX/RX", "关节名", "型号", "Kp", "Kd", "q(rad)", "dq(rad/s)", "tau(Nm)", "MOS/线圈", "状态"],
                    rows=rows,
                    aligns=["left", "left", "left", "left", "right", "right", "right", "right", "right", "right", "left"],
                    group_seps={4, 6, 9},
                )
            )

        for e in entries:
            m = e.motor
            if m.getError() >= 0x8:
                raise RuntimeError(f"{e.label} 触发硬件错误: {format_err(m.getError(), m.SlaveID)}")
            if m.getTempMos() > 70.0 or m.getTempRotor() > 80.0:
                raise RuntimeError(f"{e.label} 温度超限: MOS={m.getTempMos()}C Rotor={m.getTempRotor()}C")

        if elapsed >= duration:
            break
        remain = period - (time.monotonic() - loop_start)
        if remain > 0:
            time.sleep(remain)


def main() -> None:
    parser = argparse.ArgumentParser(description="MIT 零力 + 柔和阻尼安全测试（默认双路 USB2CANFD）")
    add_bus_args(parser)
    parser.add_argument(
        "--motor",
        default="all",
        help="电机选择：11/12/33/both/all/leg_l/leg_r/legs/arm_l/arm_r/head/upper/full 或逗号列表 (默认 all)",
    )
    parser.add_argument("--kd", type=float, default=0.5, help="DM4310/P 阻尼阶段 Kd (建议 0.2~1.0)")
    parser.add_argument("--kd-3507", type=float, default=None, help="DM3507 独立阻尼 Kd (默认 min(kd, 0.2))")
    parser.add_argument("--zero-sec", type=float, default=3.0, help="零力阶段时长 (秒)")
    parser.add_argument("--damp-sec", type=float, default=8.0, help="阻尼阶段时长 (秒)")
    parser.add_argument("--rate", type=float, default=200.0, help="MIT 下发频率 Hz (默认 200)")
    args = parser.parse_args()

    if not (0.0 <= args.kd <= 3.0):
        raise SystemExit("安全保护：测试脚本限制 --kd 在 [0.0, 3.0] 范围内")
    if args.kd_3507 is not None and not (0.0 <= args.kd_3507 <= 1.5):
        raise SystemExit("安全保护：测试脚本限制 --kd-3507 在 [0.0, 1.5] 范围内")

    entries = create_test_motors(args.motor, channel=args.channel)
    print(f"[INFO] 总线: {describe_bus(args, entries)} | 电机数: {len(entries)} | 频率: {args.rate:.0f} Hz")
    ctrl = open_controller(args, entries)

    try:
        # 1. 先全部切换为 MIT 模式
        for e in entries:
            if not ctrl.switchControlMode(e.motor, Control_Type.MIT):
                raise RuntimeError(f"{e.label} 切换 MIT 模式失败，中止使能")

        # 2. 再统一使能并打印初始化表
        init_rows = []
        eff_3507 = min(args.kd, 0.2) if args.kd_3507 is None else args.kd_3507
        for e in entries:
            ctrl.enable(e.motor)
            _, mkd = resolve_motor_gains(e.motor, 0.0, args.kd, 0.0, eff_3507)
            init_rows.append([
                e.ch_label,
                e.id_pair,
                e.joint_name,
                e.model_name,
                "MIT",
                f"{mkd:.2f}",
                f"{e.motor.getPosition():+8.4f}",
                format_err(e.motor.getError(), e.motor.SlaveID),
            ])
        print("\n=== 电机使能与阻尼配置 ===")
        print(
            render_table(
                headers=["CH", "TX/RX", "关节名", "型号", "模式", "阻尼Kd", "初始q(rad)", "状态"],
                rows=init_rows,
                aligns=["left", "left", "left", "left", "left", "right", "right", "left"],
                group_seps={4, 6},
            )
        )

        if args.zero_sec > 0:
            run_phase(ctrl, entries, "ZERO_FORCE 零力", 0.0, 0.0, args.zero_sec, args.rate)
        if args.damp_sec > 0:
            run_phase(ctrl, entries, "DAMPING 柔和阻尼", args.kd, args.kd_3507, args.damp_sec, args.rate)
        print("\n[OK] 零力与阻尼测试完成。")
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，立即安全失能...")
    except Exception as exc:
        print(f"\n[ERROR] 异常触发安全保护: {exc}")
    finally:
        safe_disable_all(ctrl, entries)
        print("[INFO] 全部电机已失能并关闭总线连接。")


if __name__ == "__main__":
    main()
