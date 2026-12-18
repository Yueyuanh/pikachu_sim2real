#!/usr/bin/env python3
"""L1 只读安全巡检与零点健康检查工具（全程 0xFD 无力矩，绝不使能电机）。

用途：
  1. 每次给机器人上电后，运行本脚本检查目标关节的通信、固件量程 (PMAX/VMAX/TMAX)、
     温度、错误码、以及按当前标定参数换算出的 URDF 关节角是否落在合理物理范围内。
  2. 可使用 --mock-sim 在无真机时预览输出格式与检查逻辑。

示例：
  python3 02-real2sim-pace/calibration/verify_calibration.py --group legs_10
  python3 02-real2sim-pace/calibration/verify_calibration.py --joints left_hip_pitch,left_hip_roll --bus-mode single_adapter
  python3 02-real2sim-pace/calibration/verify_calibration.py --group legs_10 --mock-sim
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import unicodedata

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import CALIBRATION_PATH, JointRecord, load_pace_config  # noqa: E402
from common.hardware_io import BaseRigInterface, DMCanFDRig, MockOfflineRig  # noqa: E402
from common.kinematics_map import check_boot_zero_sanity, check_coupled_interference  # noqa: E402
from common.safety_guard import describe_motor_err, is_hardware_fault  # noqa: E402


def _disp_w(text: str) -> int:
    return sum(2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1 for ch in text)


def _pad(text: str, width: int, align: str = "left") -> str:
    pad = max(0, width - _disp_w(text))
    if align == "right":
        return " " * pad + text
    if align == "center":
        left = pad // 2
        return " " * left + text + " " * (pad - left)
    return text + " " * pad


def render_table(headers: list[str], rows: list[list[str]], aligns: list[str] | None = None) -> str:
    aligns = aligns or ["left"] * len(headers)
    widths = [_disp_w(h) for h in headers]
    for r in rows:
        for i, cell in enumerate(r):
            widths[i] = max(widths[i], _disp_w(cell))
    lines = ["  ".join(_pad(h, widths[i], aligns[i]) for i, h in enumerate(headers))]
    lines.append("-" * _disp_w(lines[0]))
    for r in rows:
        lines.append("  ".join(_pad(c, widths[i], aligns[i]) for i, c in enumerate(r)))
    return "\n".join(lines)


def run_verification(
    joints: list[JointRecord],
    rig: BaseRigInterface,
    *,
    check_registers: bool = True,
    boot_margin_deg: float = 8.0,
) -> tuple[bool, list[str]]:
    """Run read-only verification on `joints` and return (all_passed, issues)."""
    fb_map = rig.refresh_all(wait_ms=4.0)
    issues: list[str] = []
    q_robot_map: dict[str, float] = {}

    headers = [
        "关节",
        "ID",
        "型号",
        "方向",
        "零偏(°)",
        "电机原始(°)",
        "URDF角(°)",
        "安全范围(°)",
        "状态",
        "MOS/转子°C",
        "标定",
    ]
    aligns = ["left", "center", "left", "center", "right", "right", "right", "center", "left", "center", "center"]
    rows: list[list[str]] = []

    for j in joints:
        fb = fb_map.get(j.name)
        cal = j.calibration
        cal_badge = "✅已验" if cal.is_verified else "❌未标"
        if not cal.is_verified:
            issues.append(f"{j.name} [{j.id_label}]: 尚未完成方向/零点标定确认 (verified=false)")

        if fb is None or fb.age_ms > 500.0:
            rows.append([
                j.name,
                j.id_label,
                j.actuator,
                f"{cal.direction:+d}",
                f"{math.degrees(cal.motor_zero_rad):+.2f}",
                "无回包",
                "-",
                f"[{j.safe_range_deg[0]:+.0f},{j.safe_range_deg[1]:+.0f}]",
                "离线",
                "-",
                cal_badge,
            ])
            issues.append(f"{j.name} [{j.id_label}]: 无 CAN 反馈回包（请检查供电/接线/ID/通道）")
            continue

        q_robot_map[j.name] = fb.q_robot
        err_str = describe_motor_err(fb.err, j.tx_id or 0)
        if is_hardware_fault(fb.err):
            issues.append(f"{j.name} [{j.id_label}]: 存在硬件故障 {err_str}")

        if check_registers and j.is_dm_motor and j.mit_limits is not None:
            regs = rig.read_registers(j.name)
            pmax, vmax, tmax = regs.get("PMAX"), regs.get("VMAX"), regs.get("TMAX")
            if pmax is not None and abs(float(pmax) - j.mit_limits.p_max) > 0.05:
                issues.append(
                    f"{j.name}: 固件 PMAX={pmax:.3f} != SSOT {j.mit_limits.p_max:.3f} (严禁混用 3507/4310 量程!)"
                )
            if vmax is not None and abs(float(vmax) - j.mit_limits.v_max) > 0.2:
                issues.append(f"{j.name}: 固件 VMAX={vmax:.2f} != SSOT {j.mit_limits.v_max:.2f}")
            if tmax is not None and abs(float(tmax) - j.mit_limits.t_max) > 0.2:
                issues.append(f"{j.name}: 固件 TMAX={tmax:.2f} != SSOT {j.mit_limits.t_max:.2f}")

        rows.append([
            j.name,
            j.id_label,
            j.actuator,
            f"{cal.direction:+d}",
            f"{math.degrees(cal.motor_zero_rad):+.2f}",
            f"{math.degrees(fb.q_motor):+.2f}",
            f"{math.degrees(fb.q_robot):+.2f}",
            f"[{j.safe_range_deg[0]:+.0f},{j.safe_range_deg[1]:+.0f}]",
            err_str,
            f"{fb.t_mos:.0f}/{fb.t_rotor:.0f}",
            cal_badge,
        ])

    print("\n=== Pikachu V038 L1 只读健康巡检 & 零点标定状态总表 ===")
    print(render_table(headers, rows, aligns))

    issues.extend(check_boot_zero_sanity(q_robot_map, joints, margin_deg=boot_margin_deg))
    issues.extend(check_coupled_interference(q_robot_map))

    if issues:
        print(f"\n⚠️ 检测到 {len(issues)} 项阻塞/告警（禁止上电使能）：")
        for idx, msg in enumerate(issues, 1):
            print(f"  {idx}. {msg}")
        return False, issues
    print("\n✅ 全部只读检查通过：通信正常、量程一致、方向与零点已标定、开机姿态无越界/干涉。")
    return True, []


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pikachu V038 L1 只读巡检与零点健康检查（绝不使能电机）")
    p.add_argument("--group", type=str, default="legs_10", help="关节组 (leg_l/leg_r/arm_l/arm_r/head_dm/legs_10/arms_head_10/dm_20)")
    p.add_argument("--joints", nargs="+", default=None, help="指定单个或多个关节名/CAN ID，如 left_hip_pitch 0x12")
    p.add_argument("--calibration", type=Path, default=CALIBRATION_PATH, help="标定文件路径")
    p.add_argument("--bus-mode", choices=("auto", "dual_adapter", "single_adapter"), default="auto")
    p.add_argument("--channel", type=int, default=None, help="覆盖 CAN 通道号 (0 或 1)")
    p.add_argument("--serial", type=str, default=None, help="覆盖 USB2CANFD_D 序列号")
    p.add_argument("--skip-regs", action="store_true", help="跳过寄存器 PMAX/VMAX/TMAX 读取")
    p.add_argument("--mock-sim", action="store_true", help="使用离线物理模拟台架（不连接真机）")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    cfg = load_pace_config(calibration_path=args.calibration)
    joints = cfg.resolve_joints(group=args.group, joints=args.joints, dm_only=True)
    if not joints:
        print("未匹配到任何达妙电机关节。")
        return 2

    if args.mock_sim:
        rig: BaseRigInterface = MockOfflineRig(joints)
    else:
        rig = DMCanFDRig(
            cfg,
            joints,
            bus_mode=args.bus_mode,
            channel_override=args.channel,
            serial_override=args.serial,
        )

    with rig:
        passed, _ = run_verification(
            joints,
            rig,
            check_registers=not args.skip_regs,
            boot_margin_deg=float(cfg.safety.get("boot_zero_margin_deg", 8.0)),
        )
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
