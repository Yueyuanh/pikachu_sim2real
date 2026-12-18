#!/usr/bin/env python3
"""Pikachu V038 交互式安全零点、限位偏置与方向标定工具（L1 必做步骤）。

安全原则：
  1. 方向测定与限位卡零点全程在【0xFD 失能无力矩】状态下由人工轻掰完成，绝不盲目上电！
  2. 支持三种标定法：
     - [1] 单限位卡零点法（推荐）：手掰测方向 -> 轻抵机械硬限位 -> 可选写 0xFE -> 自动按 URDF 限位角算出 motor_zero_rad 偏置
     - [2] 双限位自动法（最准）：依次轻抵下限位与上限位，自动同时解算 direction + motor_zero_rad + 实测总行程误差
     - [3] 工装/直尺零位法：手掰测方向 -> 对准 URDF 0°（或已知工装角） -> 自动算出偏置
  3. 标定后实时打印换算后的 URDF 角度（供手掰核对 0° 与正负方向），可选单关节 ±5° 微幅点动复核。
  4. 自动保存至 02-real2sim-pace/configs/joint_calibration.yaml，并支持 --sync-topology 同步至 configs/robot_topology.yaml。

示例：
  # 标定单颗左膝关节（推荐先单颗练手）
  python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints left_knee

  # 按单肢体依次标定左腿 5 关节
  python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --group leg_l --sync-topology

  # 离线模拟演练全流程（不连接真机）
  python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints left_knee --mock-sim
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import math
from pathlib import Path
import sys
import time
from typing import Callable

import numpy as np

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import (  # noqa: E402
    CALIBRATION_PATH,
    JointRecord,
    load_pace_config,
    save_calibration_file,
    sync_calibration_to_topology,
)
from common.hardware_io import BaseRigInterface, DMCanFDRig, MockOfflineRig  # noqa: E402
from common.kinematics_map import (  # noqa: E402
    compute_calibration_from_dual_stops,
    compute_motor_zero_from_stop,
    motor_to_robot,
)
from common.safety_guard import describe_motor_err, is_hardware_fault  # noqa: E402


def sample_motor_angle(
    rig: BaseRigInterface,
    joint_name: str,
    *,
    samples: int = 15,
    delay_s: float = 0.008,
) -> tuple[float, float]:
    """Read averaged raw motor angle [rad] and std [rad] while disabled."""
    vals: list[float] = []
    for _ in range(max(1, samples)):
        fb_map = rig.refresh_all(wait_ms=2.0)
        fb = fb_map.get(joint_name)
        if fb is not None:
            if is_hardware_fault(fb.err):
                raise RuntimeError(
                    f"关节 {joint_name} 存在硬件故障 {describe_motor_err(fb.err)}，中止采样！"
                )
            vals.append(fb.q_motor)
        if delay_s > 0:
            time.sleep(delay_s)
    if not vals:
        raise RuntimeError(f"关节 {joint_name} 未收到任何 CAN 反馈帧，请检查连线/供电/ID。")
    arr = np.asarray(vals, dtype=np.float64)
    return float(np.mean(arr)), float(np.std(arr))


def _prompt_float(prompt_text: str, default: float, input_fn: Callable[[str], str]) -> float:
    raw = input_fn(f"{prompt_text} [默认 {default:+.2f}]: ").strip()
    if not raw:
        return default
    return float(raw)


def _calibrate_direction_by_hand(
    rig: BaseRigInterface,
    j: JointRecord,
    input_fn: Callable[[str], str],
    *,
    mock_rig: MockOfflineRig | None = None,
) -> int:
    """Measure motor direction (+1/-1) with ZERO motor torque by moving along URDF +axis."""
    print(f"\n  [步骤 A · 无力矩手掰测方向] {j.name} ({j.mjcf_name})")
    print(f"    URDF 旋转轴 axis = {j.xml_axis}")
    print(f"    URDF 正方向 (+) 物理动作：{j.positive_motion_zh}")
    input_fn("    1) 请先让关节停留在中间自由位置，手稳住后按 [回车] 记录起点...")
    q0, std0 = sample_motor_angle(rig, j.name, samples=10, delay_s=0.005)
    print(f"       起点电机原始角 q_motor_0 = {math.degrees(q0):+.2f}° (抖动 ±{math.degrees(std0):.2f}°)")

    if mock_rig is not None:
        # Simulate user moving joint +15 deg along URDF positive axis
        mock_rig.set_physical_pose(j.name, mock_rig.phys[j.name].q_robot + math.radians(15.0))
        print("       [Mock] 已模拟手掰沿 URDF 正方向移动 +15.0°")
    else:
        input_fn(
            f"    2) 请轻柔手掰该关节沿【{j.positive_motion_zh}】移动约 10°~20°，保持不动后按 [回车]..."
        )
    q1, std1 = sample_motor_angle(rig, j.name, samples=10, delay_s=0.005)
    delta = q1 - q0
    print(
        f"       终点电机原始角 q_motor_1 = {math.degrees(q1):+.2f}° "
        f"(变化 Δq_motor = {math.degrees(delta):+.2f}°)"
    )
    if abs(delta) < math.radians(3.0):
        raise RuntimeError(
            f"电机角度变化过小 ({math.degrees(delta):+.2f}° < 3°)，无法可靠判定方向，请确认掰对了关节！"
        )
    direction = 1 if delta > 0.0 else -1
    print(f"    => 自动判定 direction = {direction:+d}")
    return direction


def _live_readout_check(
    rig: BaseRigInterface,
    j: JointRecord,
    *,
    duration_s: float = 3.0,
) -> None:
    """Show converted URDF angle continuously for visual sanity check."""
    print(
        f"\n  [步骤 C · 实时读数核对 ({duration_s:.1f}s，全程失能)] "
        f"请轻掰关节到 URDF 0° 或安全范围两端，目视核对屏幕角度是否与物理一致："
    )
    t_end = time.monotonic() + duration_s
    while time.monotonic() < t_end:
        fb = rig.refresh_all(wait_ms=2.0).get(j.name)
        if fb is not None:
            qr, _, _ = motor_to_robot(fb.q_motor, fb.dq_motor, fb.tau_motor, j.calibration)
            print(
                f"\r       q_motor={math.degrees(fb.q_motor):+7.2f}°  -->  "
                f"q_robot(URDF)={math.degrees(qr):+7.2f}°   "
                f"(安全框 [{j.safe_range_deg[0]:+.0f}°, {j.safe_range_deg[1]:+.0f}°])   ",
                end="",
                flush=True,
            )
        time.sleep(0.08)
    print()


def _optional_gentle_jog(
    rig: BaseRigInterface,
    j: JointRecord,
    input_fn: Callable[[str], str],
    *,
    jog_deg: float = 5.0,
) -> bool:
    """Optional single-joint ±5° ultra-gentle jog verification after hand calibration."""
    ans = input_fn(
        f"\n  [可选 · 单关节微幅点动复核 (±{jog_deg:.0f}°)] "
        f"是否短暂使能 {j.name} 验证正方向点动？输入 YES 确认，其他键跳过: "
    ).strip()
    if ans != "YES":
        return True

    fb0 = rig.refresh_all(wait_ms=3.0).get(j.name)
    if fb0 is None:
        print("    ❌ 未读到当前角度，取消点动。")
        return False
    q_start = fb0.q_robot
    lo, hi = j.safe_range_rad
    jog_rad = math.radians(jog_deg)
    # Pick safe jog direction inside safe_range
    if q_start + jog_rad <= hi:
        q_target = q_start + jog_rad
        dir_label = f"正向 (+{jog_deg:.1f}° · {j.positive_motion_zh})"
    elif q_start - jog_rad >= lo:
        q_target = q_start - jog_rad
        dir_label = f"负向 (-{jog_deg:.1f}° · 与正方向相反)"
    else:
        print("    ⚠️ 当前位置过于贴近双侧安全边界，跳过点动。")
        return True

    kp = min(j.test_kp * 0.5, 5.0)
    kd = max(j.test_kd * 0.8, 0.4)
    print(f"    使能单关节 {j.name} (kp={kp:.1f}, kd={kd:.1f})：平滑移动 {dir_label} 然后回原位...")
    rig.switch_mit_mode([j.name])
    rig.enable_joints([j.name])
    try:
        dt = 0.01
        steps = 80
        # Move out then back
        for seg_start, seg_end in ((q_start, q_target), (q_target, q_start)):
            for k in range(steps):
                alpha = 0.5 * (1.0 - math.cos(math.pi * k / (steps - 1)))
                q_cmd = seg_start + alpha * (seg_end - seg_start)
                fb_map = rig.send_mit_robot({j.name: (kp, kd, q_cmd, 0.0, 0.0)}, wait_ms=2.0)
                fb = fb_map.get(j.name)
                if fb is not None and abs(fb.q_robot - q_cmd) > math.radians(15.0):
                    raise RuntimeError(
                        f"点动跟踪误差超过 15° (目标 {math.degrees(q_cmd):+.1f}°, 实测 {math.degrees(fb.q_robot):+.1f}°)，疑似方向反号！"
                    )
                time.sleep(dt)
    finally:
        rig.disable_all(repeats=3)

    ok = input_fn(f"    目视确认运动方向与【{dir_label}】完全一致吗？[y/N]: ").strip().lower()
    return ok in ("y", "yes")


def calibrate_one_joint(
    rig: BaseRigInterface,
    j: JointRecord,
    *,
    mode: str | None = None,
    allow_write_hw_zero: bool = False,
    jog_verify: bool = False,
    input_fn: Callable[[str], str] = input,
    mock_rig: MockOfflineRig | None = None,
) -> bool:
    """Interactive calibration workflow for a single joint. Returns True if verified."""
    # Always ensure all motors are disabled first
    rig.disable_all(repeats=3)

    print("\n" + "=" * 78)
    print(f"标定关节：{j.name}  ({j.mjcf_name})  |  ID: {j.id_label}  |  型号: {j.actuator}")
    print(f"XML 范围: [{j.xml_range_deg[0]:+.1f}°, {j.xml_range_deg[1]:+.1f}°]  |  "
          f"STL 安全范围: [{j.safe_range_deg[0]:+.1f}°, {j.safe_range_deg[1]:+.1f}°]")
    print(f"URDF 正方向 (+): {j.positive_motion_zh}")
    print(f"标定建议 ({j.recommended_cal_method}): {j.cal_guide_zh}")
    print("=" * 78)

    chosen = mode
    if chosen is None:
        print("请选择标定模式：")
        print("  [1] single_stop  单限位卡零点 + 偏置法（推荐：有可靠单侧机械硬限位）")
        print("  [2] dual_stop    双限位自动解算方向与零偏（最准：小行程双向限位关节，如 hip_roll/yaw/knee/ankle）")
        print("  [3] fixture_zero 工装/直尺对准 URDF 0° 法（对称大行程关节，如 hip_pitch/arm_pitch/head_roll）")
        print("  [s] 跳过该关节")
        sel = input_fn("输入选项 [默认 1]: ").strip().lower() or "1"
        if sel == "s":
            return False
        chosen = {"1": "single_stop", "2": "dual_stop", "3": "fixture_zero"}.get(sel, sel)

    cal = j.calibration
    hw_zero_written = False

    if chosen == "dual_stop":
        urdf_lo_deg = _prompt_float("  输入下限位真实物理 URDF 角度 (°)", j.xml_range_deg[0], input_fn)
        urdf_hi_deg = _prompt_float("  输入上限位真实物理 URDF 角度 (°)", j.xml_range_deg[1], input_fn)

        if mock_rig is not None:
            mock_rig.set_physical_pose(j.name, math.radians(urdf_lo_deg))
            print(f"  [Mock] 模拟轻抵下限位 {urdf_lo_deg:+.1f}°")
        else:
            input_fn(f"  1) 请轻柔手掰至【下限位 ({urdf_lo_deg:+.1f}°)】抵稳，按 [回车] 采样...")
        m_lo, _ = sample_motor_angle(rig, j.name)
        print(f"     采样下限位电机角 = {math.degrees(m_lo):+.2f}°")

        if mock_rig is not None:
            mock_rig.set_physical_pose(j.name, math.radians(urdf_hi_deg))
            print(f"  [Mock] 模拟轻抵上限位 {urdf_hi_deg:+.1f}°")
        else:
            input_fn(f"  2) 请轻柔手掰至【上限位 ({urdf_hi_deg:+.1f}°)】抵稳，按 [回车] 采样...")
        m_hi, _ = sample_motor_angle(rig, j.name)
        print(f"     采样上限位电机角 = {math.degrees(m_hi):+.2f}°")

        res = compute_calibration_from_dual_stops(
            m_lo, m_hi, math.radians(urdf_lo_deg), math.radians(urdf_hi_deg)
        )
        print(
            f"\n  => 双限位解算结果：direction={res.direction:+d}, "
            f"motor_zero={math.degrees(res.motor_zero_rad):+.2f}° ({res.motor_zero_rad:+.6f} rad)"
        )
        print(
            f"     实测总行程={math.degrees(res.measured_span_rad):.2f}° vs "
            f"XML 行程={math.degrees(res.expected_span_rad):.2f}° "
            f"(差值 {math.degrees(res.span_error_rad):+.2f}°)"
        )
        if abs(math.degrees(res.span_error_rad)) > 5.0:
            print("     ⚠️ 警告：实测机械行程与 XML 偏差 > 5°！请核对真实物理限位角后再确认。")

        cal.direction = res.direction
        cal.calibration_mode = "dual_stop"
        cal.ref_stop_name = f"dual_stop_{urdf_lo_deg:+.1f}_to_{urdf_hi_deg:+.1f}deg"
        cal.ref_urdf_rad = math.radians(urdf_lo_deg)
        cal.motor_at_ref_rad = res.motor_at_low_rad
        cal.motor_zero_rad = res.motor_zero_rad
        cal.hardware_zero_written = False

    elif chosen in ("single_stop", "fixture_zero"):
        direction = _calibrate_direction_by_hand(rig, j, input_fn, mock_rig=mock_rig)
        default_ref_deg = 0.0 if chosen == "fixture_zero" else math.degrees(j.recommended_ref_urdf_rad)
        ref_deg = _prompt_float("  [步骤 B] 输入参考标定姿态的精确 URDF 角度 (°)", default_ref_deg, input_fn)
        ref_rad = math.radians(ref_deg)

        if mock_rig is not None:
            mock_rig.set_physical_pose(j.name, ref_rad)
            print(f"  [Mock] 模拟关节对准参考姿态 {ref_deg:+.2f}°")
        else:
            input_fn(
                f"  请将关节轻抵/对准【URDF = {ref_deg:+.2f}° 参考位】保持静止，按 [回车] 采样..."
            )

        if allow_write_hw_zero:
            wr = input_fn(
                "  是否向电机发送 0xFE 将当前物理位置设为电机内部 0 点？"
                "（默认 N：仅写软件偏置更安全；输入 ZERO 确认写入电机）: "
            ).strip()
            if wr == "ZERO":
                rig.set_zero_position(j.name)
                time.sleep(0.2)
                hw_zero_written = True
                print("  已发送 0xFE 写零点，正在回读确认...")

        m_ref, std_ref = sample_motor_angle(rig, j.name)
        if hw_zero_written and abs(m_ref) > math.radians(1.0):
            print(
                f"  ⚠️ 警告：写 0xFE 后回读电机角为 {math.degrees(m_ref):+.2f}°（非 0），"
                "将以实际回读值计算软件偏置以保安全。"
            )
        m_zero = compute_motor_zero_from_stop(m_ref, ref_rad, direction)
        print(
            f"\n  => 标定计算结果：direction={direction:+d}, q_motor_ref={math.degrees(m_ref):+.2f}° "
            f"(±{math.degrees(std_ref):.2f}°), ref_urdf={ref_deg:+.2f}°"
        )
        print(
            f"     算得 URDF 零位对应电机角 motor_zero_rad = {m_zero:+.6f} rad "
            f"({math.degrees(m_zero):+.2f}°)"
        )

        cal.direction = direction
        cal.calibration_mode = chosen
        cal.ref_stop_name = (
            f"stop_{ref_deg:+.1f}deg" if chosen == "single_stop" else f"fixture_{ref_deg:+.1f}deg"
        )
        cal.ref_urdf_rad = ref_rad
        cal.motor_at_ref_rad = m_ref
        cal.motor_zero_rad = m_zero
        cal.hardware_zero_written = hw_zero_written
    else:
        raise ValueError(f"不支持的标定模式: {chosen}")

    # Live readout verification while still disabled
    if mock_rig is None:
        _live_readout_check(rig, j, duration_s=3.0)
    else:
        # Verify round-trip at mock pose
        mock_rig.set_physical_pose(j.name, 0.0)
        fb0 = rig.refresh_all(wait_ms=0.0)[j.name]
        print(f"  [Mock 复核] 物理置 URDF 0.00° -> 换算读数 = {math.degrees(fb0.q_robot):+.2f}°")

    if jog_verify and not _optional_gentle_jog(rig, j, input_fn):
        print("  ❌ 微幅点动复核未通过，本关节不标记为 verified！")
        cal.verified_direction = False
        cal.verified_zero = False
        return False

    confirm = input_fn("  确认上述方向与零点偏置无误并锁定为已验证吗？[y/N]: ").strip().lower()
    if confirm in ("y", "yes"):
        cal.verified_direction = True
        cal.verified_zero = True
        cal.calibrated_at = datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S %z")
        print(f"  ✅ {j.name} 标定已锁定！")
        return True
    print(f"  ⚠️ 未确认锁定 {j.name}。")
    return False


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pikachu V038 安全方向与限位偏置零点标定工具")
    p.add_argument("--group", type=str, default=None, help="按组依次标定 (如 leg_l, leg_r, arm_l, arm_r, head_dm)")
    p.add_argument("--joints", nargs="+", default=None, help="指定单个或多个关节，如 left_knee right_knee")
    p.add_argument("--mode", choices=("single_stop", "dual_stop", "fixture_zero"), default=None, help="预设标定模式")
    p.add_argument("--allow-hw-zero", action="store_true", help="允许在限位处交互询问是否写入电机内部 0xFE 零点")
    p.add_argument("--jog-verify", action="store_true", help="标定后允许可选单关节 ±5° 微幅点动复核")
    p.add_argument("--sync-topology", action="store_true", help="将已验证的 direction 与 zero_offset_rad 同步回 configs/robot_topology.yaml")
    p.add_argument("--calibration", type=Path, default=CALIBRATION_PATH, help="标定输出 YAML 路径")
    p.add_argument("--bus-mode", choices=("auto", "dual_adapter", "single_adapter"), default="auto")
    p.add_argument("--channel", type=int, default=None)
    p.add_argument("--serial", type=str, default=None)
    p.add_argument("--mock-sim", action="store_true", help="使用离线物理模拟台架演练标定流程")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not args.group and not args.joints:
        print("请指定 --joints <关节名> 或 --group <组名>（推荐从单关节开始，例如 --joints left_knee）。")
        return 2

    cfg = load_pace_config(calibration_path=args.calibration)
    joints = cfg.resolve_joints(group=args.group, joints=args.joints, dm_only=True)
    if not joints:
        print("未匹配到任何达妙电机关节。")
        return 2

    mock_rig: MockOfflineRig | None = None
    if args.mock_sim:
        # Deliberately inject inverted direction & non-zero motor stop offset to prove calibration works
        mock_rig = MockOfflineRig(
            joints,
            override_true_dir={j.name: (-1 if idx % 2 else 1) for idx, j in enumerate(joints)},
            override_true_motor_zero={j.name: 0.42 for j in joints},
            noise_std_rad=0.0003,
        )
        rig: BaseRigInterface = mock_rig
    else:
        rig = DMCanFDRig(
            cfg,
            joints,
            bus_mode=args.bus_mode,
            channel_override=args.channel,
            serial_override=args.serial,
        )

    verified_count = 0
    with rig:
        rig.disable_all(repeats=3)
        for j in joints:
            try:
                ok = calibrate_one_joint(
                    rig,
                    j,
                    mode=args.mode,
                    allow_write_hw_zero=args.allow_hw_zero,
                    jog_verify=args.jog_verify,
                    mock_rig=mock_rig,
                )
                if ok:
                    verified_count += 1
                    save_calibration_file(cfg, calibration_path=args.calibration)
            except KeyboardInterrupt:
                print("\n用户中断，立即发送 3x 0xFD 失能并保存已完成标定。")
                rig.disable_all(repeats=3)
                break

    save_calibration_file(cfg, calibration_path=args.calibration)
    print(f"\n已保存标定档案至: {args.calibration}（本轮锁定 {verified_count}/{len(joints)} 个关节）")
    if args.sync_topology and not args.mock_sim:
        n = sync_calibration_to_topology(cfg)
        print(f"已同步 {n} 个已验证关节的方向与零偏至 configs/robot_topology.yaml")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
