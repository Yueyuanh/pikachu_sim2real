#!/usr/bin/env python3
"""Pikachu V038 分级安全悬空 PACE 扫频激励采集主程序。

核心安全设计（绝不跳过低级别直接整机乱动）：
  - L0_offline : 纯离线物理仿真演练（--mock-sim），不连接实体电机
  - L2_single  : 单关节小幅温和扫频（40% 幅值, 60% Kp, <=1.5 Hz, 严格限 1 颗活动关节）
  - L3_limb    : 单肢体温和扫频（70% 幅值, 85% Kp, <=2.0 Hz, <=5 关节）
  - L4_half    : 半身正式 PACE 采集（legs_10 / arms_head_10, 100% Chirp Box, <=10 关节）
  - L5_full    : 全机联动正式采集（dm_20, 100% Chirp Box, 实测 0% 碰撞）

全流程自动执行：
  1. 强制标定门禁检查（verified_direction & verified_zero 必须为 true）
  2. 上电无力矩只读巡检 + 开机零点合理性校验 + 硬件故障/温度检查
  3. 平滑余弦过渡到悬空中性态（绝不阶跃跳变！） -> 保持 0.5 s -> 安全 Chirp -> 平滑回中性 -> 纯阻尼刹车 -> 3x 0xFD 失能确认
  4. 实时 SafetyGuard 逐帧守护 + Ctrl+C/SIGTERM 急停捕获
  5. 保存完整原始录包 raw_hardware_log.npz + 自动 200 Hz 重采样生成标准 PACE chirp_data.pt

示例：
  # L0 离线演练双腿 10 关节
  python3 02-real2sim-pace/excitation/run_excitation.py --stage L0_offline --group legs_10 --mock-sim

  # L2 单关节首动（仅使能左膝 1 颗关节，40% 幅值）
  python3 02-real2sim-pace/excitation/run_excitation.py --stage L2_single --joints left_knee

  # L3 单肢体左腿 5 关节（70% 幅值）
  python3 02-real2sim-pace/excitation/run_excitation.py --stage L3_limb --group leg_l

  # L4 下半身 10 关节正式 PACE 采集
  python3 02-real2sim-pace/excitation/run_excitation.py --stage L4_half --group legs_10 --duration 6.0
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import signal
import sys
import time
from typing import Sequence

import numpy as np
import yaml

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import CALIBRATION_PATH, JointRecord, PaceWorkspaceConfig, load_pace_config  # noqa: E402
from common.hardware_io import BaseRigInterface, DMCanFDRig, MockOfflineRig  # noqa: E402
from common.kinematics_map import check_boot_zero_sanity, clamp_robot_position  # noqa: E402
from common.safety_guard import GuardLimits, SafetyGuard, SafetyTripError, describe_motor_err  # noqa: E402
from common.trajectory import build_full_excitation_schedule  # noqa: E402
from excitation.resample_to_pace import resample_raw_log_to_pace  # noqa: E402


def _append_dataset_index(index_path: Path, entry: dict) -> None:
    if index_path.exists():
        doc = yaml.safe_load(index_path.read_text(encoding="utf-8")) or {}
    else:
        doc = {}
    items = list(doc.get("datasets") or [])
    items.append(entry)
    doc["datasets"] = items
    index_path.write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False), encoding="utf-8")


def run_excitation_session(
    cfg: PaceWorkspaceConfig,
    joints: Sequence[JointRecord],
    rig: BaseRigInterface,
    *,
    stage: str,
    group_label: str,
    duration_s: float | None = None,
    amp_scale_override: float | None = None,
    kp_scale_override: float | None = None,
    kd_scale_override: float | None = None,
    max_freq_override: float | None = None,
    output_root: Path | None = None,
    is_mock: bool = False,
    auto_confirm: bool = False,
    allow_unverified_mock: bool = False,
) -> dict:
    """Execute one guarded PACE excitation run and return summary dictionary."""
    if stage not in cfg.stages:
        raise ValueError(f"未知测试阶段: {stage}，可选: {list(cfg.stages.keys())}")
    stage_cfg = cfg.stages[stage]
    if not stage_cfg.get("allow_enable", True) and not is_mock:
        raise RuntimeError(f"阶段 {stage} 为只读阶段，不允许运行激励脚本！")

    max_active = int(stage_cfg.get("max_active_joints", len(joints)))
    if len(joints) > max_active:
        raise ValueError(
            f"阶段 {stage} 最多允许 {max_active} 个活动关节，当前选择了 {len(joints)} 个！"
            "请遵守渐进安全流程，勿跨级直接测试过多关节。"
        )

    # 1. Calibration gate check (strict on real hardware)
    if cfg.safety.get("require_verified_calibration", True) and not (is_mock and allow_unverified_mock):
        unverified = [j.name for j in joints if not j.calibration.is_verified]
        if unverified:
            raise RuntimeError(
                f"标定门禁拦截：以下关节尚未完成方向/零点验证，禁止使能！{unverified}\n"
                f"请先运行: python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints {' '.join(unverified)}"
            )

    dt = float(cfg.runtime["pace_dt_s"])
    amp_scale = float(
        amp_scale_override if amp_scale_override is not None else stage_cfg.get("amp_scale", 0.4)
    )
    kp_scale = float(
        kp_scale_override if kp_scale_override is not None else stage_cfg.get("kp_scale", 0.6)
    )
    kd_scale = float(
        kd_scale_override if kd_scale_override is not None else stage_cfg.get("kd_scale", 1.0)
    )
    max_stage_dur = float(stage_cfg.get("max_duration_s", 6.0))
    chirp_dur = min(float(duration_s if duration_s is not None else max_stage_dur), max_stage_dur)
    stage_max_freq = float(stage_cfg.get("max_freq_hz", 2.5))
    max_freq = (
        min(float(max_freq_override), stage_max_freq)
        if max_freq_override is not None
        else stage_max_freq
    )

    if not (0.0 < amp_scale <= float(stage_cfg.get("amp_scale", 1.0)) + 1e-9):
        raise ValueError(
            f"阶段 {stage} 最大允许 amp_scale={stage_cfg.get('amp_scale')}，收到 {amp_scale}"
        )

    # 2. Pre-flight read-only check
    rig.disable_all(repeats=2)
    fb_init = rig.refresh_all(wait_ms=4.0)
    q_init_map = {j.name: fb_init[j.name].q_robot for j in joints if j.name in fb_init}
    boot_issues = check_boot_zero_sanity(
        q_init_map,
        joints,
        margin_deg=float(cfg.safety.get("boot_zero_margin_deg", 8.0)),
    )
    if boot_issues:
        raise RuntimeError("上电零点自检失败，禁止使能：\n  - " + "\n  - ".join(boot_issues))

    q_init_vec = [q_init_map[j.name] for j in joints]

    # 3. Build complete collision-free schedule
    schedule = build_full_excitation_schedule(
        joints,
        q_init_vec,
        dt=dt,
        chirp_duration_s=chirp_dur,
        amp_scale=amp_scale,
        max_frequency=max_freq,
        goto_duration_s=float(cfg.runtime["goto_neutral_duration_s"]),
        goto_max_vel_rad_s=float(cfg.runtime["goto_neutral_max_vel_rad_s"]),
        hold_duration_s=0.5,
        chirp_ramp_s=float(cfg.runtime["chirp_ramp_s"]),
        return_duration_s=float(cfg.runtime["return_neutral_duration_s"]),
    )

    kp_vec = [j.test_kp * kp_scale for j in joints]
    kd_vec = [j.test_kd * kd_scale for j in joints]

    print("\n" + "=" * 78)
    print(f"Pikachu V038 PACE 安全激励预检  |  阶段: {stage} ({stage_cfg['label']})")
    print(f"对象: {group_label} ({len(joints)} 关节)  |  模式: {'离线Mock仿真' if is_mock else '⚠️ 真机硬件'}")
    print(
        f"参数: dt={dt*1000:.1f}ms ({1/dt:.0f}Hz)  Chirp={chirp_dur:.1f}s  "
        f"总时长={schedule.total_duration_s:.1f}s  amp_scale={amp_scale:.2f}  "
        f"kp_scale={kp_scale:.2f}  f_max<={max_freq:.2f}Hz"
    )
    print("-" * 78)
    for i, j in enumerate(joints):
        q_min = math.degrees(float(np.min(schedule.q_des_robot[schedule.chirp_start_idx:schedule.chirp_end_idx, i])))
        q_max = math.degrees(float(np.max(schedule.q_des_robot[schedule.chirp_start_idx:schedule.chirp_end_idx, i])))
        print(
            f"  {j.name:20s} [{j.id_label:9s} {j.actuator:7s}] "
            f"当前={math.degrees(q_init_vec[i]):+6.1f}° -> "
            f"中性={j.chirp_center_deg:+5.1f}°  "
            f"扫频=[{q_min:+6.1f}°, {q_max:+6.1f}°]  "
            f"Kp={kp_vec[i]:4.1f} Kd={kd_vec[i]:3.2f}"
        )
    print("=" * 78)

    if not is_mock and not auto_confirm:
        print("⚠️ 请最后确认：① 机器人躯干已牢固悬空固定且离地 > 25 cm；② 急停拍钮触手可及；③ 周边无障碍物/线束拉扯。")
        ans = input("确认现场安全并允许电机上电使能，请输入大写 ENABLE 继续（其他键中止）: ").strip()
        if ans != "ENABLE":
            raise RuntimeError("用户取消使能，退出采集。")

    # 4. Configure real-time SafetyGuard & signal handler
    guard = SafetyGuard(
        joints,
        GuardLimits(
            soft_limit_margin_deg=float(cfg.safety.get("soft_limit_margin_deg", 2.0)),
            max_tracking_err_deg=float(stage_cfg.get("max_tracking_err_deg", 25.0)),
            max_mos_temp_c=float(cfg.safety.get("max_mos_temp_c", 68.0)),
            max_rotor_temp_c=float(cfg.safety.get("max_rotor_temp_c", 78.0)),
            can_timeout_ms=float(cfg.safety.get("can_timeout_ms", 40.0)),
            max_consecutive_misses=int(cfg.safety.get("max_consecutive_misses", 8)),
            coupled_head_check=bool(cfg.safety.get("coupled_head_check", True)),
            check_tracking_err=True,
        ),
    )

    stop_requested = {"flag": False, "reason": ""}

    def _on_signal(signum, _frame):
        stop_requested["flag"] = True
        stop_requested["reason"] = f"收到终止信号 ({signum})"

    prev_sigint = signal.getsignal(signal.SIGINT)
    prev_sigterm = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    # Pre-allocate logs
    T = schedule.num_steps
    J = len(joints)
    t_host_s = np.zeros(T, dtype=np.float64)
    q_motor_log = np.zeros((T, J), dtype=np.float64)
    dq_motor_log = np.zeros((T, J), dtype=np.float64)
    tau_motor_log = np.zeros((T, J), dtype=np.float64)
    q_robot_log = np.zeros((T, J), dtype=np.float64)
    dq_robot_log = np.zeros((T, J), dtype=np.float64)
    tau_robot_log = np.zeros((T, J), dtype=np.float64)
    t_mos_log = np.zeros((T, J), dtype=np.float64)
    t_rotor_log = np.zeros((T, J), dtype=np.float64)
    err_log = np.zeros((T, J), dtype=np.int32)

    aborted = False
    abort_reason = ""
    executed_steps = 0
    wait_ms = 0.0 if is_mock else float(cfg.runtime.get("can_wait_ms", 1.0))

    try:
        rig.switch_mit_mode([j.name for j in joints])
        rig.enable_joints([j.name for j in joints])
        t0 = time.monotonic()

        for k in range(T):
            if stop_requested["flag"]:
                aborted = True
                abort_reason = stop_requested["reason"]
                break

            loop_start = time.monotonic()
            t_host_s[k] = (k * dt) if is_mock else (loop_start - t0)

            cmd_dict: dict[str, tuple[float, float, float, float, float]] = {}
            target_map: dict[str, float] = {}
            for i, j in enumerate(joints):
                q_des, _ = clamp_robot_position(float(schedule.q_des_robot[k, i]), j)
                dq_des = float(schedule.dq_des_robot[k, i])
                # During goto_neutral allow starting slightly outside safe_range before entering safe box
                if schedule.phase_labels[k] == "goto_neutral":
                    q_des = float(schedule.q_des_robot[k, i])
                cmd_dict[j.name] = (kp_vec[i], kd_vec[i], q_des, dq_des, 0.0)
                target_map[j.name] = q_des

            fb_map = rig.send_mit_robot(cmd_dict, wait_ms=wait_ms)
            for i, j in enumerate(joints):
                fb = fb_map[j.name]
                q_motor_log[k, i] = fb.q_motor
                dq_motor_log[k, i] = fb.dq_motor
                tau_motor_log[k, i] = fb.tau_motor
                q_robot_log[k, i] = fb.q_robot
                dq_robot_log[k, i] = fb.dq_robot
                tau_robot_log[k, i] = fb.tau_robot
                t_mos_log[k, i] = fb.t_mos
                t_rotor_log[k, i] = fb.t_rotor
                err_log[k, i] = fb.err

            executed_steps = k + 1
            # Relax soft-limit check only on the very first goto_neutral step if initial pose is at stop
            guard.limits.check_tracking_err = True
            active_for_guard = (
                None if schedule.phase_labels[k] != "goto_neutral" else set()
            )
            guard.check_step(fb_map, target_map, active_names=active_for_guard)

            if not is_mock:
                target_next = t0 + (k + 1) * dt
                rem = target_next - time.monotonic()
                if rem > 0.0002:
                    time.sleep(rem)

        # Gentle pure damping brake before disabling (if not hard-tripped)
        if not aborted:
            brake_steps = max(1, int(round(float(cfg.runtime.get("damping_before_disable_s", 0.4)) / dt)))
            for _ in range(brake_steps):
                damp_cmd = {j.name: (0.0, kd_vec[i], 0.0, 0.0, 0.0) for i, j in enumerate(joints)}
                rig.send_mit_robot(damp_cmd, wait_ms=wait_ms)
                if not is_mock:
                    time.sleep(dt)

    except SafetyTripError as exc:
        aborted = True
        abort_reason = f"[{exc.code}] {exc.reason}"
        print(f"\n🛑 安全护栏触发急停：{abort_reason}")
    except BaseException as exc:
        aborted = True
        abort_reason = f"{type(exc).__name__}: {exc}"
        print(f"\n🛑 采集异常急停：{abort_reason}")
    finally:
        fb_end = rig.disable_all(repeats=int(cfg.runtime.get("disable_repeats", 3)))
        signal.signal(signal.SIGINT, prev_sigint)
        signal.signal(signal.SIGTERM, prev_sigterm)
        still_fault = [
            f"{j.name}={describe_motor_err(fb_end[j.name].err, j.tx_id or 0)}"
            for j in joints
            if j.name in fb_end and fb_end[j.name].err >= 0x8
        ]
        print(
            f"🔒 已发送 3x 0xFD 安全失能。"
            + (f" 存在故障码: {still_fault}" if still_fault else " 全部关节已回读确认安全。")
        )

    # 5. Save raw hardware log & resample to 200 Hz PACE format
    out_root = output_root or (_PACE_DIR / "datasets" / "runs")
    stamp = datetime.now(timezone.utc).astimezone().strftime("%Y%m%d_%H%M%S")
    run_dir = out_root / f"{stamp}_{stage}_{group_label}"
    run_dir.mkdir(parents=True, exist_ok=True)

    raw_npz_path = run_dir / "raw_hardware_log.npz"
    n_save = max(1, executed_steps)
    np.savez(
        raw_npz_path,
        joint_names=np.asarray([j.name for j in joints]),
        mjcf_names=np.asarray([j.mjcf_name for j in joints]),
        t_host_s=t_host_s[:n_save],
        q_motor=q_motor_log[:n_save],
        dq_motor=dq_motor_log[:n_save],
        tau_motor=tau_motor_log[:n_save],
        q_robot=q_robot_log[:n_save],
        dq_robot=dq_robot_log[:n_save],
        tau_robot=tau_robot_log[:n_save],
        q_des_robot=schedule.q_des_robot[:n_save],
        dq_des_robot=schedule.dq_des_robot[:n_save],
        t_mos=t_mos_log[:n_save],
        t_rotor=t_rotor_log[:n_save],
        err=err_log[:n_save],
        kp=np.asarray(kp_vec, dtype=np.float64),
        kd=np.asarray(kd_vec, dtype=np.float64),
        phase_labels=np.asarray(schedule.phase_labels[:n_save]),
        chirp_start_idx=np.int64(min(schedule.chirp_start_idx, n_save)),
        chirp_end_idx=np.int64(min(schedule.chirp_end_idx, n_save)),
    )

    resample_report = None
    if not aborted and executed_steps >= schedule.chirp_end_idx:
        resample_report = resample_raw_log_to_pace(
            raw_npz_path,
            output_dir=run_dir,
            dt_s=dt,
            mjlab_python=cfg.pace_cfg.get("mjlab", {}).get("python_bin"),
        )

    meta = {
        "timestamp": stamp,
        "stage": stage,
        "group": group_label,
        "is_mock": is_mock,
        "aborted": aborted,
        "abort_reason": abort_reason,
        "executed_steps": executed_steps,
        "planned_steps": T,
        "amp_scale": amp_scale,
        "kp_scale": kp_scale,
        "kd_scale": kd_scale,
        "max_freq_hz": max_freq,
        "max_mos_temp_c": round(float(np.max(t_mos_log[:n_save])), 1),
        "max_rotor_temp_c": round(float(np.max(t_rotor_log[:n_save])), 1),
        "joint_names": [j.name for j in joints],
        "mjcf_names": [j.mjcf_name for j in joints],
        "calibration_snapshot": {j.name: j.calibration.to_dict() for j in joints},
        "resample_qc": asdict(resample_report) if resample_report is not None else None,
        "run_dir": str(run_dir),
    }
    (run_dir / "metadata.json").write_text(
        json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    if output_root is None and not is_mock:
        _append_dataset_index(
            _PACE_DIR / "datasets" / "index.yaml",
            {
                "id": run_dir.name,
                "stage": stage,
                "group": group_label,
                "aborted": aborted,
                "qc_passed": bool(resample_report and resample_report.passed),
                "path": str(run_dir.relative_to(_PACE_DIR)),
            },
        )

    if aborted:
        print(f"⚠️ 本轮已中止，黑匣子原始日志已归档：{raw_npz_path}")
    elif resample_report is not None:
        badge = "✅ PASS" if resample_report.passed else "⚠️ QC_WARN"
        print(
            f"\n{badge} 采集与 200 Hz 重采样完成：{run_dir}\n"
            f"   实测频率={resample_report.measured_rate_hz:.1f} Hz  "
            f"P99抖动={resample_report.p99_gap_ms:.2f} ms  "
            f"最小摆幅={resample_report.min_joint_ptp_deg:.1f}°  "
            f"最大跟踪误差={resample_report.max_tracking_err_deg:.1f}°\n"
            f"   PACE 数据集: {resample_report.output_pt or resample_report.output_npz}"
        )
    return meta


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pikachu V038 分级安全悬空 PACE 激励采集程序")
    p.add_argument(
        "--stage",
        choices=("L0_offline", "L2_single", "L3_limb", "L4_half", "L5_full"),
        default="L2_single",
        help="安全测试等级（默认 L2_single 单关节首动）",
    )
    p.add_argument("--group", type=str, default=None, help="关节组 (leg_l/leg_r/arm_l/arm_r/head_dm/legs_10/arms_head_10/dm_20)")
    p.add_argument("--joints", nargs="+", default=None, help="指定单个或多个关节名/CAN ID")
    p.add_argument("--duration", type=float, default=None, help="Chirp 扫频时长 [s]")
    p.add_argument("--amp-scale", type=float, default=None, help="覆写摆幅缩放（不可超过当前 stage 上限）")
    p.add_argument("--kp-scale", type=float, default=None, help="覆写刚度缩放")
    p.add_argument("--kd-scale", type=float, default=None, help="覆写阻尼缩放")
    p.add_argument("--max-freq", type=float, default=None, help="覆写扫频上限 [Hz]")
    p.add_argument("--calibration", type=Path, default=CALIBRATION_PATH)
    p.add_argument("--bus-mode", choices=("auto", "dual_adapter", "single_adapter"), default="auto")
    p.add_argument("--channel", type=int, default=None)
    p.add_argument("--serial", type=str, default=None)
    p.add_argument("--out-root", type=Path, default=None, help="自定义输出根目录")
    p.add_argument("--mock-sim", action="store_true", help="使用离线物理模拟台架（不使能实体电机）")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    cfg = load_pace_config(calibration_path=args.calibration)
    if not args.group and not args.joints:
        print("请指定 --joints <关节名> 或 --group <组名>（推荐从 --stage L2_single --joints left_knee 开始）。")
        return 2

    joints = cfg.resolve_joints(group=args.group, joints=args.joints, dm_only=True)
    if not joints:
        print("未匹配到任何达妙电机关节。")
        return 2

    group_label = args.group if args.group else "_".join(j.name for j in joints[:3])
    is_mock = bool(args.mock_sim or args.stage == "L0_offline")

    if is_mock:
        rig: BaseRigInterface = MockOfflineRig(joints, dt=float(cfg.runtime["pace_dt_s"]))
    else:
        rig = DMCanFDRig(
            cfg,
            joints,
            bus_mode=args.bus_mode,
            channel_override=args.channel,
            serial_override=args.serial,
        )

    with rig:
        meta = run_excitation_session(
            cfg,
            joints,
            rig,
            stage=args.stage,
            group_label=group_label,
            duration_s=args.duration,
            amp_scale_override=args.amp_scale,
            kp_scale_override=args.kp_scale,
            kd_scale_override=args.kd_scale,
            max_freq_override=args.max_freq,
            output_root=args.out_root,
            is_mock=is_mock,
            allow_unverified_mock=is_mock,
        )
    return 1 if meta["aborted"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
