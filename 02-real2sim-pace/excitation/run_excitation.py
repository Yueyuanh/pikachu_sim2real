#!/usr/bin/env python3
"""V038 staged acquisition shared by MuJoCo twin and physical DM motors.

Default: twin backend; no physical device is opened. Hardware mode requires a
fresh on-site safety record, verified direction/zero, firmware limit/watchdog
checks and the operator's ENABLE confirmation. Hardware CLI runs also scan
STL clearance. The web workbench offers that scan separately in step 2.
Only the 20 DM motors (18 limb + 2 head) participate; DSPower servos remain excluded.

Examples (repository root):
  python3 digital_twin/pace.py collect --backend twin --stage L2_single --joints left_knee
  python3 digital_twin/pace.py collect --backend twin --stage L3_limb --group leg_l

For on-site steps see docs/TWIN_FIRST_WORKFLOW.md. Current commands, feedback,
controller gains, model snapshot, phase and first stop reason are recorded;
aborted captures are kept for diagnosis and rejected by fitting tools.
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
import threading
import time
import xml.etree.ElementTree as ET
from typing import Callable, Sequence

import numpy as np
import yaml

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import CALIBRATION_PATH, JointRecord, PaceWorkspaceConfig, load_pace_config  # noqa: E402
from common.experiment_contract import SCHEMA_VERSION, assert_mapping_matches, experiment_joints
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


def chirp_duration(stage_cfg: dict, requested: float | None) -> float:
    upper = float(stage_cfg["max_duration_s"])
    lower = float(stage_cfg.get("min_duration_s", 0))
    duration = float(requested) if requested is not None else (lower or upper)
    if not math.isfinite(duration) or duration <= 0 or not lower <= duration <= upper:
        raise ValueError(f"扫频时长须在 {lower:g}–{upper:g} 秒范围内")
    return duration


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
    stop_event: threading.Event | None = None,
    progress_callback: Callable[[dict], None] | None = None,
    require_register_check: bool | None = None,
    allow_zero_timeout: bool = False,
    check_geometry: bool = True,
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

    if not joints or any(not j.is_dm_motor for j in joints):
        raise ValueError("当前仅开放 20 颗达妙电机（四肢+头部）采集；舵机保持排除")
    if not is_mock:
        assert_mapping_matches(list(joints))
        for j in joints:
            if j.chirp_amp_rad > cfg.get_joint(j.name).chirp_amp_rad:
                raise ValueError(f"{j.name} 扫频幅值超过实机 PACE 配置")

    # 1. Calibration gate check (strict on real hardware)
    if cfg.safety.get("require_verified_calibration", True) and not (is_mock and allow_unverified_mock):
        unverified = [j.name for j in joints if not j.calibration.is_verified]
        if unverified:
            raise RuntimeError(
                f"标定门禁拦截：以下关节尚未完成方向/零点验证，禁止使能！{unverified}\n"
                f"请先运行: python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints {' '.join(unverified)}"
            )

    # Freeze the nominal CAD/inertial model used by this capture. Meshes remain
    # an external asset dependency; fitted actuator values are never injected here.
    source_xml = Path(cfg.pace_cfg["mjlab"]["repo_path"]) / cfg.pace_cfg["mjlab"]["v038_xml_rel"]
    model_root = ET.fromstring(source_xml.read_text())
    compiler = model_root.find("compiler")
    compiler.set("meshdir", str((source_xml.parent / compiler.get("meshdir", ".")).resolve()))
    frozen_model_xml = ET.tostring(model_root, encoding="unicode")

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
    chirp_dur = chirp_duration(stage_cfg, duration_s)
    stage_max_freq = float(stage_cfg.get("max_freq_hz", 2.5))
    max_freq = (
        min(float(max_freq_override), stage_max_freq)
        if max_freq_override is not None
        else stage_max_freq
    )

    for label, value, ceiling in (("kp_scale", kp_scale, stage_cfg.get("kp_scale", 1)), ("kd_scale", kd_scale, stage_cfg.get("kd_scale", 1))):
        if not math.isfinite(value) or not 0 < value <= float(ceiling):
            raise ValueError(f"{label} 必须在 (0, {ceiling}] 内")
    if not math.isfinite(chirp_dur) or chirp_dur <= 0 or not math.isfinite(max_freq) or max_freq <= 0:
        raise ValueError("扫频时长和频率必须为有限正数")

    if not (0.0 < amp_scale <= float(stage_cfg.get("amp_scale", 1.0)) + 1e-9):
        raise ValueError(
            f"阶段 {stage} 最大允许 amp_scale={stage_cfg.get('amp_scale')}，收到 {amp_scale}"
        )

    def _emit_status(phase: str, msg: str, progress: float = 0.02) -> None:
        if progress_callback is not None:
            try:
                progress_callback({"phase": phase, "stage_msg": msg, "progress": progress})
            except Exception:
                pass

    # 2. Pre-flight read-only check
    _emit_status("preflight_readonly", "正在执行上电前只读巡检与零点自检…", 0.02)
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

    pre_guard = SafetyGuard(joints, GuardLimits(check_tracking_err=False))
    pre_guard.check_step(fb_init, active_names=set())
    if set(q_init_map) != {j.name for j in joints}:
        raise RuntimeError("预检缺少关节反馈")
    if not all(fb_init[j.name].fresh for j in joints):
        raise RuntimeError("预检含旧反馈，禁止使能")
    check_regs = (not is_mock) if require_register_check is None else bool(require_register_check)
    if check_regs:
        for idx_j, j in enumerate(joints, 1):
            if stop_event is not None and stop_event.is_set():
                raise RuntimeError("操作员中止了预检任务")
            _emit_status("preflight_registers", f"正在核对固件寄存器 ({idx_j}/{len(joints)}: {j.name})…", 0.03)
            registers = rig.read_registers(j.name)
            for key, expected, tolerance in (("PMAX", j.mit_limits.p_max, 0.05), ("VMAX", j.mit_limits.v_max, 0.2), ("TMAX", j.mit_limits.t_max, 0.2)):
                value = registers.get(key)
                if value is None or not math.isfinite(float(value)) or abs(float(value)-expected) > tolerance:
                    raise RuntimeError(f"{j.name} 固件 {key} 与 SSOT 不一致或未读到，禁止使能")
            timeout = registers.get("TIMEOUT")
            if timeout is None or not math.isfinite(float(timeout)) or float(timeout) <= 0:
                if allow_zero_timeout:
                    print(f"⚠️ {j.name} 电机 TIMEOUT={timeout}，已按操作员显式确认（现场实体急停保障）放行")
                else:
                    raise RuntimeError(f"{j.name} 电机 TIMEOUT 看门狗未配置/未读到；先在固定支撑下人工配置并实测停发保护（或勾选网页 TIMEOUT=0 放行确认）")

    def checked_start_angles() -> list[float]:
        refreshed = rig.refresh_all(wait_ms=4.0)
        pre_guard.check_step(refreshed, active_names=set())
        if any(j.name not in refreshed or not refreshed[j.name].fresh for j in joints):
            raise RuntimeError("接入前缺少新鲜关节反馈，禁止使能")
        if any(abs(refreshed[j.name].q_robot - q_init_map[j.name]) > math.radians(0.5) for j in joints):
            raise RuntimeError("接入前关节位置改变超过 0.5°，请固定后重新运行")
        return [refreshed[j.name].q_robot for j in joints]

    q_init_vec = [q_init_map[j.name] for j in joints]
    if not is_mock and not check_geometry:
        # Register reads take time. Start the ramp at the latest measured angles.
        q_init_vec = checked_start_angles()

    # 3. Ramp only the selected joints to their chirp centers.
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

    geometry_report = None
    if not is_mock and check_geometry:
        if stop_event is not None and stop_event.is_set():
            raise RuntimeError("操作员中止了预检任务")
        _emit_status("preflight_geometry", "正在执行实机 STL 几何防干涉净空扫描…", 0.05)
        from common.geometry_preflight import check_schedule_geometry
        geometry_report = check_schedule_geometry(cfg, joints, schedule)
        checked_start_angles()

    print("\n" + "=" * 78)
    print(f"Pikachu V038 PACE 安全激励预检  |  阶段: {stage} ({stage_cfg['label']})")
    print(f"对象: {group_label} ({len(joints)} 关节)  |  后端: {getattr(rig, 'backend_name', 'mock' if is_mock else 'hardware')}")
    print(
        f"参数: dt={dt*1000:.1f}ms ({1/dt:.0f}Hz)  Chirp={chirp_dur:.1f}s  "
        f"总时长={schedule.total_duration_s:.1f}s  amp_scale={amp_scale:.2f}  "
        f"kp_scale={kp_scale:.2f}  f_max<={max_freq:.2f}Hz"
    )
    print("-" * 78)
    chirp_ranges = schedule.chirp_ranges_deg
    for i, j in enumerate(joints):
        q_min, q_max = chirp_ranges[j.name]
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
        if not stop_requested["flag"]:
            stop_requested["flag"] = True
            stop_requested["reason"] = f"收到终止信号 ({signum})"

    in_main_thread = threading.current_thread() is threading.main_thread()
    prev_sigint = signal.getsignal(signal.SIGINT) if in_main_thread else None
    prev_sigterm = signal.getsignal(signal.SIGTERM) if in_main_thread else None
    if in_main_thread:
        signal.signal(signal.SIGINT, _on_signal)
        signal.signal(signal.SIGTERM, _on_signal)

    def _check_stop() -> tuple[bool, str]:
        if stop_requested["flag"]:
            return True, stop_requested["reason"]
        if stop_event is not None and stop_event.is_set():
            return True, "操作员点击 Web 紧急急停/中止"
        return False, ""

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
    age_log = np.zeros((T, J), dtype=np.float64)
    fresh_log = np.zeros((T, J), dtype=bool)
    sent_q_log = np.zeros((T, J), dtype=np.float64)
    dq_sent_log = np.zeros((T, J), dtype=np.float64)

    aborted = False
    abort_reason = ""
    executed_steps = 0
    stop_error = ""
    wait_ms = 0.0 if is_mock else float(cfg.runtime.get("can_wait_ms", 1.0))

    try:
        _emit_status("enabling", f"正在切换 MIT，1.5 s 柔和接入所选 {len(joints)} 个关节…", 0.07)
        stopped, s_reason = _check_stop()
        if stopped:
            raise SafetyTripError(s_reason, code="USER_STOP")
        modes = rig.switch_mit_mode([j.name for j in joints])
        if not all(modes.get(j.name, False) for j in joints):
            raise RuntimeError("MIT 模式切换未全部确认，禁止使能")
        # Remove cached commands before enable. The fixture supports the robot.
        rig.send_mit_robot({j.name: (0., 0., q_init_vec[i], 0., 0.) for i, j in enumerate(joints)}, wait_ms=wait_ms)
        stopped, s_reason = _check_stop()
        if stopped:
            raise SafetyTripError(s_reason, code="USER_STOP")
        rig.enable_joints([j.name for j in joints])
        # Capture the measured angle with full damping (zero torque at dq=0, prevents gravity drop on heavy head/limbs) and gradual Kp ramp.
        capture_steps = max(1, math.ceil(1.5 / dt))
        for capture in range(capture_steps):
            stopped, s_reason = _check_stop()
            if stopped:
                raise SafetyTripError(s_reason, code="USER_STOP")
            alpha = (capture + 1) / capture_steps
            hold = {j.name: (kp_vec[i]*alpha, kd_vec[i], q_init_vec[i], 0., 0.) for i, j in enumerate(joints)}
            capture_fb = rig.send_mit_robot(hold, wait_ms=wait_ms)
            guard.check_step(capture_fb, dict(zip([j.name for j in joints], q_init_vec)), active_names=set())
            if progress_callback is not None and (capture % 20 == 0 or capture == capture_steps - 1):
                progress_callback(
                    {
                        "phase": "gain_ramp_in",
                        "step": capture + 1,
                        "total_steps": T,
                        "progress": round(0.05 * (capture + 1) / capture_steps, 4),
                        "joint_names": [j.name for j in joints],
                        "q_des_deg": [round(math.degrees(q_init_vec[i]), 2) for i in range(J)],
                        "q_meas_deg": [round(math.degrees(capture_fb[j.name].q_robot), 2) for j in joints],
                        "max_mos_c": max(fb.t_mos for fb in capture_fb.values()),
                    }
                )
            if not is_mock:
                time.sleep(dt)
        initial_feedback = rig.refresh_all(wait_ms=wait_ms)
        initial_q = [initial_feedback[j.name].q_robot for j in joints]
        initial_dq = [initial_feedback[j.name].dq_robot for j in joints]
        t0 = time.monotonic()

        for k in range(T):
            stopped, s_reason = _check_stop()
            if stopped:
                aborted = True
                abort_reason = s_reason
                break

            loop_start = time.monotonic()
            t_host_s[k] = (k * dt) if is_mock else (loop_start - t0)
            if not is_mock and k and (t_host_s[k] - t_host_s[k-1]) * 1000 > float(cfg.safety["can_timeout_ms"]):
                raise SafetyTripError("采集主循环停顿超时", code="HOST_TIMEOUT")

            cmd_dict: dict[str, tuple[float, float, float, float, float]] = {}
            target_map: dict[str, float] = {}
            for i, j in enumerate(joints):
                q_des, _ = clamp_robot_position(float(schedule.q_des_robot[k, i]), j)
                dq_des = 0.0  # Same position-PD convention as the tuning workbench
                # During goto_neutral allow starting slightly outside safe_range before entering safe box
                if schedule.phase_labels[k] == "goto_neutral":
                    q_des = float(schedule.q_des_robot[k, i])
                cmd_dict[j.name] = (kp_vec[i], kd_vec[i], q_des, dq_des, 0.0)
                target_map[j.name] = q_des
                sent_q_log[k, i] = q_des
                dq_sent_log[k, i] = dq_des

            fb_map = rig.send_mit_robot(cmd_dict, wait_ms=wait_ms)
            for i, j in enumerate(joints):
                fb = fb_map[j.name]
                age_log[k, i] = fb.age_ms
                fresh_log[k, i] = fb.fresh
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
            guard.check_step(fb_map, target_map, active_names=set() if schedule.phase_labels[k] == "goto_neutral" else None)
            if progress_callback is not None and (k % 10 == 0 or k == T - 1):
                progress_callback(
                    {
                        "phase": str(schedule.phase_labels[k]),
                        "step": executed_steps,
                        "total_steps": T,
                        "progress": round(0.05 + 0.90 * (executed_steps / max(1, T)), 4),
                        "t_s": round(float(t_host_s[k]), 3),
                        "joint_names": [j.name for j in joints],
                        "q_des_deg": [round(math.degrees(float(sent_q_log[k, i])), 2) for i in range(J)],
                        "q_meas_deg": [round(math.degrees(float(q_robot_log[k, i])), 2) for i in range(J)],
                        "tau_nm": [round(float(tau_robot_log[k, i]), 3) for i in range(J)],
                        "max_mos_c": round(float(np.max(t_mos_log[k])), 1),
                    }
                )
            if not is_mock:
                target_next = loop_start + dt
                rem = target_next - time.monotonic()
                if rem > 0.0002:
                    time.sleep(rem)

        # Gentle pure damping brake before disabling (if not hard-tripped)
        if not aborted:
            brake_steps = max(1, int(round(float(cfg.runtime.get("damping_before_disable_s", 0.4)) / dt)))
            for _ in range(brake_steps):
                damp_cmd = {j.name: (0.0, kd_vec[i], 0.0, 0.0, 0.0) for i, j in enumerate(joints)}
                stopped, s_reason = _check_stop()
                if stopped:
                    raise SafetyTripError(s_reason, code="USER_STOP")
                guard.check_step(rig.send_mit_robot(damp_cmd, wait_ms=wait_ms), active_names=set())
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
        try:
            fb_end = rig.disable_all(repeats=int(cfg.runtime.get("disable_repeats", 3)))
        except Exception as exc:
            aborted = True
            stop_error = f"失能发送/回读异常：{exc}"
            abort_reason = abort_reason or stop_error
            print(f"🛑 {stop_error}；请现场使用实体急停并确认工装支撑")
            fb_end = {}
        finally:
            if in_main_thread and prev_sigint is not None and prev_sigterm is not None:
                signal.signal(signal.SIGINT, prev_sigint)
                signal.signal(signal.SIGTERM, prev_sigterm)
        still_fault = [
            f"{j.name}={describe_motor_err(fb_end[j.name].err, j.tx_id or 0)}"
            for j in joints
            if j.name in fb_end and fb_end[j.name].err >= 0x8
        ]
        print(
            ("🛑 失能请求出现异常。" if stop_error else "🔒 三轮失能请求已发送。")
            + (f" 存在故障码: {still_fault}" if still_fault else " 请由现场人员确认支撑和失能状态。")
        )

    # 5. Save raw hardware log & resample to 200 Hz PACE format
    out_root = output_root or (_PACE_DIR / "datasets" / "runs")
    stamp = datetime.now(timezone.utc).astimezone().strftime("%Y%m%d_%H%M%S_%f")
    backend_label = getattr(rig, "backend_name", "mock" if is_mock else "hardware")
    run_dir = out_root / f"{stamp}_{backend_label}_{stage}_{group_label}"
    run_dir.mkdir(parents=True, exist_ok=True)

    (run_dir / "model_snapshot.xml").write_text(frozen_model_xml)
    raw_npz_path = run_dir / "raw_hardware_log.npz"
    n_save = executed_steps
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
        q_des_robot=sent_q_log[:n_save],
        dq_des_robot=dq_sent_log[:n_save],
        feedback_age_ms=age_log[:n_save],
        feedback_fresh=fresh_log[:n_save],
        aborted=np.bool_(aborted),
        abort_reason=np.asarray(abort_reason),
        schema_version=np.int64(SCHEMA_VERSION),
        source_backend=np.asarray(getattr(rig, "backend_name", "mock" if is_mock else "hardware")),
        sample_phase=np.asarray("after_step" if getattr(rig, "backend_name", "mock") == "mock" else "before_step"),
        initial_q=np.asarray(locals().get("initial_q", q_init_vec)),
        initial_dq=np.asarray(locals().get("initial_dq", np.zeros(J))),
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
        "source_backend": backend_label,
        "aborted": aborted,
        "abort_reason": abort_reason,
        "stop_error": stop_error,
        "executed_steps": executed_steps,
        "planned_steps": T,
        "amp_scale": amp_scale,
        "chirp_amp_deg": {j.name: j.chirp_amp_deg for j in joints},
        "chirp_ranges_deg": chirp_ranges,
        "kp_scale": kp_scale,
        "kd_scale": kd_scale,
        "max_freq_hz": max_freq,
        "joint_max_freq_hz": {j.name: min(max_freq, j.chirp_freq_hz[1]) for j in joints},
        "max_mos_temp_c": round(float(np.max(t_mos_log[:n_save])), 1) if n_save else None,
        "max_rotor_temp_c": round(float(np.max(t_rotor_log[:n_save])), 1) if n_save else None,
        "joint_names": [j.name for j in joints],
        "mjcf_names": [j.mjcf_name for j in joints],
        "calibration_snapshot": {j.name: j.calibration.to_dict() for j in joints},
        "geometry_preflight": geometry_report,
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
    p.add_argument("--twin-l3", action="store_true", help="使用数字孪生 L3 扩大幅度，仅限 twin 后端")
    p.add_argument("--kp-scale", type=float, default=None, help="覆写刚度缩放")
    p.add_argument("--kd-scale", type=float, default=None, help="覆写阻尼缩放")
    p.add_argument("--max-freq", type=float, default=None, help="覆写扫频上限 [Hz]")
    p.add_argument("--calibration", type=Path, default=CALIBRATION_PATH)
    p.add_argument("--bus-mode", choices=("auto", "dual_adapter", "single_adapter"), default="auto")
    p.add_argument("--channel", type=int, default=None)
    p.add_argument("--serial", type=str, default=None)
    p.add_argument("--out-root", type=Path, default=None, help="自定义输出根目录")
    p.add_argument("--backend", choices=("twin", "hardware", "mock"), default="twin", help="默认 MuJoCo 数字孪生；hardware 需现场确认")
    p.add_argument("--safety-record", type=Path, help="现场安全检查记录，仅 hardware 使用")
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

    if args.twin_l3 and (args.backend != "twin" or args.mock_sim or args.stage != "L3_limb"):
        raise ValueError("扩大幅度仅开放给数字孪生 L3")
    joints = experiment_joints(joints, twin_l3=args.twin_l3, simulation=args.backend == "twin" and not args.mock_sim)
    group_label = args.group if args.group else "_".join(j.name for j in joints[:3])
    is_mock = args.backend != "hardware" or args.mock_sim
    if args.backend == "hardware" and args.stage == "L0_offline":
        raise ValueError("L0 仅开放离线后端")
    if not is_mock:
        from common.operator_gate import validate_operator_record
        validate_operator_record(args.safety_record)

    if is_mock and not args.mock_sim and args.backend == "twin":
        sys.path.insert(0, str(_PACE_DIR.parent))
        from digital_twin.core.pace_rig import MujocoPaceRig
        rig: BaseRigInterface = MujocoPaceRig(cfg, joints, dt=float(cfg.runtime["pace_dt_s"]))
    elif is_mock:
        rig = MockOfflineRig(joints, dt=float(cfg.runtime["pace_dt_s"]))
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
    return 1 if meta["aborted"] or not (meta.get("resample_qc") or {}).get("passed") else 0


if __name__ == "__main__":
    raise SystemExit(main())
