"""Rehearse the physical biped configuration without access to any hardware."""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from fsm.state_machine import DeployState
from runtime.config import DeployConfig
from runtime.control_loop import DeployRuntime
from runtime.hardware_io import LocalSimTransport, TwinDeployTransport


def run_rehearsal(cfg: DeployConfig, *, twin_port: int | None = None) -> dict[str, Any]:
    """Use only simulated transports, including when exercising hardware limits."""
    transport = (LocalSimTransport(cfg) if twin_port is None
                 else TwinDeployTransport(cfg, twin_target=twin_port))
    rt = DeployRuntime(cfg, target="sim" if twin_port is None else "twin", transport=transport,
                       enable_gamepad=False, install_process_hooks=False,
                       deploy_mode="biped-only", servo_mode="hold_zero", simulate_real_limits=True)
    dt = cfg.low_level_dt
    stride = round(cfg.policy_dt / dt)
    stand_steps = math.ceil(cfg.safety.stand_up_transition_s / dt)
    hz = round(1 / dt)
    phase = "吊装静态"
    peak_tilt = peak_effort = 0.0
    peak_error = peak_step = drift = 0.0
    walks = []
    elapsed = 0.0
    reason = ""
    try:
        rt.open()
        rt.enter_stand_up(static_test=True)
        start = rt.fsm.state_entered_at
        for tick in range(stand_steps):
            rt.step_control_once(now=start + (tick + 1) * dt)
            if rt.fsm.state != DeployState.STAND_UP:
                return dict(passed=False, phase=phase, reason=rt.fsm.reason)
        static_err = math.degrees(rt.fsm.pose_max_err_rad)
        if not rt.fsm.pose_max_err_rad <= rt.fsm.pose_tol_rad:
            return dict(passed=False, phase=phase, reason=f"关节误差 {static_err:.2f}°，吊装未到位")
        # Independent ground trial. Never run RL with the torso support attached.
        rt.emergency_stop("吊装演练结束")
        rt.clear_estop()
        phase = "地面站立"
        rt.enter_stand_up()
        start = rt.fsm.state_entered_at
        snap = rt.latest_snapshot
        vx_min, vx_max = rt.bundle.twist_ranges["biped"][0]
        # Exercise abrupt stick release at both extremes without resetting the robot.
        phases = [
            ("地面站立", 0., stand_steps), ("原地平衡", 0., 2 * hz),
            ("前进", 0.2, hz), ("前进停车", 0., 4 * hz),
            ("后退", vx_min, 4 * hz), ("后退停车", 0., 3 * hz),
            ("高速前进", vx_max, 4 * hz), ("高速停车", 0., 3 * hz),
        ]
        tick = 0
        dm = list(cfg.dm_joints)
        indices = [j.policy_idx for j in dm]
        previous = None
        for phase, speed, count in phases:
            if tick == stand_steps:
                if rt.fsm.pose_max_err_rad > rt.fsm.pose_tol_rad:
                    reason = "双足静态未到位"
                    break
                rt.enter_rl_policy()
                rt.fsm.state_entered_at = start + tick * dt
            rt.set_manual_cmd_vel(speed, 0, 0)
            xy0 = np.array(snap.base_pos_w[:2])
            for i in range(count):
                if i == count - hz:
                    stop_xy = np.array(snap.base_pos_w[:2])
                policy_tick = tick - stand_steps
                if policy_tick > 0 and policy_tick % stride == 0:
                    rt.step_policy_once()
                tick += 1
                elapsed = tick * dt
                before = snap.q_policy[indices]
                snap = rt.step_control_once(now=start + elapsed)
                expected = DeployState.RL_POLICY if policy_tick >= 0 else DeployState.STAND_UP
                if rt.fsm.state != expected:
                    reason = rt.fsm.reason or rt.fsm.state.value
                    break
                if rt.safety_policy.monitor.latched:
                    reason = rt.safety_policy.monitor_snapshot()["reason"] or "策略保护"
                    break
                q = snap.imu.quat_wxyz
                tilt = math.degrees(math.acos(np.clip(1 - 2 * (q[1]**2 + q[2]**2), -1, 1)))
                peak_tilt = max(peak_tilt, tilt)
                sent = rt._last_q_target_sent[indices]
                peak_error = max(peak_error, float(np.max(np.abs(sent - before))))
                if previous is not None:
                    peak_step = max(peak_step, float(np.max(np.abs(sent - previous))))
                previous = sent
                for j, target in zip(dm, sent):
                    m = snap.dm_motors[j.name]
                    lo, hi = j.soft_limit_rad
                    if not (lo - 1e-6 <= target <= hi + 1e-6 and lo <= m.q <= hi):
                        reason = f"{j.name} 软限位越界，目标 {target:.4f}，反馈 {m.q:.4f}"
                        break
                    if not math.isfinite(m.tau) or abs(m.tau) > j.effort_limit_nm + 1e-6:
                        reason = f"{j.name} 力矩异常"
                        break
                    peak_effort = max(peak_effort, abs(m.tau) / j.effort_limit_nm)
                if not np.isfinite(snap.q_policy).all() or not tilt < 20 or not snap.base_pos_w[2] > 0.16:
                    reason = "姿态或高度越界"
                if any(m.torque_enabled for m in snap.servos.values()):
                    reason = "舵机扭矩未关闭"
                if peak_step > cfg.safety.max_target_step_rad + 1e-6 or peak_error > cfg.safety.max_joint_pos_err_rad:
                    reason = "目标变化率或跟踪误差越界"
                if reason:
                    break
            if reason:
                break
            if speed:
                distance = float(snap.base_pos_w[0] - xy0[0])
                applied = float(rt._active_cmd_vel[0])
                walks.append(dict(phase=phase, command_mps=round(applied, 3),
                                  requested_mps=speed, travel_m=round(distance, 3)))
                if not math.isclose(applied, max(speed, -cfg.biped_reverse_mps), abs_tol=1e-6):
                    reason = "实际指令与实机配置不符"
                if not distance * np.sign(speed) >= 0.08 * count / hz:
                    reason = "行走方向错误或位移不足"
            elif phase.endswith("停车"):
                drift = float(np.linalg.norm(snap.base_pos_w[:2] - stop_xy))
                walks[-1]["stop_drift_mm"] = round(drift * 1000, 1)
                if not drift <= 0.03 or rt._active_cmd_vel.any():
                    reason = "停车最后 1 秒平面漂移超过 3 cm 或指令未归零"
            if reason:
                break
        rt.emergency_stop("离线演练结束")
        if rt.disable_error or any(m.enabled for m in rt.transport.read_snapshot().dm_motors.values()):
            reason = "模拟失能失败"
        return dict(passed=not reason, phase=phase, reason=reason, seconds=round(elapsed, 3),
                    static_err_deg=round(static_err, 2), static_kp_scale=cfg.safety.static_kp_scale,
                    stop_drift_mm=max((w.get("stop_drift_mm", 0) for w in walks), default=0),
                    scale=rt.torque_scale, peak_tilt_deg=round(peak_tilt, 2),
                    travel_m=walks[0]["travel_m"] if walks else 0., walks=walks,
                    peak_error_rad=round(peak_error, 4), peak_step_rad=round(peak_step, 4),
                    peak_effort_pct=round(peak_effort * 100, 1))
    finally:
        rt.stop()
