"""Fault-injection tests for SafetyArbiter (Defense #2) and MultiChannelWatchdog (Defense #3)."""

from __future__ import annotations

from pathlib import Path
import sys
import time
import numpy as np

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from fsm.safety_arbiter import SafetyArbiter
from fsm.state_machine import DeployState, DeployStateMachine
from fsm.watchdog import MultiChannelWatchdog
from runtime.config import load_deploy_config
from runtime.hardware_io import LocalSimTransport


def test_arbiter_passes_targets_and_rejects_mit_temp_and_hw_faults():
    cfg = load_deploy_config()
    arb = SafetyArbiter(cfg)
    transport = LocalSimTransport(cfg)
    transport.open()
    try:
        snap = transport.read_snapshot()

        # 1. No soft-limit/coupling target clamping in RL mode (virtual PD setpoints pass through)
        dm = {j.name: (8.0, 0.5, 0.0, 0.0, 0.0) for j in cfg.dm_joints}
        dm["head_pitch"] = (8.0, 0.5, -1.5, 0.0, 0.0)
        dm["head_roll"] = (8.0, 0.5, 0.20, 0.0, 0.0)
        sv = {j.name: 0.0 for j in cfg.servo_joints}
        ok, reason, safe_dm, _ = arb.filter_commands(
            dm, sv, snapshot=snap, torque_scale=1.0, disable_slew_for_damping=True, rl_policy_mode=True
        )
        assert ok is True, reason
        assert abs(safe_dm["head_pitch"][2] - (-1.5)) < 1e-6
        assert abs(safe_dm["head_roll"][2] - 0.20) < 1e-6

        # 2. DM3507 MIT range overflow (t_max=5.0 vs DM4310 t_max=10.0)
        dm_bad = {j.name: (8.0, 0.5, 0.0, 0.0, 0.0) for j in cfg.dm_joints}
        dm_bad["left_arm_yaw"] = (8.0, 0.5, 0.0, 60.0, 0.0)  # v_max=50 for DM3507!
        ok2, reason2, _, _ = arb.filter_commands(dm_bad, sv, snapshot=snap, torque_scale=1.0, disable_slew_for_damping=True)
        assert ok2 is False
        assert "DM3507" in reason2

        # 3. Over-temperature triggers immediate E_STOP
        arb.clear_trip()
        snap.dm_motors["left_hip_pitch"].t_mos = 75.0
        ok3, reason3, _, _ = arb.filter_commands(dm, sv, snapshot=snap, torque_scale=1.0)
        assert ok3 is False
        assert "MOS" in reason3

        # 4. Motor error >= 0x08 triggers immediate E_STOP
        arb.clear_trip()
        snap.dm_motors["left_hip_pitch"].t_mos = 30.0
        snap.dm_motors["left_hip_pitch"].err = 0x0A
        ok4, reason4, _, _ = arb.filter_commands(dm, sv, snapshot=snap, torque_scale=1.0)
        assert ok4 is False
        assert "ERR=0x0A" in reason4
    finally:
        transport.close()


def test_watchdog_disables_immediately_on_gamepad_loss_can_and_control_hang():
    cfg = load_deploy_config()
    estop_reasons: list[str] = []
    soft_reasons: list[str] = []
    armed = {"val": True}
    pol_active = {"val": True}

    wd = MultiChannelWatchdog(
        cfg.safety,
        on_emergency_disable=estop_reasons.append,
        on_soft_trip=soft_reasons.append,
        is_armed_fn=lambda: armed["val"],
        is_policy_active_fn=lambda: pol_active["val"],
        install_process_hooks=False,
    )

    t0 = 100.0
    wd.kick_control(t0)
    wd.kick_policy(t0)
    wd.update_can(ok=True, now=t0)
    wd.update_imu(connected=True, quat_wxyz=(1.0, 0.0, 0.0, 0.0), now=t0)
    wd.update_gamepad(connected=True, now=t0)

    # 1. Gamepad disconnect while armed -> IMMEDIATE E-STOP!
    wd.update_gamepad(connected=False, now=t0 + 0.01)
    assert len(estop_reasons) == 1
    assert "遥控器" in estop_reasons[0]

    # 2. Control loop hang -> E-STOP
    wd.reset_latches(now=t0 + 0.02)
    wd.update_gamepad(connected=True, now=t0 + 0.02)
    kind, reason = wd.check_once(now=t0 + 0.20)
    assert kind == "estop"
    assert "主环" in reason

    # 3. CAN consecutive drops -> E-STOP
    wd.kick_control(t0 + 0.20)
    wd.update_gamepad(connected=True, now=t0 + 0.20)
    for _ in range(cfg.safety.can_max_consecutive_drops + 1):
        wd.update_can(ok=False, now=t0 + 0.20)
    kind2, reason2 = wd.check_once(now=t0 + 0.21)
    assert kind2 == "estop"
    assert "CAN" in reason2

    # 4. Policy thread stall (>60ms) -> DAMPING_LATCHED (soft trip)
    wd.reset_latches(now=t0 + 0.50)
    wd.kick_control(t0 + 0.50)
    wd.update_can(ok=True, now=t0 + 0.50)
    wd.update_gamepad(connected=True, now=t0 + 0.50)
    wd.update_imu(connected=True, quat_wxyz=(0.99, 0.0, 0.01, 0.0), now=t0 + 0.50)
    wd.kick_policy(t0 + 0.40)  # 100ms stale
    kind3, reason3 = wd.check_once(now=t0 + 0.50)
    assert kind3 == "damping"
    assert "策略" in reason3


def test_fsm_damping_latched_releases_to_disable():
    cfg = load_deploy_config()
    fsm = DeployStateMachine(cfg)
    q0 = cfg.default_biped_policy.copy()
    fsm.request_damping(now=0.0)
    assert fsm.state == DeployState.DAMPING
    fsm.trigger_damping_latched("soft trip test", now=1.0)
    _, _, dis1, _ = fsm.compute_commands(q0, q0, now=1.5)
    assert dis1 is False  # Still softly damping
    _, _, dis2, _ = fsm.compute_commands(q0, q0, now=1.0 + cfg.safety.damping_release_s + 0.1)
    assert dis2 is True   # Released to 0xFD disable!


def test_arbiter_static_tracking_nan_and_overtemp_protections():
    cfg = load_deploy_config()
    arb = SafetyArbiter(cfg)
    transport = LocalSimTransport(cfg)
    transport.open()
    try:
        snap = transport.read_snapshot()
        j = cfg.by_name["right_knee"]
        m = snap.dm_motors[j.name]
        lo, hi = j.jnt_range_rad
        m.q, m.dq = (lo + hi) / 2, 0.0

        def step(target):
            return arb.filter_commands(
                {j.name: (j.kp_nom, j.kd_nom, target, 0.0, 0.0)}, {}, snapshot=snap, disable_slew_for_damping=True
            )

        ok, reason, batch, _ = step(m.q + cfg.safety.max_joint_pos_err_rad + 0.2)
        assert not ok and "跟踪误差" in reason and not batch
        arb.reset_history()
        arb.clear_trip()
        ok, reason, batch, _ = step(float("nan"))
        assert not ok and "NaN" in reason and not batch
        arb.clear_trip()
        m.t_mos = cfg.safety.max_mos_temp_c + 1
        ok, reason, batch, _ = step(m.q)
        assert not ok and "MOS" in reason and not batch
    finally:
        transport.close()


def test_bypass_policy_guard_skips_soft_rules_but_keeps_hardware_redlines(tmp_path):
    from runtime.control_loop import DeployRuntime

    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    rt = DeployRuntime(cfg, target="sim", deploy_mode="crawl-only", enable_gamepad=False, install_process_hooks=False)
    try:
        rt.open()
        assert rt.bypass_policy_guard is False and rt.safety_policy.enabled is True
        rt.set_bypass_policy_guard(True)
        assert rt.bypass_policy_guard is True and rt.safety_policy.enabled is False
        assert rt.telemetry_dict()["bypass_policy_guard"] is True

        # Soft watchdog damping trip is ignored (logged only)
        rt.enter_stand_up(pose_name="crawl", duration_s=0.2)
        rt._handle_watchdog_damping("IMU 通信超时")
        assert rt.fsm.state == DeployState.STAND_UP

        # Static tracking error ignored when bypass=True, while hardware redlines STILL reject!
        snap = rt.latest_snapshot
        j = cfg.by_name["left_arm_yaw"]  # DM3507 (v_max=50)
        dm_big_err = {m.name: (m.kp_nom, m.kd_nom, snap.dm_motors[m.name].q, 0.0, 0.0) for m in cfg.dm_joints}
        dm_big_err[j.name] = (j.kp_nom, j.kd_nom, snap.dm_motors[j.name].q + 2.0, 0.0, 0.0)
        ok, reason, _, _ = rt.arbiter.filter_commands(
            dm_big_err, {}, snapshot=snap, disable_slew_for_damping=True, ignore_tracking_err=True
        )
        assert ok, reason

        # Redline 1: DM3507 MIT limit overflow still rejected
        dm_mit = dict(dm_big_err)
        dm_mit[j.name] = (j.kp_nom, j.kd_nom, 0.0, 60.0, 0.0)
        ok_mit, reason_mit, _, _ = rt.arbiter.filter_commands(
            dm_mit, {}, snapshot=snap, disable_slew_for_damping=True, ignore_tracking_err=True
        )
        assert not ok_mit and "DM3507" in reason_mit

        # Redline 2: Hardware error >= 0x8 still rejected
        rt.arbiter.clear_trip()
        snap.dm_motors[j.name].err = 0x09
        ok_err, reason_err, _, _ = rt.arbiter.filter_commands(
            dm_big_err, {}, snapshot=snap, disable_slew_for_damping=True, ignore_tracking_err=True
        )
        assert not ok_err and "ERR=0x09" in reason_err

        # Redline 3: Over-temperature still rejected
        rt.arbiter.clear_trip()
        snap.dm_motors[j.name].err = 0x01
        snap.dm_motors[j.name].t_mos = 75.0
        ok_tmp, reason_tmp, _, _ = rt.arbiter.filter_commands(
            dm_big_err, {}, snapshot=snap, disable_slew_for_damping=True, ignore_tracking_err=True
        )
        assert not ok_tmp and "MOS" in reason_tmp

        # Redline 4: CAN timeout still triggers E-STOP
        rt.watchdog.kick_control()
        rt.watchdog.update_can(ok=True, max_age_ms=200.0, worst_joint="left_elbow")
        kind, wd_reason = rt.watchdog.check_once()
        assert kind == "estop" and "left_elbow" in wd_reason
    finally:
        rt.stop()
