"""Tests for SSOT config, deploy_safety.yaml freshness, L0 audit, and SHA-256 stamp."""

from __future__ import annotations

from pathlib import Path
import sys
import numpy as np

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from policy_core.bundle import load_bundle
from preflight.check_static_ssot import run_l0_audit
from preflight.stamp import verify_stamp, write_stamp
from runtime.config import load_deploy_config


def test_default_real_deploy_bundle_keeps_v51_biped_and_uses_v5_crawl():
    cfg = load_deploy_config()
    assert cfg.bundle_id == "v0385_pace_v5_1_biped"
    b = load_bundle(cfg.bundle_dir)
    v5 = load_bundle(cfg.bundle_dir.parent / "v0385_pace_v5")
    v51 = load_bundle(cfg.bundle_dir.parent / "v0385_pace_v5_1")
    # Only biped stays on V5.1
    assert b.controllers["biped"].onnx_path == v51.controllers["biped"].onnx_path
    assert b.controllers["biped"].experiment == v51.controllers["biped"].experiment
    # Crawl and all other models use V5 (including V5 crawl action_scale)
    for key in ("crawl", "transition_down", "transition_up"):
        assert b.controllers[key].onnx_path == v5.controllers[key].onnx_path
        assert b.controllers[key].experiment == v5.controllers[key].experiment
        assert np.allclose(b.controllers[key].action_scale, v5.controllers[key].action_scale)
    assert set(b.extended_controllers.keys()) == set(v5.extended_controllers.keys())
    for key in v5.extended_controllers:
        assert b.extended_controllers[key].onnx_path == v5.extended_controllers[key].onnx_path
    # Verify optimized crawl -> biped transition config loads cleanly
    from policy_core.gating import GatedController
    gc = GatedController(b, start_posture="quad", transitions_yaml=b.default_transitions_yaml)
    assert gc.config.up_endpoint_mix == 0.0
    assert gc.config.up_handoff_blend_steps == 25
    assert gc.config.crawl_align_enabled is True


def test_v51_biped_crawl_up_align_squares_staggered_stance_and_stands_up():
    """Real-world 113130 regression: staggered crawl (|lh+rh|>6°) must auto-align then transition cleanly."""
    import mujoco
    from runtime.control_loop import DeployRuntime

    cfg = load_deploy_config()
    rt = DeployRuntime(
        cfg,
        target="sim",
        deploy_mode="full",
        servo_mode="hold_zero",
        enable_gamepad=False,
        install_process_hooks=False,
        head_backlash=True,
    )
    try:
        rt.open()
        rig = rt.transport._rig
        rig.model.geom_friction[:, 0] *= 2.5
        rt.enter_stand_up(pose_name="crawl", duration_s=0.3)
        t = rt.fsm.state_entered_at
        for _ in range(80):
            t += 0.005
            rt.step_control_once(now=t)
        rt.enter_rl_policy(posture="crawl")
        t = rt.fsm.state_entered_at

        # Inject 113130-like staggered hip asymmetry (~10° difference)
        lh_id = mujoco.mj_name2id(rig.model, mujoco.mjtObj.mjOBJ_JOINT, "left_hip_pitch_joint")
        rh_id = mujoco.mj_name2id(rig.model, mujoco.mjtObj.mjOBJ_JOINT, "right_hip_pitch_joint")
        rig.data.qpos[rig.model.jnt_qposadr[lh_id]] = np.radians(97.1)
        rig.data.qpos[rig.model.jnt_qposadr[rh_id]] = np.radians(-107.6)
        rig.data.qvel[:] = 0.0
        mujoco.mj_forward(rig.model, rig.data)
        t += 0.005
        rt.step_control_once(now=t)

        rt.request_posture_switch("biped")
        rt.step_policy_once()
        # Must enter pre-alignment pending phase instead of jumping straight into transition_up
        assert rt.gated._pending_request == "biped"
        assert rt.gated.base._crawl_align_phase == "step"

        saw_transition_up = False
        asym_at_up_start = None
        for _ in range(460):
            rt.step_policy_once()
            for _ in range(4):
                t += 0.005
                rt.step_control_once(now=t)
            if not saw_transition_up and rt.gated.direction == "up":
                saw_transition_up = True
                snap = rt._latest_snapshot
                asym_at_up_start = abs(np.degrees(snap.q_policy[8] + snap.q_policy[13]))
        assert saw_transition_up
        assert asym_at_up_start is not None and asym_at_up_start < 5.0, f"asym={asym_at_up_start}"
        assert rt.gated.active_mode == "biped" and rt.gated.direction is None
        assert rt.fsm.state.value == "RL_POLICY"
        assert float(rig.data.qpos[2]) > 0.20
    finally:
        rt.stop()


def test_config_loads_and_matches_ssot_mit_limits():
    cfg = load_deploy_config()
    assert len(cfg.joints) == 23
    assert len(cfg.dm_joints) == 20
    assert len(cfg.servo_joints) == 3
    assert cfg.external_gear_ratio == 1.0
    assert cfg.low_level_freq_hz >= 200.0
    assert cfg.default_mode == "full"
    assert cfg.default_servo_mode == "full"

    # DM3507 redline
    for name in ("left_arm_yaw", "right_arm_yaw"):
        j = cfg.by_name[name]
        assert j.actuator == "DM3507"
        assert j.mit_limits is not None
        assert abs(j.mit_limits.p_max - 12.566) < 1e-3
        assert j.mit_limits.v_max == 50.0
        assert j.mit_limits.t_max == 5.0
        # V3/V4 nominal kp=11.6502; V4-Opt/V5 real-deploy aligned kp=7.0
        assert abs(j.kp_nom - 7.0) < 1e-2 or abs(j.kp_nom - 11.6502) < 1e-2

    # DM4310/P redline
    for j in cfg.dm_joints:
        if j.actuator in ("DM4310", "DM4310P"):
            assert j.mit_limits is not None
            assert abs(j.mit_limits.p_max - 12.5) < 1e-3
            assert j.mit_limits.v_max == 30.0
            assert j.mit_limits.t_max == 10.0

    # Permutation round-trip
    vec = np.arange(23, dtype=np.float32)
    assert np.array_equal(cfg.policy_to_real(cfg.real_to_policy(vec)), vec)

    # Crawl init pose is inside scene.xml joint limits (no soft_limit clamping)
    crawl_pose, overflows = cfg.compute_crawl_pose()
    assert len(overflows) == 0
    for j in cfg.policy_joints:
        assert j.jnt_range_rad[0] - 1e-6 <= crawl_pose[j.policy_idx] <= j.jnt_range_rad[1] + 1e-6
        assert j.soft_limit_rad == j.jnt_range_rad


def test_l0_audit_passes_with_contract_19_19():
    cfg = load_deploy_config()
    res = run_l0_audit(cfg, run_contract_script=True)
    assert res["passed"] is True, res
    assert res["fail_count"] == 0
    contract_chk = next(c for c in res["checks"] if "verify_contract.py" in c["name"])
    assert contract_chk["status"] == "pass"
    assert "19/19" in contract_chk["detail"]


def test_stamp_write_verify_and_tamper_detection(tmp_path):
    cfg = load_deploy_config()
    stamp_file = tmp_path / "preflight_pass.json"
    stages = {k: {"passed": True} for k in ("L0", "L1", "L2", "L3")}
    doc = write_stamp(cfg, stages=stages, stamp_path=stamp_file)
    assert doc["all_required_passed"] is True

    ok, info = verify_stamp(cfg, stamp_path=stamp_file)
    assert ok is True, info

    # Tamper saved hash to simulate config/ONNX drift
    text = stamp_file.read_text(encoding="utf-8")
    tampered = text.replace(next(iter(doc["hashes"].values())), "0" * 64, 1)
    stamp_file.write_text(tampered, encoding="utf-8")
    ok2, info2 = verify_stamp(cfg, stamp_path=stamp_file)
    assert ok2 is False
    assert "失效" in info2["reason"]
