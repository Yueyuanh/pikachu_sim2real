"""Tests for ObsAdapter parity, hold_zero masking, and V3 ONNX inference across all 4 models."""

from __future__ import annotations

from pathlib import Path
import sys
import numpy as np

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from policy_core.bundle import load_bundle
from policy_core.math_utils import quat_apply
from policy_core.observations import ObservationBuilder
from policy_core.onnx_runner import OnnxPolicySession
from runtime.config import load_deploy_config
from runtime.hardware_io import LocalSimTransport
from runtime.obs_adapter import ObsAdapter


def test_obs_adapter_and_all_four_v3_onnx_models():
    cfg = load_deploy_config()
    bundle = load_bundle(cfg.bundle_dir)
    adapter = ObsAdapter(cfg)
    builder = ObservationBuilder(bundle)
    sessions = {n: OnnxPolicySession(m.onnx_path, expected_action_dim=23) for n, m in bundle.controllers.items()}

    transport = LocalSimTransport(cfg, start_posture="biped")
    transport.open()
    try:
        snap = transport.read_snapshot()
        # Simulate non-zero gyro + pitched attitude
        snap.imu.quat_wxyz = np.array([0.76484219, 0.0, 0.64421769, 0.0], dtype=np.float64)
        snap.imu.gyro_rad_s = np.array([0.1, -0.2, 0.3], dtype=np.float64)
        state = adapter.build_robot_state(snap, step_index=5, servo_mode="full")
        expected_w = quat_apply(snap.imu.quat_wxyz, snap.imu.gyro_rad_s)
        assert np.allclose(state.root_ang_vel_w, expected_w, atol=1e-6)

        # hold_zero masks the 3 servo joints cleanly
        for j in cfg.servo_joints:
            snap.q_policy[j.policy_idx] = 0.5
            snap.dq_policy[j.policy_idx] = 1.2
        state_hz = adapter.build_robot_state(snap, step_index=5, servo_mode="hold_zero",
                                             active_default_pos=bundle.controllers["biped"].default_joint_pos)
        for j in cfg.servo_joints:
            assert state_hz.joint_pos[j.policy_idx] == 0.0
            assert state_hz.joint_vel[j.policy_idx] == 0.0

        # Verify all 4 V3 ONNX models run with finite 23-D output
        cmd = np.zeros(3, dtype=np.float32)
        prev = np.zeros(23, dtype=np.float32)
        builder.motion_down.start(state, 0)
        builder.motion_up.start(state, 0)
        for name, expected_dim in (("biped", 78), ("crawl", 80), ("transition_down", 124), ("transition_up", 124)):
            obs = builder.build(name, state, cmd, prev)
            assert obs.shape == (expected_dim,)
            assert np.isfinite(obs).all()
            out = sessions[name](obs)
            assert out.shape == (23,)
            assert np.isfinite(out).all()
    finally:
        transport.close()


def test_hold_zero_inputs_for_each_actor_and_active_feedback():
    from runtime.control_loop import DeployRuntime

    cfg = load_deploy_config()
    rt = DeployRuntime(cfg, target="sim", servo_mode="hold_zero", deploy_mode="full",
                       enable_gamepad=False, install_process_hooks=False)
    indices = [j.policy_idx for j in cfg.servo_joints]
    seen = set()

    def check_actor(name, run):
        def checked(obs):
            # V3 inputs contain contiguous joint_pos, joint_vel and actions.
            meta = rt.bundle.controllers[name]
            terms = meta.obs_terms
            offset = 0
            widths = {"command": 2 * meta.action_dim, "base_ang_vel": 3,
                      "projected_gravity": 3, "motion_anchor_ori_b": 6}
            for term in terms[:terms.index("joint_pos")]:
                offset += widths[term]
            for term in ("joint_pos", "joint_vel", "actions"):
                assert np.all(obs[offset:offset + meta.action_dim][indices] == 0), (name, term)
                offset += meta.action_dim
            seen.add(name)
            return run(obs)
        return checked

    for name, session in rt.gated.sessions.items():
        rt.gated.sessions[name] = check_actor(name, session)
    try:
        rt.open()
        for posture, mode in (("biped", "biped"), ("quad", "crawl")):
            rt.gated._start_posture = posture
            snap = rt.reset_simulation(mode)
            default = rt.bundle.controllers[mode].default_joint_pos
            snap.q_policy[indices] = 0.5
            snap.dq_policy[indices] = 1.2
            for _ in range(2):
                target, _, _ = rt.step_policy_once()
                assert not rt.safety_policy.monitor.latched, rt.safety_policy.monitor_snapshot()["reason"]
                np.testing.assert_array_equal(target[indices], default[indices])
                np.testing.assert_array_equal(rt.safety_policy.previous[indices], default[indices])
                assert np.all(rt.gated._previous_raw[mode][indices] == 0)
                assert np.all(snap.q_policy[indices] == 0.5)
            # First transition frame reads the preceding actor's absolute pose.
            rt.gated._slew.request("quad" if mode == "biped" else "biped")
            rt.step_policy_once()
            rt.step_policy_once()
        assert seen == set(rt.gated.sessions)
    finally:
        rt.stop()
