"""Tests for ObsAdapter parity, hold_zero masking, and V3/V4 ONNX inference across all 4 models."""

from __future__ import annotations

from pathlib import Path
import sys
import numpy as np
import pytest

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from policy_core.bundle import BUNDLE_DIRS, load_bundle
from policy_core.math_utils import quat_apply
from policy_core.observations import ObservationBuilder
from policy_core.onnx_runner import OnnxPolicySession
from runtime.config import load_deploy_config
from runtime.hardware_io import LocalSimTransport
from runtime.obs_adapter import ObsAdapter


@pytest.mark.parametrize("version", ["v3", "v4", "v4h15"])
def test_obs_adapter_and_all_four_onnx_models(version):
    cfg = load_deploy_config(bundle_dir=BUNDLE_DIRS[version])
    bundle = load_bundle(cfg.bundle_dir)
    assert bundle.short_version == version
    h = 15 if version == "v4h15" else 1
    assert bundle.controllers["biped"].history_length == h
    if version in ("v4", "v4h15"):
        baseline = load_bundle(BUNDLE_DIRS["v3"])
        assert bundle.controllers["biped"].onnx_path != baseline.controllers["biped"].onnx_path
        assert bundle.controllers["biped"].experiment == ("V4-R08-extend1" if h == 1 else "V4-R07-extend15")
        for mode in ("crawl", "transition_down", "transition_up"):
            assert bundle.controllers[mode].onnx_path == baseline.controllers[mode].onnx_path
        np.testing.assert_array_equal(
            bundle.controllers["biped"].action_scale, baseline.controllers["biped"].action_scale
        )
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

        # Verify all 4 ONNX models run with finite 23-D output
        cmd = np.zeros(3, dtype=np.float32)
        prev = np.zeros(23, dtype=np.float32)
        builder.motion_down.start(state, 0)
        builder.motion_up.start(state, 0)
        for name, expected_dim in (("biped", 78 * h), ("crawl", 80), ("transition_down", 124), ("transition_up", 124)):
            obs = builder.build(name, state, cmd, prev)
            assert obs.shape == (expected_dim,)
            assert np.isfinite(obs).all()
            out = sessions[name](obs)
            assert out.shape == (23,)
            assert np.isfinite(out).all()
        if h == 15:
            # Only the newest command slot changes. Reset must drop the earlier episode.
            cmd[0] = .15
            obs = builder.build("biped", state, cmd, prev)
            np.testing.assert_array_equal(obs[-45:-3], np.zeros(42))
            np.testing.assert_array_equal(obs[-3:], cmd)
            builder.reset()
            initial = builder.build("biped", state, cmd, prev)
            np.testing.assert_array_equal(initial[-45:], np.tile(cmd, 15))
            single = ObservationBuilder(baseline).build("biped", state, cmd, prev)
            blocks = np.split(single, [3, 6, 29, 52, 75])
            np.testing.assert_array_equal(initial, np.concatenate([np.tile(x, 15) for x in blocks]))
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
                if name in ("transition_down", "transition_up"):
                    player = (
                        rt.gated.obs_builder.motion_down
                        if name == "transition_down"
                        else rt.gated.obs_builder.motion_up
                    )
                    ref_q = player.joint_pos[player.frame]
                    ref_dq = player.joint_vel[player.frame]
                    if term == "joint_pos":
                        expected = (ref_q - meta.default_joint_pos)[indices]
                    elif term == "joint_vel":
                        expected = ref_dq[indices]
                    else:
                        scale = meta.action_scale[indices]
                        safe_scale = np.where(scale != 0.0, scale, 1.0)
                        expected = np.where(
                            scale != 0.0,
                            (ref_q[indices] - meta.default_joint_pos[indices]) / safe_scale,
                            0.0,
                        )
                    np.testing.assert_allclose(obs[offset:offset + meta.action_dim][indices], expected, atol=1e-5)
                else:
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


def test_real_hardware_unmounted_tail_neutral_and_shadow_crawl(tmp_path):
    """Regression test for BUG-098 (unmounted tail OOD/tracking trip) and BUG-099 (crawl gravity sign & jitter)."""
    from dataclasses import replace
    from runtime.control_loop import DeployRuntime
    from runtime.hardware_io import (
        DmMotorState,
        HardwareSnapshot,
        ImuState,
        RobotHardwareInterface,
        ServoState,
    )

    cfg = replace(load_deploy_config(), recordings_dir=tmp_path)
    bundle = load_bundle(cfg.bundle_dir)
    crawl_def = bundle.controllers["crawl"].default_joint_pos

    # Build a realistic real-hardware crawl snapshot: tail_pitch/tail_yaw hardcoded 0.0, head_yaw live (-0.10 rad)
    q_real = crawl_def.astype(np.float32).copy()
    head_yaw_idx = cfg.by_name["head_yaw"].policy_idx
    tail_pitch_idx = cfg.by_name["tail_pitch"].policy_idx
    tail_yaw_idx = cfg.by_name["tail_yaw"].policy_idx
    q_real[head_yaw_idx] = -0.10
    q_real[tail_pitch_idx] = 0.0
    q_real[tail_yaw_idx] = 0.0
    crawl_quat = np.array([0.7477, 0.0027, 0.6638, 0.0174], dtype=np.float64)
    crawl_quat /= np.linalg.norm(crawl_quat)

    def make_real_snap(ts: float) -> HardwareSnapshot:
        return HardwareSnapshot(
            timestamp_s=ts,
            sim_time_s=ts,
            q_policy=q_real.copy(),
            dq_policy=np.zeros(23, dtype=np.float32),
            tau_policy=np.zeros(23, dtype=np.float32),
            t_mos_policy=np.full(23, 30.0, dtype=np.float32),
            t_rotor_policy=np.full(23, 30.0, dtype=np.float32),
            err_policy=np.zeros(23, dtype=np.int32),
            online_policy=np.ones(23, dtype=bool),
            dm_motors={j.name: DmMotorState(name=j.name, q=float(q_real[j.policy_idx]), online=True, age_ms=2.0) for j in cfg.dm_joints},
            servos={j.name: ServoState(name=j.name, servo_id=int(j.servo_id or 0), q=float(q_real[j.policy_idx]), online=True, age_ms=5.0) for j in cfg.servo_joints},
            imu=ImuState(quat_wxyz=crawl_quat.copy(), gyro_rad_s=np.zeros(3), acc_m_s2=np.array([-9.65, 0.25, 1.15]), rate_hz=100.0, online=True, age_ms=2.0),
            source="real_hardware",
        )

    # 1) ObsAdapter: mask_unmounted_tail=True masks tail_pitch/tail_yaw, while full real_hardware
    # with mask_unmounted_tail=False passes all 3 servos' live feedback.
    adapter = ObsAdapter(cfg)
    rstate_masked = adapter.build_robot_state(
        make_real_snap(0.0),
        step_index=0,
        servo_mode="full",
        active_default_pos=crawl_def,
        mask_unmounted_tail=True,
    )
    assert set(rstate_masked.neutral_joint_indices) == {tail_pitch_idx, tail_yaw_idx}
    assert np.isclose(rstate_masked.joint_pos[tail_pitch_idx], crawl_def[tail_pitch_idx])
    assert np.isclose(rstate_masked.joint_pos[head_yaw_idx], -0.10)

    rstate_live = adapter.build_robot_state(
        make_real_snap(0.0),
        step_index=0,
        servo_mode="full",
        active_default_pos=crawl_def,
        mask_unmounted_tail=False,
    )
    assert rstate_live.neutral_joint_indices == ()
    assert np.isclose(rstate_live.joint_pos[tail_pitch_idx], 0.0)
    assert np.isclose(rstate_live.joint_pos[head_yaw_idx], -0.10)

    # Non-real snapshot in full mode must NOT mask tail_pitch/tail_yaw
    sim_snap = make_real_snap(0.0)
    sim_snap.source = "local_sim"
    sim_state = adapter.build_robot_state(
        sim_snap, step_index=0, servo_mode="full", active_default_pos=crawl_def
    )
    assert sim_state.neutral_joint_indices == ()
    assert sim_state.joint_pos[tail_pitch_idx] == 0.0

    # Set tail_pitch to its crawl nominal pose for live all-3-servo shadow & policy parity check
    q_real[tail_pitch_idx] = crawl_def[tail_pitch_idx]

    # 2) DeployRuntime shadow crawl + live _step_policy on real_hardware transport in servo_mode="full"
    class FakeRealTransport(RobotHardwareInterface):
        backend_name = "real_hardware"
        is_real_hardware = True

        def __init__(self, c):
            super().__init__(c)
            self._t = 0.0

        def open(self) -> None:
            self._is_open = True

        def close(self) -> None:
            self._is_open = False

        def read_snapshot(self) -> HardwareSnapshot:
            self._t += 0.02
            return make_real_snap(self._t)

        def enable_motors(self, joint_names=None):
            return []

        def disable_all(self, repeats: int = 3) -> HardwareSnapshot:
            return self.read_snapshot()

    rt = DeployRuntime(
        cfg,
        transport=FakeRealTransport(cfg),
        target="real",
        deploy_mode="crawl-only",
        servo_mode="full",
        enable_gamepad=False,
        install_process_hooks=False,
    )
    try:
        rt.open()
        # Shadow eval (BUG-098 + BUG-099)
        res = rt.run_shadow_inference_eval(posture="crawl", duration_s=0.3, sample_hz=50.0)
        assert res["all_finite"] is True
        assert res["safety_trips"] == 0, res
        assert res["imu_align_err_deg"] < 5.0, res
        assert res["max_jitter_deg"] < 2.0, res
        # Raw training crawl pose is within scene.xml joint limits (zero measured violations)
        assert not res["measured_violations"], res
        assert res["verdict"] in ("PASS", "WARN"), res
        assert res["protected_frames"] == 0 and res["valid_frames"] == res["num_frames"]
        assert res["startup_deg"] > res["max_jitter_deg"] and res["measured_step_deg"] == 0

        # Live _step_policy in crawl mode must also stay unlatched across multiple frames
        rt.gated._start_posture = "quad"
        rt.safety_policy.restart()
        for _ in range(10):
            target, kp_s, _ = rt.step_policy_once()
            assert kp_s == 1.0
            assert not rt.safety_policy.monitor.latched, rt.safety_policy.monitor.reason
            assert np.isfinite(target[tail_pitch_idx])
    finally:
        rt.stop()
