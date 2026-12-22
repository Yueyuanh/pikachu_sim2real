"""Comprehensive offline unit & end-to-end tests for 02-real2sim-pace (zero hardware)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

PACE_DIR = Path(__file__).resolve().parent.parent
if str(PACE_DIR) not in sys.path:
    sys.path.insert(0, str(PACE_DIR))

from calibration.calibrate_zero_and_dir import calibrate_one_joint  # noqa: E402
from calibration.verify_calibration import run_verification  # noqa: E402
from common.config import JointCalibration, load_pace_config, save_calibration_file  # noqa: E402
from common.hardware_io import MockOfflineRig  # noqa: E402
from common.kinematics_map import (  # noqa: E402
    check_boot_zero_sanity,
    check_coupled_interference,
    compute_calibration_from_dual_stops,
    compute_motor_zero_from_stop,
    motor_to_robot,
    robot_to_motor,
)
from common.safety_guard import (  # noqa: E402
    GuardLimits,
    MotorFeedback,
    SafetyGuard,
    SafetyTripError,
    is_hardware_fault,
)
from common.trajectory import build_full_excitation_schedule, build_safe_chirp_segment  # noqa: E402
from evaluation.evaluate_run import evaluate_pace_run  # noqa: E402
from excitation.run_excitation import run_excitation_session  # noqa: E402
from export_to_mjlab.export_identified import export_pace_results  # noqa: E402


class TestPacePipelineOffline(unittest.TestCase):
    def test_ssot_config_integrity(self) -> None:
        cfg = load_pace_config()
        self.assertEqual(len(cfg.joints), 23)
        self.assertEqual(len(cfg.resolve_joints(group="dm_20", dm_only=True)), 20)
        self.assertEqual(len(cfg.resolve_joints(group="legs_10", dm_only=True)), 10)
        self.assertEqual(len(cfg.resolve_joints(group="arms_head_10", dm_only=True)), 10)
        self.assertEqual(len(cfg.resolve_joints(group="servos_3")), 3)

        # Verify DM3507 independent MIT limits are enforced
        for jname in ("left_arm_yaw", "right_arm_yaw"):
            j = cfg.get_joint(jname)
            self.assertEqual(j.actuator, "DM3507")
            self.assertIsNotNone(j.mit_limits)
            assert j.mit_limits is not None
            self.assertAlmostEqual(j.mit_limits.p_max, 12.566, places=3)
            self.assertAlmostEqual(j.mit_limits.v_max, 50.0, places=2)
            self.assertAlmostEqual(j.mit_limits.t_max, 5.0, places=2)

        # Verify head safety limits lock out known STL collision zones
        hp = cfg.get_joint("head_pitch")
        hr = cfg.get_joint("head_roll")
        self.assertLessEqual(hp.safe_range_deg[1], 10.0 + 1e-6)
        self.assertGreaterEqual(hr.safe_range_deg[0], -10.0 - 1e-6)
        self.assertLessEqual(hr.safe_range_deg[1], 12.0 + 1e-6)

        # Verify hex ID lookup & MJCF lookup work
        self.assertEqual(cfg.get_joint("0x11").name, "left_hip_pitch")
        self.assertEqual(cfg.get_joint("left_ankle_joint").name, "left_ankle_pitch")

    def test_stop_zero_offset_and_direction_roundtrip(self) -> None:
        # Left knee stopped at -30 deg (-0.5236 rad) with 0xFE written (motor_at_ref=0.0)
        ref_urdf = math.radians(-30.0)
        for direction in (+1, -1):
            motor_zero = compute_motor_zero_from_stop(0.0, ref_urdf, direction)
            cal = JointCalibration(direction=direction, motor_zero_rad=motor_zero)
            # At stop (q_motor=0), robot angle must read exactly -30 deg
            qr, _, _ = motor_to_robot(0.0, 0.0, 0.0, cal)
            self.assertAlmostEqual(qr, ref_urdf, places=10)
            # At URDF 0 deg, motor command must equal motor_zero
            qm0, _, _ = robot_to_motor(0.0, 0.0, 0.0, cal)
            self.assertAlmostEqual(qm0, motor_zero, places=10)
            # Arbitrary angle round-trip
            for test_q in (-0.4, 0.0, 0.35, 1.2):
                qm, dqm, taum = robot_to_motor(test_q, 1.5, -2.2, cal)
                qr2, dqr2, taur2 = motor_to_robot(qm, dqm, taum, cal)
                self.assertAlmostEqual(qr2, test_q, places=10)
                self.assertAlmostEqual(dqr2, 1.5, places=10)
                self.assertAlmostEqual(taur2, -2.2, places=10)

    def test_dual_stop_auto_direction_and_offset(self) -> None:
        urdf_lo = math.radians(-30.0)
        urdf_hi = math.radians(90.0)
        for true_dir, true_zero in ((+1, 0.85), (-1, -1.23)):
            m_lo = true_zero + true_dir * urdf_lo
            m_hi = true_zero + true_dir * urdf_hi
            res = compute_calibration_from_dual_stops(m_lo, m_hi, urdf_lo, urdf_hi)
            self.assertEqual(res.direction, true_dir)
            self.assertAlmostEqual(res.motor_zero_rad, true_zero, places=10)
            self.assertAlmostEqual(res.span_error_rad, 0.0, places=10)

    def test_boot_sanity_and_coupled_interference(self) -> None:
        cfg = load_pace_config()
        joints = cfg.resolve_joints(group="head_dm")
        # Out-of-bounds boot angle (e.g. lost multi-turn zero reading +120 deg)
        issues = check_boot_zero_sanity({"head_pitch": math.radians(120.0), "head_roll": 0.0}, joints)
        self.assertTrue(any("head_pitch" in s for s in issues))

        # Coupled interference triggers on head pitch > +12 deg or arm roll > +32 deg
        warns = check_coupled_interference(
            {"head_pitch": math.radians(18.0), "left_arm_roll": math.radians(40.0)}
        )
        self.assertEqual(len(warns), 2)

    def test_safety_guard_faults_and_bug017_overlay(self) -> None:
        cfg = load_pace_config()
        j = cfg.get_joint("left_arm_yaw")  # 0x33 -> high nibble 0x3
        # Damiao ID high nibble overlay (err=0x3) must NOT be treated as hardware fault
        self.assertFalse(is_hardware_fault(0x3))
        self.assertFalse(is_hardware_fault(0x1))
        self.assertTrue(is_hardware_fault(0x8))
        self.assertTrue(is_hardware_fault(0xB))

        guard = SafetyGuard([j], GuardLimits(max_tracking_err_deg=15.0, max_mos_temp_c=68.0))
        ok_fb = {
            j.name: MotorFeedback(
                joint_name=j.name,
                q_motor=0.0,
                dq_motor=0.0,
                tau_motor=0.0,
                q_robot=0.0,
                dq_robot=0.0,
                tau_robot=0.0,
                err=0x3,
                t_mos=35.0,
                t_rotor=32.0,
                age_ms=1.0,
                fresh=True,
            )
        }
        guard.check_step(ok_fb, {j.name: 0.05})

        # Tracking divergence trips guard
        with self.assertRaises(SafetyTripError) as ctx:
            guard.check_step(ok_fb, {j.name: math.radians(25.0)})
        self.assertEqual(ctx.exception.code, "TRACKING_DIVERGENCE")

        # Hardware over-temp trips guard
        hot_fb = {j.name: MotorFeedback(**{**ok_fb[j.name].__dict__, "t_mos": 72.0})}
        with self.assertRaises(SafetyTripError) as ctx2:
            guard.check_step(hot_fb, {j.name: 0.0})
        self.assertEqual(ctx2.exception.code, "OVER_TEMP_MOS")

    def test_trajectory_strictly_inside_safe_box(self) -> None:
        cfg = load_pace_config()
        joints = cfg.resolve_joints(group="dm_20", dm_only=True)
        _, chirp = build_safe_chirp_segment(joints, duration_s=6.0, dt=0.005, amp_scale=1.0)
        for idx, j in enumerate(joints):
            lo, hi = j.safe_range_rad
            self.assertGreaterEqual(float(np.min(chirp[:, idx])), lo - 1e-6)
            self.assertLessEqual(float(np.max(chirp[:, idx])), hi + 1e-6)

        sched = build_full_excitation_schedule(
            joints,
            [j.chirp_center_rad for j in joints],
            dt=0.005,
            chirp_duration_s=4.0,
        )
        self.assertGreater(sched.chirp_end_idx, sched.chirp_start_idx)
        self.assertEqual(sched.q_des_robot.shape[1], 20)

    def test_stage_and_calibration_gates_block_unsafe_runs(self) -> None:
        cfg = load_pace_config()
        legs = cfg.resolve_joints(group="leg_l", dm_only=True)
        rig = MockOfflineRig(legs)
        with rig:
            # L2_single must reject >1 joint
            with self.assertRaises(ValueError):
                run_excitation_session(
                    cfg, legs, rig, stage="L2_single", group_label="leg_l", is_mock=True
                )
            # Real mode with unverified calibration must be blocked
            with self.assertRaises(RuntimeError) as ctx:
                run_excitation_session(
                    cfg,
                    [legs[0]],
                    rig,
                    stage="L2_single",
                    group_label="single",
                    is_mock=False,
                    auto_confirm=True,
                )
            self.assertIn("标定门禁拦截", str(ctx.exception))

    def test_end_to_end_calibrate_collect_resample_evaluate_export(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            cfg = load_pace_config()
            legs = cfg.resolve_joints(group="legs_10", dm_only=True)

            # 1) Simulate inverted motor directions & stop offsets on mock hardware
            true_dirs = {j.name: (-1 if i % 2 else 1) for i, j in enumerate(legs)}
            true_zeros = {j.name: 0.35 * (i % 3 - 1) for i, j in enumerate(legs)}
            rig = MockOfflineRig(
                legs,
                dt=0.005,
                delay_steps=2,
                noise_std_rad=0.0002,
                override_true_dir=true_dirs,
                override_true_motor_zero=true_zeros,
            )

            # 2) Run interactive dual-stop calibration automatically for all 10 leg joints
            answers = iter(["", "", "y"] * len(legs))
            with rig:
                for j in legs:
                    ok = calibrate_one_joint(
                        rig,
                        j,
                        mode="dual_stop",
                        input_fn=lambda _prompt: next(answers),
                        mock_rig=rig,
                    )
                    self.assertTrue(ok)
                    self.assertEqual(j.calibration.direction, true_dirs[j.name])
                    expected_eff_zero = true_zeros[j.name] - true_dirs[j.name] * rig.phys[j.name].encoder_bias
                    self.assertAlmostEqual(j.calibration.motor_zero_rad, expected_eff_zero, places=3)

                # Save & reload calibration YAML
                cal_out = tmp_dir / "joint_calibration.yaml"
                save_calibration_file(cfg, calibration_path=cal_out)
                cfg2 = load_pace_config(calibration_path=cal_out)
                legs2 = cfg2.resolve_joints(group="legs_10", dm_only=True)

                # Verify read-only health check passes with new calibration
                rig_verify = MockOfflineRig(
                    legs2,
                    dt=0.005,
                    override_true_dir=true_dirs,
                    override_true_motor_zero=true_zeros,
                )
                with rig_verify:
                    passed, issues = run_verification(legs2, rig_verify)
                    self.assertTrue(passed, f"Unexpected verify issues: {issues}")

                    # 3) Run L4_half formal collection & 200Hz resampling
                    meta = run_excitation_session(
                        cfg2,
                        legs2,
                        rig_verify,
                        stage="L4_half",
                        group_label="legs_10",
                        duration_s=20.0,
                        output_root=tmp_dir / "runs",
                        is_mock=True,
                        allow_unverified_mock=False,  # Must pass real verified gate!
                    )
                    self.assertFalse(meta["aborted"])
                    qc = meta["resample_qc"]
                    self.assertIsNotNone(qc)
                    self.assertTrue(qc["passed"], f"QC failed: {qc['reasons']}")
                    pt_path = qc["output_pt"]
                    self.assertIsNotNone(pt_path)
                    self.assertTrue(Path(pt_path).exists())

            # 4) Verify generated chirp_data.pt passes upstream mjlab.sysid validator
            mjlab_py = Path(cfg.pace_cfg["mjlab"]["python_bin"])
            if mjlab_py.exists():
                check_code = (
                    "import sys, torch; "
                    "from mjlab.sysid.cli import validate_trajectory_data; "
                    "d = torch.load(sys.argv[1], map_location='cpu', weights_only=True); "
                    "t, m, tgt = validate_trajectory_data(d, physics_dt=0.005, joint_count=10); "
                    "print(len(t), tuple(m.shape), tuple(tgt.shape))"
                )
                res = subprocess.run(
                    [str(mjlab_py), "-c", check_code, str(pt_path)],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(res.returncode, 0, f"mjlab validator failed: {res.stderr}")

            # 5) Verify evaluation & export pipeline
            fake_fit_dir = tmp_dir / "fit_run"
            fake_fit_dir.mkdir()
            summary = {
                "schema_version": 2,
                "source_backend": "mock",
                "joint_order": [j.mjcf_name for j in legs],
                "dt": 0.005,
                "best_score": 0.001,
                "best_params": {
                    "armature": [0.012] * 10,
                    "damping": [0.35] * 10,
                    "friction": [0.14] * 10,
                    "bias": [0.005] * 10,
                    "delay_steps": 2,
                },
            }
            (fake_fit_dir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
            (fake_fit_dir / "held_out_validation.json").write_text(json.dumps({
                "passed": True, "cross_gain": True, "source_backend": "mock"
            }))
            ev = evaluate_pace_run(fake_fit_dir)
            self.assertTrue(ev["passed"])

            exp_yaml = tmp_dir / "identified_pace.yaml"
            exp_json = tmp_dir / "v038_pace_export.json"
            exp = export_pace_results([fake_fit_dir], identified_yaml_path=exp_yaml, mjlab_export_json=exp_json)
            self.assertEqual(exp["exported_joint_count"], 10)
            self.assertTrue(exp_yaml.exists())
            self.assertTrue(exp_json.exists())


if __name__ == "__main__":
    unittest.main()
