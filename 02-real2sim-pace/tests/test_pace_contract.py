"""Targeted tests for the migrated controller/data/stop contract. No USB is opened."""
from contextlib import redirect_stdout
from dataclasses import replace
from datetime import datetime, timezone
import io
import json
from pathlib import Path
import sys
import tempfile
from threading import Event
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

PACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PACE), str(PACE.parent)]
from common.config import load_pace_config
from common.experiment_contract import experiment_joints
from common.hardware_io import DMCanFDRig, MockOfflineRig
from common.operator_gate import REQUIRED_CHECKS, validate_operator_record
from common.trajectory import build_cosine_ramp
from common.safety_guard import GuardLimits, SafetyGuard, SafetyTripError
from excitation.resample_to_pace import resample_raw_log_to_pace
from excitation.run_excitation import main, run_excitation_session
from pace_fit.mujoco_fit import load_dataset, replay
from export_to_mjlab.export_identified import export_pace_results
from digital_twin.core.pace_rig import MujocoPaceRig
from digital_twin.core.pd_tuner import PDBatchRunner


class TestPaceFeedbackAndAmplitude(unittest.TestCase):
    def test_real_driver_feedback_reaches_guard_without_usb(self):
        cfg = load_pace_config()
        j = cfg.get_joint("right_arm_yaw")
        rig = DMCanFDRig(cfg, [j])
        rig._register_motor(Mock(), j, j.channel)
        motor = rig._motors[j.name]
        limits = GuardLimits()
        for err, mos, rotor, code in [
            (1, 33, 29, None),
            (0xB, 77, 44, "HW_FAULT"),
            (1, limits.max_mos_temp_c, 44, "OVER_TEMP_MOS"),
            (1, 33, limits.max_rotor_temp_c, "OVER_TEMP_ROTOR"),
        ]:
            with self.subTest(code=code):
                motor.recv_data(0., 0., 0., err=err, t_mos=mos, t_rotor=rotor)
                feedback = rig._collect_feedback(0)
                fb = feedback[j.name]
                self.assertTrue(fb.fresh)
                self.assertEqual((fb.err, fb.t_mos, fb.t_rotor), (err, mos, rotor))
                guard = SafetyGuard([j], limits)
                if code is None:
                    guard.check_step(feedback)
                else:
                    with self.assertRaises(SafetyTripError) as caught:
                        guard.check_step(feedback, active_names=set())
                    self.assertEqual(caught.exception.code, code)

    def test_pd_sine_amplitude_is_independent_of_pace(self):
        j = load_pace_config().get_joint("right_arm_yaw")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pd.yaml"
            for sine in (0, 1, 30):
                pd = dict(real_tuned=True, real_kp=2., real_kd=.3, sine_amp_deg=sine)
                path.write_text(yaml.safe_dump({"joints": {j.name: pd}}))
                for twin_l3, expected in [(False, j.chirp_amp_rad), (True, j.twin_l3_amp_rad)]:
                    actual, = experiment_joints([j], path, twin_l3=twin_l3)
                    self.assertEqual(actual.chirp_amp_rad, expected)
                    self.assertEqual((actual.test_kp, actual.test_kd), (2., .3))
            with self.assertRaises(ValueError):
                experiment_joints([replace(j, chirp_amp_rad=float("nan"))], path)

    def test_l3_preflight_switches_amplitude_only_in_twin(self):
        from web.workbench import PaceWebWorkbench
        wb = PaceWebWorkbench()
        payload = dict(stage="L3_limb", group="arm_r")
        with patch("web.workbench.check_schedule_geometry", return_value={"min_clearance_mm": 8.}):
            enlarged = dict(payload, twin_l3=True)
            twin = wb.run_geometry_preflight(enlarged)
            rehearsal = wb.run_geometry_preflight(payload)
            wb.mode = "hardware"
            real = wb.run_geometry_preflight(payload)
            self.assertEqual(rehearsal["chirp_ranges_deg"], real["chirp_ranges_deg"])
            with self.assertRaisesRegex(ValueError, "仅开放给数字孪生"):
                wb.run_geometry_preflight(enlarged)
            with self.assertRaisesRegex(ValueError, "仅开放给数字孪生"):
                wb.start_collection(enlarged)
            single = wb.run_geometry_preflight(dict(stage="L2_single", joints=["right_arm_yaw"]))
            wb.mode = "twin_remote"
            self.assertEqual(single["chirp_ranges_deg"], wb.run_geometry_preflight(
                dict(stage="L2_single", joints=["right_arm_yaw"]))["chirp_ranges_deg"])
        name = "right_arm_yaw"
        self.assertAlmostEqual(twin["chirp_ranges_deg"][name][1], 14., places=2)
        self.assertAlmostEqual(real["chirp_ranges_deg"][name][1], 5.6, places=2)
        self.assertAlmostEqual(real["chirp_ranges_deg"][name][0], 0., places=2)

    def test_cli_rejects_twin_amplitudes_on_hardware_and_other_stages(self):
        for backend, stage in [("hardware", "L3_limb"), ("twin", "L2_single")]:
            with self.assertRaisesRegex(ValueError, "仅开放给数字孪生"):
                main(["--backend", backend, "--stage", stage, "--joints", "right_arm_yaw", "--twin-l3"])

    def test_hardware_session_rejects_enlarged_record_before_io(self):
        cfg = load_pace_config()
        joints = experiment_joints(cfg.resolve_joints(group="arm_r"), twin_l3=True)
        rig = Mock()
        with patch("excitation.run_excitation.assert_mapping_matches"):
            with self.assertRaisesRegex(ValueError, "超过实机 PACE 配置"):
                run_excitation_session(cfg, joints, rig, stage="L3_limb", group_label="arm_r")
        self.assertEqual(rig.mock_calls, [])


class TestWebCollectionEntry(unittest.TestCase):
    def setUp(self):
        self.cfg = load_pace_config()
        j, = experiment_joints([self.cfg.get_joint("left_knee")])
        self.j = replace(j, calibration=replace(j.calibration, verified_direction=True, verified_zero=True))
        self.rig = MockOfflineRig([self.j], noise_std_rad=0)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    @patch("excitation.run_excitation.assert_mapping_matches")
    @patch("common.geometry_preflight.check_schedule_geometry", side_effect=AssertionError("unexpected STL"))
    def test_web_train_and_validation_ramp_only_selected_joint(self, scan, mapping):
        from web.workbench import PaceWebWorkbench
        wb = PaceWebWorkbench(datasets_root=self.root)
        wb.mode = "hardware"
        j = self.j
        center = j.chirp_center_rad
        dt = self.cfg.runtime["pace_dt_s"]
        for kind in ("train", "cross_gain_val"):
            self.rig.set_physical_pose(j.name, center - 0.1 + self.rig.phys[j.name].encoder_bias)
            with (self.subTest(kind=kind), redirect_stdout(io.StringIO()),
                  patch.object(wb, "_resolve_experiment_joints", return_value=(self.cfg, [j], j.name)),
                  patch("web.workbench.validate_operator_record"),
                  patch("web.workbench.query_twin_bridge_status", return_value={"connected": False}),
                  patch("web.workbench.DMCanFDRig", return_value=self.rig),
                  patch("excitation.run_excitation.time") as clock):
                clock.monotonic.side_effect = lambda: clock.now
                clock.now = 0.
                clock.sleep.side_effect = lambda seconds: setattr(clock, "now", clock.now + seconds)
                wb.start_collection(dict(stage="L2_single", round_kind=kind, duration_s=3., confirm_enable=True))
                wb._worker_thread.join(timeout=15)
                self.assertTrue(wb._job["ok"], wb._job["message"])
                meta = wb._job["result"]
                self.assertIsNone(meta["geometry_preflight"])
                self.assertEqual(meta["joint_names"], [j.name])
                self.assertEqual(meta["group"], j.name + ("_val" if kind == "cross_gain_val" else ""))
                with np.load(Path(meta["run_dir"]) / "raw_hardware_log.npz") as raw:
                    ramp = raw["q_des_robot"][raw["phase_labels"] == "goto_neutral", 0]
                    self.assertAlmostEqual(ramp[0], center - 0.1)
                    self.assertAlmostEqual(ramp[-1], center)
                    self.assertTrue(np.all(np.diff(ramp) >= 0))
                    self.assertLessEqual(np.diff(ramp).max() / dt, self.cfg.runtime["goto_neutral_max_vel_rad_s"])
                    self.assertGreaterEqual((len(ramp)-1)*dt, self.cfg.runtime["goto_neutral_duration_s"])
                self.assertFalse(self.rig.phys[j.name].enabled)
        scan.assert_not_called()
        self.assertEqual(mapping.call_count, 2)

    @patch("excitation.run_excitation.assert_mapping_matches")
    def test_web_stop_during_prewrite_prevents_enable(self, _mapping):
        stop = Event()
        with (redirect_stdout(io.StringIO()),
              patch.object(self.rig, "send_mit_robot", side_effect=lambda *a, **kw: stop.set()),
              patch.object(self.rig, "enable_joints") as enable):
            result = run_excitation_session(self.cfg, [self.j], self.rig, stage="L2_single",
                group_label=self.j.name, output_root=self.root, auto_confirm=True,
                stop_event=stop, check_geometry=False)
            enable.assert_not_called()
            self.assertTrue(result["aborted"])
            self.assertIn("USER_STOP", result["abort_reason"])
            self.assertEqual(result["executed_steps"], 0)

    @patch("excitation.run_excitation.assert_mapping_matches")
    def test_web_rejects_stale_start_and_cli_still_scans(self, _mapping):
        args = dict(stage="L2_single", group_label=self.j.name, output_root=self.root)
        with patch("common.geometry_preflight.check_schedule_geometry", side_effect=ValueError("STL blocked")):
            with self.assertRaisesRegex(ValueError, "STL blocked"):
                run_excitation_session(self.cfg, [self.j], self.rig, **args)
        fb = self.rig.refresh_all()
        stale = {self.j.name: replace(fb[self.j.name], fresh=False)}
        with (patch.object(self.rig, "refresh_all", side_effect=[fb, stale]),
              patch.object(self.rig, "enable_joints") as enable):
            with self.assertRaisesRegex(RuntimeError, "新鲜关节反馈"):
                run_excitation_session(self.cfg, [self.j], self.rig, check_geometry=False, **args)
            enable.assert_not_called()


class TestPaceContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.tmp.name)
        cls.cfg = load_pace_config()
        cls.cfg.runtime.update(goto_neutral_duration_s=0.1, return_neutral_duration_s=0.1)
        cls.joints = experiment_joints([cls.cfg.get_joint("left_knee")])
        with MujocoPaceRig(cls.cfg, cls.joints) as rig, redirect_stdout(io.StringIO()):
            result = run_excitation_session(cls.cfg, cls.joints, rig, stage="L0_offline", group_label="unit",
                duration_s=2., output_root=cls.root, is_mock=True, allow_unverified_mock=True)
        if result["aborted"]:
            raise AssertionError(result)
        cls.path = Path(result["run_dir"])

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_slow_entry_respects_speed_after_time_discretization(self):
        path = build_cosine_ramp(np.array([0.]), np.array([1.]), dt=.005,
            min_duration_s=6., max_vel_rad_s=np.radians(8))
        self.assertLessEqual(float(np.max(np.abs(np.diff(path[:, 0]))))/.005, np.radians(8)+1e-10)
        self.assertEqual(path[0, 0], 0.)
        self.assertEqual(path[-1, 0], 1.)

    def test_data_preserves_actual_gains_velocity_convention_and_order(self):
        _, joints, data, meta = load_dataset(self.path)
        self.assertEqual(meta["source_backend"], "mujoco_twin")
        self.assertEqual(meta["controller"]["kp"], [13.])
        self.assertEqual(meta["controller"]["kd"], [0.5])
        self.assertTrue(np.all(data["des_dof_vel"] == 0))
        self.assertEqual(joints[0].name, "left_knee")

    def test_capture_ranges_and_web_qc_match_recorded_data(self):
        from web.workbench import PaceWebWorkbench
        meta = json.loads((self.path / "metadata.json").read_text())
        with np.load(self.path / "raw_hardware_log.npz") as raw:
            chirp = slice(int(raw["chirp_start_idx"]), int(raw["chirp_end_idx"]))
            cmd = np.degrees(raw["q_des_robot"][chirp, 0])
        np.testing.assert_allclose(meta["chirp_ranges_deg"]["left_knee"], [cmd.min(), cmd.max()])
        row = next(r for r in PaceWebWorkbench(datasets_root=self.root).list_datasets()
                   if r["name"] == self.path.name)
        self.assertEqual(row["sample_rate_hz"], meta["resample_qc"]["measured_rate_hz"])
        self.assertEqual(row["min_amp_deg"], meta["resample_qc"]["min_joint_ptp_deg"])

    def test_mujoco_rig_and_optimizer_replay_identical_bias_delay_order(self):
        joints = experiment_joints([self.cfg.get_joint(n) for n in ("left_knee", "left_arm_yaw")])
        params = {"armature": [.012, .002], "damping": [.2, .1], "friction": [.06, .04], "bias": [.01, -.02], "delay_steps": 2}
        rig = MujocoPaceRig(self.cfg, joints, parameters=params)
        q0 = np.array([j.chirp_center_rad for j in joints])
        target = q0 + np.sin(np.arange(100)[:, None]*.05)*.03
        kp, kd = np.array([j.test_kp for j in joints]), np.array([j.test_kd for j in joints])
        initial = {j.name: (kp[i], kd[i], target[0, i], 0., 0.) for i, j in enumerate(joints)}
        rig.reset(q=q0, dq=np.zeros(2), initial_commands=initial)
        rig.enable_joints()
        observed = []
        for row in target:
            commands = {j.name: (kp[i], kd[i], row[i], 0., 0.) for i, j in enumerate(joints)}
            observed.append([f.q_robot for f in rig.send_mit_robot(commands).values()])
        data = {"dof_pos": np.asarray(observed), "dof_vel": np.zeros((100, 2)), "des_dof_pos": target, "kp": kp, "kd": kd}
        predicted = replay(rig, data, params)
        np.testing.assert_allclose(predicted, observed, atol=1e-12)

    def test_real_transport_reads_before_writes_and_uses_calibrated_coordinates(self):
        j = self.joints[0]
        rig = object.__new__(DMCanFDRig)
        rig.by_name = {j.name: j}
        events = []
        class Controller:
            def controlMIT_batch(self, batch):
                events.append(("write", batch))
        rig._joint_ctrl = {j.name: Controller()}
        rig._motors = {j.name: object()}
        rig._collect_feedback = lambda wait: events.append(("read", wait)) or {"sample": 1}
        self.assertEqual(rig.send_mit_robot({j.name: (13., .5, .2, 0., 0.)}), {"sample": 1})
        self.assertEqual([e[0] for e in events], ["read", "write"])
        self.assertAlmostEqual(events[1][1][0][3], j.calibration.motor_zero_rad + j.calibration.direction*.2)
        events.clear()
        with self.assertRaises(ValueError):
            rig.send_mit_robot({j.name: (float("nan"), .5, .2, 0., 0.)})
        self.assertEqual(events, [])

    def test_stop_batch_sends_to_every_motor_despite_one_failure(self):
        joints = self.cfg.resolve_joints(group="arm_l", dm_only=True)
        rig = object.__new__(DMCanFDRig)
        rig.joints = joints
        rig._motors = {j.name: j.name for j in joints}
        events = []
        class Controller:
            def send_special(self, motor, command, *, wait_s):
                events.append((motor, command, wait_s))
                if motor == joints[0].name:
                    raise OSError("injected USB failure")
        rig._joint_ctrl = {j.name: Controller() for j in joints}
        rig._collect_feedback = lambda wait_ms: {}
        with self.assertRaisesRegex(RuntimeError, "injected USB failure"):
            rig.disable_all(repeats=3)
        self.assertEqual(len(events), 3*len(joints))
        self.assertTrue(all(cmd == 0xFD and wait == 0 for _, cmd, wait in events))

    def test_corrupt_or_aborted_data_cannot_fit(self):
        with np.load(self.path / "raw_hardware_log.npz") as source:
            raw = {k: source[k].copy() for k in source.files}
        raw["aborted"] = np.bool_(True)
        bad = self.root / "aborted.npz"
        np.savez(bad, **raw)
        with self.assertRaisesRegex(ValueError, "中止录包"):
            resample_raw_log_to_pace(bad)
        raw["aborted"] = np.bool_(False)
        start = int(raw["chirp_start_idx"])
        raw["t_host_s"][start+1] = raw["t_host_s"][start]
        np.savez(bad, **raw)
        with self.assertRaisesRegex(ValueError, "严格递增"):
            resample_raw_log_to_pace(bad)
        meta_path = self.path / "pace_meta.json"
        saved = meta_path.read_text()
        try:
            meta = json.loads(saved)
            meta["controller"]["kp"][0] += 1
            meta_path.write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError, "增益冲突"):
                load_dataset(self.path)
        finally:
            meta_path.write_text(saved)

    def test_capture_fault_retains_first_reason_and_disables_without_dataset(self):
        class HotRig(MujocoPaceRig):
            count = 0
            def send_mit_robot(self, commands, **kw):
                feedback = super().send_mit_robot(commands, **kw)
                self.count += 1
                if self.count >= 20:
                    key = self.joints[0].name
                    feedback[key] = replace(feedback[key], t_mos=99.)
                return feedback
        with HotRig(self.cfg, self.joints) as rig, redirect_stdout(io.StringIO()):
            result = run_excitation_session(self.cfg, self.joints, rig, stage="L0_offline", group_label="fault",
                duration_s=2, output_root=self.root, is_mock=True, allow_unverified_mock=True)
            self.assertFalse(rig.enabled)
        self.assertTrue(result["aborted"])
        self.assertIn("OVER_TEMP_MOS", result["abort_reason"])
        self.assertIsNone(result["resample_qc"])
        self.assertFalse((Path(result["run_dir"]) / "chirp_data.pt").exists())

    def test_guards_apply_during_entry_and_reject_nonfinite(self):
        j = self.joints[0]
        rig = MujocoPaceRig(self.cfg, [j])
        fb = rig.refresh_all()
        fb[j.name] = replace(fb[j.name], dq_robot=j.test_vel_rad_s*2)
        with self.assertRaisesRegex(SafetyTripError, "角速度"):
            SafetyGuard([j], GuardLimits()).check_step(fb, active_names=set())
        fb[j.name] = replace(fb[j.name], dq_robot=0., q_robot=float("nan"))
        with self.assertRaisesRegex(SafetyTripError, "NaN"):
            SafetyGuard([j], GuardLimits()).check_step(fb)

    def test_hardware_and_head_gates_do_not_open_usb(self):
        with patch("excitation.run_excitation.DMCanFDRig", side_effect=AssertionError("USB opened")):
            with self.assertRaisesRegex(ValueError, "safety-record"):
                main(["--backend", "hardware", "--joints", "left_knee"])
        with self.assertRaisesRegex(ValueError, "头部"):
            experiment_joints([self.cfg.get_joint("head_pitch")])
        path = self.root / "operator.yaml"
        record = {k: True for k in REQUIRED_CHECKS}
        record.update(operator="test-only", checked_at=datetime.now(timezone.utc).isoformat())
        path.write_text(yaml.safe_dump(record))
        validate_operator_record(path)
        record["physical_estop_tested"] = False
        path.write_text(yaml.safe_dump(record))
        with self.assertRaises(ValueError):
            validate_operator_record(path)

    def test_simulation_results_cannot_overwrite_real_parameters(self):
        path = self.root / "fake_fit"
        path.mkdir(exist_ok=True)
        (path / "summary.json").write_text(json.dumps({"schema_version": 2, "source_backend": "mujoco_twin",
            "joint_order": ["left_knee_joint"], "dt": .005, "best_score": .0001,
            "best_params": {"armature": [.01], "damping": [.2], "friction": [.06], "bias": [.01], "delay_steps": 2}}))
        with self.assertRaisesRegex(RuntimeError, "禁止覆盖"):
            export_pace_results([path])
        with self.assertRaisesRegex(RuntimeError, "未通过"):
            export_pace_results([path], identified_yaml_path=self.root / "out.yaml", mjlab_export_json=self.root / "out.json")

    def test_gui_batch_stop_keeps_original_estop_reason(self):
        from types import SimpleNamespace
        from digital_twin.ui.viser_app import PikachuDigitalTwinApp
        reasons = []
        app = SimpleNamespace(pd_batch=SimpleNamespace(active=True),
            backend=SimpleNamespace(estop_active=True, estop_reason="OVER_SPEED right_ankle_pitch"),
            hw_mirror=SimpleNamespace(pd_trip_reason="later disarm"),
            action_pd_stop_batch=lambda *, reason: reasons.append(reason))
        PikachuDigitalTwinApp._tick_pd_batch(app, 0.)
        self.assertEqual(reasons, ["OVER_SPEED right_ankle_pitch"])

    def test_partial_pd_record_not_counted_as_completed(self):
        batch = PDBatchRunner(base_out_dir=self.root / "pd")
        batch.start("leg_r", is_real=True)
        batch.results = [{"status": "completed"}]*4 + [{"status": "partial"}]
        batch.stop_event = {"reason": "OVER_SPEED right_ankle_pitch", "phase": "step_negative"}
        result = batch.finish(aborted=True, reason=batch.stop_event["reason"])
        self.assertEqual(result["completed"], 4)
        self.assertEqual(result["partial"], 1)
        saved = json.loads((batch.run_dir / "batch_summary.json").read_text())
        self.assertEqual(saved["stop_event"]["reason"], "OVER_SPEED right_ankle_pitch")
        batch.start("leg_r", is_real=True)
        batch.results = [{"status": "completed"}]*4
        self.assertFalse(batch.finish(aborted=False)["ok"])


if __name__ == "__main__":
    unittest.main()
