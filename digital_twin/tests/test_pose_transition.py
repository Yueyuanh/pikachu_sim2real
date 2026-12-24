"""Offline safety checks for whole-body pose entry; no physical device access."""
from __future__ import annotations

from dataclasses import asdict
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

from digital_twin.core.hardware_bridge import DualUSB2CANFDMirror, load_pace_config
from digital_twin.core.pd_tuner import PDTuningManager, pose_command_bounds_rad
from digital_twin.core.state_bus import MJCF_TO_IDX, NUM_DOF, TwinMode
from digital_twin.ui.viser_app import PikachuDigitalTwinApp


class TestWholePoseTransition(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.tuner = PDTuningManager(load_pace_config(), profile_path=Path(self.temp.name) / 'profile.yaml')
        for profile in self.tuner.profiles.values():
            profile.real_tuned = True
        self.start = np.zeros(NUM_DOF)
        for joint in self.tuner.dm_joints:
            self.start[MJCF_TO_IDX[joint.mjcf_name]] = math.radians(self.tuner.profiles[joint.name].center_deg)

    def test_velocity_bound_endpoints_pause_stall_and_profile_preservation(self) -> None:
        tuner = self.tuner
        self.start[MJCF_TO_IDX['head_yaw_joint']] = 0.2
        before = {name: asdict(p) for name, p in tuner.profiles.items()}
        ok, _ = tuner.apply_pose_preset('urdf_zero', np.zeros(NUM_DOF), current_q_rad=self.start, now_s=0.0, is_real=True)
        self.assertTrue(ok)
        self.assertGreaterEqual(tuner.pose_duration_s, 6.0)
        indices = [MJCF_TO_IDX[j.mjcf_name] for j in tuner.dm_joints]
        plan = tuner.build_control_plan(0.0, is_real=True)
        self.assertEqual(len(plan), 20)
        np.testing.assert_allclose([plan[j.name].q_des_rad for j in tuner.dm_joints], self.start[indices])
        previous = self.start[indices].copy()
        samples = []
        for t in np.arange(0.01, tuner.pose_duration_s + 0.11, 0.01):
            plan = tuner.build_control_plan(float(t), is_real=True)
            current = np.array([plan[j.name].q_des_rad for j in tuner.dm_joints])
            self.assertLessEqual(float(np.max(np.abs(np.degrees(current - previous)))) / 0.01, 8.0 + 1e-7)
            samples.append(current)
            previous = current
        np.testing.assert_allclose(previous, tuner.pose_goal_q[indices], atol=1e-9)
        self.assertEqual(tuner.pose_goal_q[MJCF_TO_IDX['head_yaw_joint']], 0.2)
        self.assertEqual(tuner.build_full_23dof_targets(plan)[MJCF_TO_IDX['head_yaw_joint']], 0.2)
        self.assertEqual(before, {name: asdict(p) for name, p in tuner.profiles.items()})
        # Finish remains a 20-motor hold rather than reverting to single-joint tuning.
        self.assertEqual(len(tuner.build_control_plan(100.0, is_real=True)), 20)

        tuner.apply_pose_preset('urdf_zero', np.zeros(NUM_DOF), current_q_rad=self.start, now_s=0.0, is_real=True)
        for t in np.arange(0.01, 1.01, 0.01):
            plan = tuner.build_control_plan(float(t), is_real=True)
        previous = np.array([plan[j.name].q_des_rad for j in tuner.dm_joints])
        paused = tuner.build_control_plan(40.0, is_real=True, advance_pose=False)
        np.testing.assert_allclose([paused[j.name].q_des_rad for j in tuner.dm_joints], previous)
        resumed = tuner.build_control_plan(80.0, is_real=True)
        delta = np.array([resumed[j.name].q_des_rad for j in tuner.dm_joints]) - previous
        self.assertLessEqual(float(np.max(np.abs(np.degrees(delta)))), 8.0 * 0.05 + 1e-7)
        tuner.cancel_pose()
        self.assertEqual(len(tuner.build_control_plan(80.01, is_real=True)), 1)

    def test_all_tuned_and_current_range_guards(self) -> None:
        self.tuner.profiles['left_elbow'].real_tuned = False
        ok, _ = self.tuner.apply_pose_preset('urdf_zero', np.zeros(NUM_DOF), current_q_rad=self.start, now_s=0.0, is_real=True)
        self.assertFalse(ok)
        self.tuner.profiles['left_elbow'].real_tuned = True
        bad = self.start.copy()
        bad[MJCF_TO_IDX['left_hip_roll_joint']] = math.pi
        ok, _ = self.tuner.apply_pose_preset('urdf_zero', np.zeros(NUM_DOF), current_q_rad=bad, now_s=0.0, is_real=True)
        self.assertFalse(ok)
        self.assertIsNone(self.tuner.pose_name)

    def test_mock_ui_moves_all_motors_path_guard_and_estop(self) -> None:
        cfg = yaml.safe_load(Path('digital_twin/configs/twin_config.yaml').read_text())
        app = PikachuDigitalTwinApp(cfg, host='127.0.0.1', port=0, use_mock_hw=True, use_mock_imu=True)
        self.addCleanup(app.close)
        app.action_pd_enter_mode(TwinMode.REAL_PD_TUNE)
        app._pd_real_confirm_cb.value = False
        ok, _ = app.action_pd_apply_preset('urdf_zero')
        self.assertFalse(ok)
        app._pd_real_confirm_cb.value = True
        app._pd_pose_limit_cb.value = True
        app.backend.pd_tuner.pose_limit_protection = True
        with patch.object(app.backend, 'check_pose_interference', return_value=(False, -1.0, 'mock path collision')):
            ok, _ = app.action_pd_apply_preset('urdf_zero')
        self.assertFalse(ok)
        self.assertFalse(app.hw_mirror.pd_active)
        self.assertIsNone(app.backend.pd_tuner.pose_name)
        for name in ('urdf_zero', 'biped_stand'):
            ok, msg = app.action_pd_apply_preset(name)
            self.assertTrue(ok, msg)
            self.assertEqual(len(app.hw_mirror.pd_armed_joints), 20)
        # Disabling pose limit protection unlocks quad_crawl & bypasses interference guard while staying <=8 deg/s.
        app._pd_pose_limit_cb.value = False
        app.backend.pd_tuner.pose_limit_protection = False
        with patch.object(app.backend, 'check_pose_interference', return_value=(False, -1.0, 'mock path collision')):
            ok, msg = app.action_pd_apply_preset('quad_crawl')
        self.assertTrue(ok, msg)
        self.assertEqual(len(app.hw_mirror.pd_armed_joints), 20)
        self.assertGreaterEqual(app.backend.pd_tuner.pose_duration_s, 6.0)
        self.assertTrue(all(cmd.bypass_limits for cmd in app.hw_mirror.get_pd_commands().values()))
        tuner = app.backend.pd_tuner
        tuner._pose_elapsed_s = 1.0
        tuner._pose_last_s -= 2.0
        app.backend.paused = True
        app.backend.step(substeps=0)
        self.assertEqual(tuner._pose_elapsed_s, 1.0)
        app.action_estop()
        self.assertFalse(app.hw_mirror.pd_active)
        self.assertIsNone(app.backend.pd_tuner.pose_name)
        ok, _ = app.action_pd_apply_preset('urdf_zero')
        self.assertFalse(ok)
        app.action_clear_alerts()
        self.assertFalse(app.hw_mirror.pd_active)
        self.assertIsNone(app.backend.pd_tuner.pose_name)
        ok, msg = app.action_pd_apply_preset('urdf_zero')
        self.assertTrue(ok, msg)
        app.action_pd_enter_mode(TwinMode.REAL_PD_TUNE)
        self.assertFalse(app.hw_mirror.pd_active)
        self.assertIsNone(app.backend.pd_tuner.pose_name)

    def test_real_bridge_preloads_current_target_before_each_enable(self) -> None:
        bridge = DualUSB2CANFDMirror()
        self.addCleanup(lambda: setattr(bridge, '_pd_active', False))
        bridge._q[:] = self.start
        bridge._online[:] = True
        bridge._summary.connected = True
        calls = []
        class Controller:
            def controlMIT(self, motor, kp, kd, position, velocity, torque):
                calls.append(('hold', motor, position))
            def enable(self, motor):
                calls.append(('enable', motor))
        controller = Controller()
        bridge._controllers = {'fake': controller}
        pairs = [(j.name, object()) for j in bridge.cfg.joints if j.is_dm_motor]
        bridge._motors_by_bus = {'fake': pairs}
        self.tuner.apply_pose_preset('urdf_zero', np.zeros(NUM_DOF), current_q_rad=self.start, now_s=0.0, is_real=True)
        ok, msg = bridge.arm_pd_control(self.tuner.build_control_plan(0.0, is_real=True))
        self.assertTrue(ok, msg)
        self.assertEqual(len(calls), 40)
        for i, (_, motor) in enumerate(pairs):
            self.assertEqual(calls[2*i][:2], ('hold', motor))
            self.assertEqual(calls[2*i+1], ('enable', motor))

    def test_pose_toggle_real_bridge_switch_never_disables_or_reenables(self) -> None:
        cfg = yaml.safe_load(Path('digital_twin/configs/twin_config.yaml').read_text())
        app = PikachuDigitalTwinApp(cfg, host='127.0.0.1', port=0, use_mock_hw=True, use_mock_imu=True)
        self.addCleanup(app.close)
        app.action_pd_enter_mode(TwinMode.REAL_PD_TUNE)
        app._pd_real_confirm_cb.value = True
        app._pd_pose_limit_cb.value = True
        app.backend.pd_tuner.pose_limit_protection = True
        initial = app.hw_mirror.get_snapshot()['joint_pos']
        app.hw_mirror.stop()
        bridge = DualUSB2CANFDMirror()
        bridge._q[:] = initial
        # Reproduce the field start angle which used to be rejected at +67 degrees.
        bridge._q[MJCF_TO_IDX['right_arm_roll_joint']] = math.radians(74.0)
        bridge._q[MJCF_TO_IDX['left_arm_roll_joint']] = math.radians(-74.0)
        bridge._online[:] = True
        bridge._summary.connected = True
        calls = []
        class Controller:
            def controlMIT(self, *args):
                calls.append(('mit',))
            def enable(self, motor):
                calls.append(('enable',))
            def send_special(self, motor, opcode, **kwargs):
                calls.append(('special', opcode))
            def close(self):
                pass
        bridge._controllers = {'fake': Controller()}
        bridge._motors_by_bus = {'fake': [(j.name, object()) for j in bridge.cfg.joints if j.is_dm_motor]}
        app.hw_mirror = bridge
        app.backend.hw_mirror = bridge

        ok, msg = app.action_pd_toggle_pose('urdf_zero')
        self.assertTrue(ok, msg)
        self.assertIn('停止并失能', app._pd_pose_buttons['urdf_zero'].label)
        self.assertIn('保持使能', app._pd_pose_buttons['biped_stand'].label)
        self.assertEqual(sum(c[0] == 'enable' for c in calls), 20)
        self.assertAlmostEqual(math.degrees(bridge.get_pd_commands()['right_arm_roll'].q_des_rad), 74.0)
        self.assertAlmostEqual(math.degrees(bridge.get_pd_commands()['left_arm_roll'].q_des_rad), -74.0)

        for target in ('biped_stand', 'urdf_zero', 'biped_stand'):
            previous = bridge.get_pd_commands()
            before = len(calls)
            with patch.object(bridge, 'arm_pd_control', side_effect=AssertionError('switch re-enabled motors')), \
                 patch.object(bridge, 'disarm_pd_control', side_effect=AssertionError('switch disabled motors')):
                ok, msg = app.action_pd_toggle_pose(target)
            self.assertTrue(ok, msg)
            self.assertTrue(bridge.pd_active)
            self.assertEqual(len(bridge.pd_armed_joints), 20)
            self.assertEqual(calls[before:], [])
            current = bridge.get_pd_commands()
            for name in previous:
                self.assertAlmostEqual(current[name].q_des_rad, previous[name].q_des_rad)
            # Exercise both moving and completed holding states on the next switch.
            tuner = app.backend.pd_tuner
            tuner._pose_elapsed_s = tuner._pose_settle_s + tuner.pose_duration_s
            bridge.update_pd_targets(tuner.build_control_plan(tuner._pose_last_s, is_real=True))

        previous = bridge.get_pd_commands()
        name = app.backend.pd_tuner.pose_name
        before = len(calls)
        with patch.object(app.backend, 'check_pose_interference', return_value=(False, -1.0, 'blocked path')):
            ok, _ = app.action_pd_toggle_pose('urdf_zero')
        self.assertFalse(ok)
        self.assertTrue(bridge.pd_active)
        self.assertEqual(app.backend.pd_tuner.pose_name, name)
        self.assertEqual(bridge.get_pd_commands(), previous)
        self.assertEqual(calls[before:], [])

        # A concurrent hardware stop must reject the replacement without restarting torque output.
        with patch.object(bridge, 'update_pd_targets', return_value=False), \
             patch.object(bridge, 'arm_pd_control', side_effect=AssertionError('unexpected re-enable')):
            ok, _ = app.action_pd_toggle_pose('urdf_zero')
        self.assertFalse(ok)
        self.assertEqual(app.backend.pd_tuner.pose_name, name)
        self.assertEqual(bridge.get_pd_commands(), previous)
        self.assertEqual(calls[before:], [])

        ok, msg = app.action_pd_toggle_pose('biped_stand')
        self.assertTrue(ok, msg)
        self.assertFalse(bridge.pd_active)
        self.assertIsNone(app.backend.pd_tuner.pose_name)
        self.assertEqual(sum(c == ('special', 0xFD) for c in calls), 60)
        self.assertIn('启动', app._pd_pose_buttons['biped_stand'].label)

    def test_mirrored_arm_pose_limits_and_runtime_geometry_checks(self) -> None:
        expected = {'left_arm_roll': (-85.0, 27.0), 'right_arm_roll': (-27.0, 85.0)}
        for name, bounds in expected.items():
            actual = tuple(map(math.degrees, pose_command_bounds_rad(self.tuner.pace_cfg, name)))
            np.testing.assert_allclose(actual, bounds, atol=1e-8)
            safe_actual = tuple(map(math.degrees, self.tuner.pace_cfg.by_name[name].safe_range_rad))
            np.testing.assert_allclose(safe_actual, bounds, atol=1e-6)
            xml_actual = tuple(map(math.degrees, pose_command_bounds_rad(self.tuner.pace_cfg, name, use_xml_limits=True)))
            np.testing.assert_allclose(xml_actual, (-88.5, 88.5), atol=1e-6)


if __name__ == '__main__':
    unittest.main()
