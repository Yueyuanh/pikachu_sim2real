"""Comprehensive offline tests for Pikachu V038 Unified Digital Twin."""

from __future__ import annotations

from binascii import crc_hqx
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from digital_twin.core.experiment_hooks import (  # noqa: E402
    SafeChirpPreviewExperiment,
    SingleJointSineExperiment,
    load_replay_clip,
)
from digital_twin.core.hardware_bridge import MockHardwareMirror, motor_to_robot, robot_to_motor  # noqa: E402
from digital_twin.core.imu_driver import HipnucSerialImuDriver, MockImuDriver, parse_hipnuc_bytes  # noqa: E402
from digital_twin.core.mjlab_backend import MjlabDigitalTwinBackend  # noqa: E402
from digital_twin.core.state_bus import (  # noqa: E402
    CANONICAL_MJCF_JOINTS,
    NUM_DOF,
    TwinMode,
    euler_rpy_to_quat,
    quat_to_euler_rpy,
)
from digital_twin.ui.viser_app import (  # noqa: E402
    PikachuDigitalTwinApp,
    build_liquid_glass_script,
    format_hud_payload,
)

TWIN_CFG_PATH = REPO_ROOT / "digital_twin" / "configs" / "twin_config.yaml"


def _make_hipnuc_hi91_frame(
    *,
    roll_deg: float = 10.0,
    pitch_deg: float = -5.0,
    yaw_deg: float = 30.0,
    temp_c: int = 34,
) -> bytes:
    """Build a valid HiPNUC HI91 (`0x5A 0xA5`, tag `0x91`, 76-byte payload) binary frame."""
    q = euler_rpy_to_quat(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg))
    payload = bytearray(76)
    payload[0] = 0x91
    struct.pack_into("<b", payload, 3, temp_c)
    struct.pack_into("<3f", payload, 12, 0.0, 0.0, 1.0)  # acc in g -> 9.8 m/s^2
    struct.pack_into("<3f", payload, 24, 10.0, -20.0, 5.0)  # gyro in deg/s
    struct.pack_into("<3f", payload, 48, roll_deg, pitch_deg, yaw_deg)
    struct.pack_into("<4f", payload, 60, float(q[0]), float(q[1]), float(q[2]), float(q[3]))
    header = struct.pack("<2sH", b"\x5a\xa5", len(payload))
    crc = crc_hqx(bytes(payload), crc_hqx(header, 0))
    return header + struct.pack("<H", crc) + bytes(payload)


class TestDigitalTwinOffline(unittest.TestCase):
    def setUp(self) -> None:
        self.twin_cfg = yaml.safe_load(TWIN_CFG_PATH.read_text(encoding="utf-8"))

    def test_hipnuc_hi91_frame_decoding_and_mount_transform(self) -> None:
        raw = _make_hipnuc_hi91_frame(roll_deg=12.5, pitch_deg=-7.5, yaw_deg=42.0, temp_c=33)
        samples = parse_hipnuc_bytes(raw)
        self.assertEqual(len(samples), 1)
        s = samples[0]
        self.assertEqual(s["type"], "HI91")
        self.assertIsNotNone(s["quaternion_wxyz"])
        eul = quat_to_euler_rpy(np.asarray(s["quaternion_wxyz"], dtype=np.float64))
        self.assertAlmostEqual(math.degrees(eul[0]), 12.5, places=1)
        self.assertAlmostEqual(math.degrees(eul[1]), -7.5, places=1)
        self.assertAlmostEqual(math.degrees(eul[2]), 42.0, places=1)
        self.assertAlmostEqual(float(s["temperature_c"]), 33.0, places=1)

        # Verify MockImuDriver mount rotation & yaw zeroing
        imu = MockImuDriver(mount_rpy_deg=(0.0, 0.0, 0.0), animate=False)
        imu.start()
        imu.set_manual_rpy_deg(5.0, -3.0, 60.0)
        r1 = imu.get_latest()
        self.assertAlmostEqual(math.degrees(r1.euler_rpy_rad[2]), 60.0, places=1)
        imu.zero_yaw()
        r2 = imu.get_latest()
        self.assertAlmostEqual(math.degrees(r2.euler_rpy_rad[2]), 0.0, places=1)
        imu.stop()

        # Verify HipnucSerialImuDriver safely handles missing port & live official Decoder.feed()
        missing = HipnucSerialImuDriver(port="/dev/nonexistent_pikachu_imu_xyz")
        self.assertFalse(missing.start())
        self.assertFalse(missing.get_latest().connected)
        self.assertIn("未检测到", missing.get_latest().error)

        # Simulate serial thread receiving garbage bytes followed by a valid HI91 frame
        class _FakeSerial:
            def __init__(self, chunks: list[bytes]) -> None:
                self._chunks = list(chunks)
                self.closed = False

            def read(self, size: int = 512, timeout_s: float = 0.05) -> bytes:
                if self._chunks:
                    return self._chunks.pop(0)
                raise OSError("EOF")

            def close(self) -> None:
                self.closed = True

        drv = HipnucSerialImuDriver(port="/dev/null", zero_yaw_on_connect=False)
        drv._serial = _FakeSerial([b"\x00\xffgarbage_bytes", raw])
        drv._stop_ev.clear()
        drv._run_loop()  # Must NOT raise TypeError or any unhandled exception
        latest = drv.get_latest()
        self.assertGreaterEqual(latest.packet_count, 1)
        self.assertAlmostEqual(math.degrees(latest.euler_rpy_rad[0]), 12.5, places=1)
        self.assertAlmostEqual(math.degrees(latest.euler_rpy_rad[1]), -7.5, places=1)

    def test_mjlab_backend_all_four_modes_and_experiments(self) -> None:
        hw = MockHardwareMirror()
        imu = MockImuDriver(animate=False)
        hw.start()
        imu.start()
        imu.set_manual_rpy_deg(4.0, -6.0, 15.0)
        try:
            backend = MjlabDigitalTwinBackend(self.twin_cfg, hw_mirror=hw, imu_source=imu)

            # 1) SYNC_MIRROR mode: mirrors 20 online motors + IMU orientation
            backend.set_mode(TwinMode.SYNC_MIRROR)
            snap_m = backend.step()
            self.assertEqual(snap_m.mode, TwinMode.SYNC_MIRROR)
            self.assertEqual(snap_m.hw_summary.online_total, 20)
            self.assertAlmostEqual(snap_m.base_pos[2], 0.65, places=3)
            eul_m = quat_to_euler_rpy(snap_m.base_quat_wxyz)
            self.assertAlmostEqual(math.degrees(eul_m[0]), 4.0, places=1)
            self.assertAlmostEqual(math.degrees(eul_m[1]), -6.0, places=1)

            # 2) IN_AIR mode + SafeChirpPreviewExperiment + SingleJointSineExperiment
            backend.set_mode(TwinMode.IN_AIR)
            backend.set_experiment(
                SafeChirpPreviewExperiment(backend.pace_cfg, group="all_23", duration_s=2.0, amp_scale=0.8)
            )
            for _ in range(10):
                snap_air = backend.step(substeps=4)
            self.assertEqual(snap_air.safety_tone, "pass", f"Unexpected warnings: {snap_air.safety_warnings}")

            backend.set_experiment(SingleJointSineExperiment(backend.pace_cfg, "left_knee", amp_deg=10.0))
            snap_sine = backend.step(substeps=4)
            self.assertEqual(snap_sine.active_experiment, "single_joint_sine")

            # 3) ON_GROUND mode: stable kinematic standing on z=0 floor (no slip/no fall by default)
            backend.set_mode(TwinMode.ON_GROUND)
            for _ in range(25):
                snap_g = backend.step(substeps=4)
            self.assertEqual(snap_g.mode, TwinMode.ON_GROUND)
            self.assertTrue(np.all(np.isfinite(snap_g.joint_pos)))
            self.assertAlmostEqual(float(snap_g.base_pos[0]), 0.0, places=4)
            self.assertAlmostEqual(float(snap_g.base_pos[1]), 0.0, places=4)
            self.assertGreater(float(snap_g.base_pos[2]), 0.18)
            lf_z = float(backend.mj_data.site_xpos[backend.mj_model.site("left_foot").id, 2])
            rf_z = float(backend.mj_data.site_xpos[backend.mj_model.site("right_foot").id, 2])
            self.assertAlmostEqual(min(lf_z, rf_z), 0.0, places=3)

            # 4) REPLAY mode: load synthetic .npz recording and advance frames
            with tempfile.TemporaryDirectory() as tmp:
                npz_p = Path(tmp) / "raw_hardware_log.npz"
                T = 40
                t = np.arange(T, dtype=np.float64) * 0.005
                q_arr = np.zeros((T, NUM_DOF), dtype=np.float64)
                q_arr[:, 0] = 0.2 * np.sin(2 * math.pi * t)
                np.savez(
                    npz_p,
                    t_host_s=t,
                    q_robot=q_arr,
                    q_des_robot=q_arr,
                    mjcf_names=np.asarray(CANONICAL_MJCF_JOINTS),
                )
                clip = load_replay_clip(npz_p, backend.pace_cfg)
                backend.set_replay_clip(clip)
                backend.set_mode(TwinMode.REPLAY)
                snap_r = backend.step(dt_wall=0.05)
                self.assertEqual(snap_r.mode, TwinMode.REPLAY)
                self.assertGreater(backend.replay_frame, 0)
        finally:
            hw.stop()
            imu.stop()

    def test_liquid_glass_assets_and_hud_payload(self) -> None:
        script = build_liquid_glass_script()
        self.assertIn("backdrop-filter: blur(34px) saturate(185%)", script)
        self.assertIn("__pikachuTwinUpdate", script)
        self.assertIn("__pikachuTwinPlotConfig", script)
        self.assertIn("lg-chart-dock", script)
        self.assertIn("lg-motor-card", script)
        self.assertIn("data-lg-select-all", script)
        self.assertIn("pikachuPinned", script)
        self.assertNotIn("data-lg-motor-drawer", script)
        self.assertIn("let chartCollapsed = true;", script)
        self.assertIn("Pikachu V038", script)

        hw = MockHardwareMirror()
        imu = MockImuDriver(animate=False)
        hw.start()
        imu.start()
        try:
            backend = MjlabDigitalTwinBackend(self.twin_cfg, hw_mirror=hw, imu_source=imu)
            backend.set_mode(TwinMode.SYNC_MIRROR)
            snap = backend.step()
            payload = format_hud_payload(snap, fps=60.0, pace_applied=False)
            self.assertEqual(payload["safety_tone"], "pass")
            self.assertEqual(payload["hw_meta"], "20/23")
            self.assertIn("motors", payload)
            self.assertEqual(len(payload["motors"]["rows"]), NUM_DOF)
            self.assertEqual(payload["motors"]["rows"][0][0], "on")
            self.assertIn("plot", payload)
            self.assertEqual(len(payload["plot"]["q"]), NUM_DOF)
            self.assertEqual(len(payload["plot"]["dq"]), NUM_DOF)
            self.assertEqual(len(payload["plot"]["tau"]), NUM_DOF)
            self.assertEqual(len(payload["plot"]["t_mos"]), NUM_DOF)
            self.assertEqual(len(payload["plot"]["imu"]), 3)
        finally:
            hw.stop()
            imu.stop()

    def test_viser_app_headless_startup_and_shutdown(self) -> None:
        app = PikachuDigitalTwinApp(
            self.twin_cfg,
            host="127.0.0.1",
            port=0,  # OS-assigned ephemeral free port
            start_mode=TwinMode.IN_AIR,
            use_mock_hw=True,
            use_mock_imu=True,
        )
        try:
            # Verify exact mjlab/sim2sim infinite blue checkerboard groundplane + directional sun + headlight
            tex_id = app.backend.mj_model.texture("groundplane").id
            self.assertGreaterEqual(tex_id, 0)
            terrain_id = app.backend.mj_model.geom("terrain").id
            self.assertEqual(float(app.backend.mj_model.geom_size[terrain_id, 0]), 0.0)
            self.assertEqual(float(app.backend.mj_model.geom_size[terrain_id, 1]), 0.0)
            self.assertGreaterEqual(int(app.backend.mj_model.nlight), 1)
            self.assertEqual(int(app.backend.mj_model.vis.headlight.active), 1)
            self.assertTrue(bool(app.backend.mj_model.light_castshadow[0]))
            self.assertGreater(len(app.skybox.ground_planes), 0)

            # Verify real2twin_mapping.yaml direction alignment (only left_arm_yaw=+1, other 19 DM motors=-1)
            dm_joints = [j for j in app.hw_mirror.cfg.joints if j.is_dm_motor]
            self.assertEqual(len(dm_joints), 20)
            for j in dm_joints:
                expected_dir = 1 if j.name == "left_arm_yaw" else -1
                self.assertEqual(
                    j.calibration.direction,
                    expected_dir,
                    f"{j.name} direction mismatch: got {j.calibration.direction}, expected {expected_dir}",
                )
                self.assertTrue(j.calibration.verified_direction)
            self.assertEqual(app.hw_mirror.reload_calibration(), 20)

            # Verify HangingRigVisual (hoist 5 STLs + rear-arm shaft + 2 vertical ropes + 2 rear support rods)
            self.assertFalse(app.scene.camera_tracking_enabled)
            self.assertEqual(len(app.hanging_rig.loaded_mesh_names), 5)
            self.assertEqual(len(app.hanging_rig._rope_handles), 2)
            self.assertEqual(len(app.hanging_rig._rod_handles), 2)
            self.assertTrue(app.hanging_rig.visible)
            # Exact geometry: hoist on z=0, 2 vertical ropes ~0.38m outside head (|y|=0.178), rods ~1.0m
            self.assertAlmostEqual(float(app.hanging_rig._root.position[2]), 0.0, places=4)
            self.assertTrue(all(0.30 < L < 0.48 for L in app.hanging_rig._rope_lengths))
            self.assertTrue(all(0.90 < L < 1.15 for L in app.hanging_rig._rod_lengths))
            # Multi-color Pikachu preserved (base_link yellow)
            base_gid = app.backend.mj_model.geom("base_link_visual").id
            self.assertGreater(float(app.backend.mj_model.geom_rgba[base_gid, 0]), 0.9)
            self.assertLess(float(app.backend.mj_model.geom_rgba[base_gid, 2]), 0.35)

            # Switching to ON_GROUND automatically hides the hanging hoist rig; back to IN_AIR restores it
            app.backend.set_mode(TwinMode.ON_GROUND)
            app._sync_rig_visibility()
            self.assertFalse(app.hanging_rig.visible)
            app.backend.set_mode(TwinMode.IN_AIR)
            app._sync_rig_visibility()
            self.assertTrue(app.hanging_rig.visible)

            # 1) Test one-click 20-motor online scan button
            scan_rep = app.action_scan_motors()
            self.assertEqual(scan_rep["online_total"], 20)
            self.assertEqual(len(scan_rep["motors"]), 20)
            self.assertIn("20/23", app._quick_status_md.content)

            # 2) Test one-click sync button (switches to SYNC_MIRROR)
            sync_res = app.action_one_click_sync()
            self.assertTrue(sync_res["hw_ok"])
            self.assertTrue(sync_res["imu_ok"])
            self.assertEqual(app.backend.mode, TwinMode.SYNC_MIRROR)
            for _ in range(3):
                snap = app.backend.step(substeps=2)
                app._update_overlays(snap)
                app.scene.update_from_mjdata(app.backend.mj_data)
            self.assertEqual(snap.hw_summary.online_total, 20)
            hud = format_hud_payload(
                snap,
                fps=60.0,
                pace_applied=app.backend.pace_dynamics_applied,
                motor_indices=app._display_indices,
            )
            self.assertEqual(len(hud["motors"]["rows"]), NUM_DOF)
            self.assertEqual(sum(r[0] == "on" for r in hud["motors"]["rows"]), 20)

            # 3) Test session-scoped multi-confirmation one-click motor zero-set (0xFE)
            # 3a) Starts strictly locked: direct zero-set MUST be blocked
            self.assertFalse(app.zero_set_unlocked)
            blocked = app.action_set_motor_zero("0x11")
            self.assertFalse(blocked["ok"])
            self.assertTrue(blocked.get("blocked", False))

            # 3b) Step 1 without safety checkbox -> rejected; Step 2 without Step 1 -> rejected
            self.assertFalse(app.action_zero_confirm_step1(safety_checked=False))
            self.assertFalse(app.action_zero_confirm_step2())
            self.assertFalse(app.zero_set_unlocked)

            # 3c) Multi-step confirm: checkbox + Step 1 + Step 2 -> unlocked for this session
            self.assertTrue(app.action_zero_confirm_step1(safety_checked=True))
            self.assertFalse(app.zero_set_unlocked)  # still requires Step 2
            self.assertTrue(app.action_zero_confirm_step2())
            self.assertTrue(app.zero_set_unlocked)

            # 3d) Once unlocked, multiple motors zero with 1 click each (NO re-confirmation)
            z1 = app.action_set_motor_zero("0x11")
            self.assertTrue(z1["ok"])
            self.assertAlmostEqual(z1["q_after_deg"], 0.0, places=2)
            z2 = app.action_set_motor_zero("0x14")
            self.assertTrue(z2["ok"])
            self.assertAlmostEqual(z2["q_after_deg"], 0.0, places=2)
            z3 = app.action_set_motor_zero("0x33")
            self.assertTrue(z3["ok"])
            self.assertAlmostEqual(z3["q_after_deg"], 0.0, places=2)

            # 3e) Per-joint offset boxes: locked at 0.0 in direct mode; independent per joint in offset mode!
            self.assertEqual(len(app._zero_offset_handles), 20)
            self.assertTrue(all(h.disabled and float(h.value) == 0.0 for h in app._zero_offset_handles.values()))
            app.action_set_zero_mode("偏置零位设零 (卡住限位)")
            self.assertTrue(all(not h.disabled for h in app._zero_offset_handles.values()))
            app._zero_offset_handles["left_hip_pitch"].value = -45.0
            app._zero_offset_handles["left_knee"].value = -30.0

            # Hard-stop offset zero-setting (-45.0° on left_hip_pitch 0x11, -30.0° on left_knee 0x14):
            # Motor encoder zeros to 0° at the stop; sim readback equals the joint's own stop angle
            with tempfile.TemporaryDirectory() as ztmp:
                tmp_map = Path(ztmp) / "real2twin_mapping.yaml"
                tmp_cal = Path(ztmp) / "joint_calibration.yaml"
                tmp_map.write_text(
                    (REPO_ROOT / "digital_twin" / "configs" / "real2twin_mapping.yaml").read_text(encoding="utf-8"),
                    encoding="utf-8",
                )
                tmp_cal.write_text(
                    (REPO_ROOT / "02-real2sim-pace" / "configs" / "joint_calibration.yaml").read_text(encoding="utf-8"),
                    encoding="utf-8",
                )
                orig_map, orig_cal = app.hw_mirror.mapping_path, app.hw_mirror.calibration_path
                app.hw_mirror.mapping_path = tmp_map
                app.hw_mirror.calibration_path = tmp_cal
                try:
                    # Uses each joint's OWN offset box without passing zero_offset_deg!
                    z_off = app.action_set_motor_zero("0x11", persist_files=True)
                    z_knee = app.action_set_motor_zero("0x14", persist_files=True)
                    self.assertTrue(z_off["ok"])
                    self.assertTrue(z_knee["ok"])
                    self.assertAlmostEqual(z_off["q_after_raw_deg"], 0.0, places=2)
                    self.assertAlmostEqual(z_off["q_after_deg"], -45.0, places=2)
                    self.assertAlmostEqual(z_knee["q_after_deg"], -30.0, places=2)
                    j_lhp = app.hw_mirror.cfg.by_name["left_hip_pitch"]
                    q_rob_at_stop, _, _ = motor_to_robot(0.0, 0.0, 0.0, j_lhp.calibration)
                    self.assertAlmostEqual(math.degrees(q_rob_at_stop), -45.0, places=2)
                    # True robot 0° requires motor to move away from the -45° stop by +45° in URDF+ direction
                    q_mot_at_zero, _, _ = robot_to_motor(0.0, 0.0, 0.0, j_lhp.calibration)
                    self.assertAlmostEqual(
                        math.degrees(q_mot_at_zero),
                        float(j_lhp.calibration.direction) * 45.0,
                        places=2,
                    )
                    # Verify persisted YAML carries independent per-joint offsets (-45° & -30°)
                    saved_map = yaml.safe_load(tmp_map.read_text(encoding="utf-8"))
                    saved_cal = yaml.safe_load(tmp_cal.read_text(encoding="utf-8"))
                    self.assertAlmostEqual(
                        float(saved_map["joints"]["left_hip_pitch"]["sim_zero_offset_deg"]), -45.0, places=2
                    )
                    self.assertAlmostEqual(
                        float(saved_map["joints"]["left_knee"]["sim_zero_offset_deg"]), -30.0, places=2
                    )
                    self.assertAlmostEqual(
                        math.degrees(float(saved_cal["joints"]["left_hip_pitch"]["ref_urdf_rad"])), -45.0, places=2
                    )
                    # Switching back to direct 0° mode locks all 20 boxes to 0.0 & disabled
                    app.action_set_zero_mode("直接 0 位设零 (URDF 0°)")
                    self.assertTrue(all(h.disabled and float(h.value) == 0.0 for h in app._zero_offset_handles.values()))
                    # Switching back to offset mode restores cached -45° / -30°!
                    app.action_set_zero_mode("偏置零位设零 (卡住限位)")
                    self.assertAlmostEqual(float(app._zero_offset_handles["left_hip_pitch"].value), -45.0, places=2)
                    self.assertAlmostEqual(float(app._zero_offset_handles["left_knee"].value), -30.0, places=2)
                finally:
                    app.hw_mirror.mapping_path = orig_map
                    app.hw_mirror.calibration_path = orig_cal
                    app.hw_mirror.reload_calibration()
                    app.backend.pace_cfg = app.hw_mirror.cfg

            # 4) Test E-STOP button (broadcasts 3x 0xFD, pauses backend, sets trip tone)
            estop_msg = app.action_estop()
            self.assertIn("0xFD", estop_msg)
            self.assertTrue(app.backend.estop_active)
            self.assertTrue(app.backend.paused)
            snap_estop = app.backend.step(substeps=1)
            self.assertEqual(snap_estop.safety_tone, "trip")

            # 5) Test stateful top-bar buttons: sync pause/resume & connect/disconnect toggle
            self.assertEqual(app._btn_hw_conn.color, "green")
            self.assertEqual(app._btn_sync_toggle.color, "teal")
            self.assertIn("暂停同步", app._btn_sync_toggle.label)
            p_res = app.action_toggle_sync_state()
            self.assertTrue(p_res["paused"])
            self.assertEqual(app._btn_sync_toggle.color, "orange")
            self.assertIn("恢复同步", app._btn_sync_toggle.label)
            r_res = app.action_toggle_sync_state()
            self.assertFalse(r_res["paused"])
            self.assertEqual(app._btn_sync_toggle.color, "teal")

            app.action_toggle_hw_connection()  # disconnects cleanly
            self.assertEqual(app.backend.mode, TwinMode.IN_AIR)
            self.assertFalse(app.hw_mirror.get_snapshot()["summary"].connected)
            self.assertFalse(app.imu_source.get_latest().connected)
            self.assertEqual(app._btn_hw_conn.color, "blue")
            self.assertIn("连接实机", app._btn_hw_conn.label)
            # Reconnect via stateful toggle button
            c_res = app.action_toggle_hw_connection()
            self.assertTrue(c_res["connected"])
            self.assertEqual(app._btn_hw_conn.color, "green")
            app.action_sync_disconnect()
        finally:
            app.close()

        # 6) Verify restart resets zero-set unlock state (must re-confirm after restart!)
        app2 = PikachuDigitalTwinApp(
            self.twin_cfg,
            host="127.0.0.1",
            port=0,
            start_mode=TwinMode.IN_AIR,
            use_mock_hw=True,
            use_mock_imu=True,
        )
        try:
            self.assertFalse(app2.zero_set_unlocked)
            blocked2 = app2.action_set_motor_zero("0x11")
            self.assertFalse(blocked2["ok"])
            self.assertTrue(blocked2.get("blocked", False))
        finally:
            app2.close()

    def test_pd_tuning_sim_and_real_safety_workflow(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            app = PikachuDigitalTwinApp(
                self.twin_cfg,
                host="127.0.0.1",
                port=0,
                start_mode=TwinMode.IN_AIR,
                use_mock_hw=True,
                use_mock_imu=True,
            )
            try:
                tuner = app.backend.pd_tuner
                tuner.profile_path = Path(tmp) / "pd_tuning_profile.yaml"
                # Exercise the gate independently of the operator-confirmed checked-in profile.
                for profile in tuner.profiles.values():
                    profile.real_tuned = False

                # 1) Hard gain ceilings & safe-limit clamping (DM4310P vs DM3507 never mixed!)
                kp_c, kd_c = tuner.clamp_gains("left_hip_pitch", 500.0, 0.0, is_real=True)
                self.assertEqual(kp_c, 25.0)
                self.assertEqual(kd_c, 0.15)
                kp_3507, kd_3507 = tuner.clamp_gains("left_arm_yaw", 50.0, 0.0, is_real=True)
                self.assertEqual(kp_3507, 10.0)
                self.assertEqual(kd_3507, 0.10)

                lo_k, hi_k = tuner.safe_bounds_deg("left_knee")
                self.assertEqual(tuner.clamp_target_deg("left_knee", 180.0), hi_k)
                self.assertEqual(tuner.clamp_target_deg("left_knee", -180.0), lo_k)

                # Whole-robot presets MUST be blocked until all 20/20 joints are tuned!
                self.assertFalse(hasattr(app, "_drag_gizmo"))
                ok_blk_pre, msg_blk_pre = app.action_pd_apply_preset("urdf_zero")
                self.assertFalse(ok_blk_pre)
                self.assertIn("已拦截", msg_blk_pre)
                with self.assertRaises(ValueError):
                    tuner.apply_pose_preset(
                        "unknown_preset", app.backend.presets["quad_crawl"][0],
                        current_q_rad=np.zeros(NUM_DOF), now_s=0.0,
                    )

                # 2) Enter SIM_PD_TUNE, tune left_knee (serial upstream chain = 3 hip joints)
                # Verify all 20 joints have unique signature colors and PD focus plots ONLY the active joint
                self.assertEqual(len({m["color"] for m in app._motors_meta}), NUM_DOF)
                app.action_pd_enter_mode(TwinMode.SIM_PD_TUNE)
                self.assertEqual(app.backend.mode, TwinMode.SIM_PD_TUNE)
                self.assertTrue(app.hanging_rig.visible)
                self.assertTrue(app._pd_drag_cb.visible)
                self.assertFalse(app._pd_real_confirm_cb.visible)
                app.action_pd_select_joint("left_knee")
                focused_idxs = app._focus_plot_on_active_pd_joint(open_chart=True)
                self.assertEqual(len(focused_idxs), 1)
                self.assertEqual(app._dm_joints[focused_idxs[0]].name, "left_knee")
                tuner.update_active_params(
                    is_real=False,
                    kp=28.0,
                    kd=1.5,
                    center_deg=20.0,
                    step_amp_deg=8.0,
                    sine_amp_deg=10.0,
                    sine_freq_hz=0.8,
                    hold_target_deg=22.0,
                )
                plan_sim = tuner.build_control_plan(0.0, is_real=False)
                self.assertEqual(
                    set(plan_sim.keys()),
                    {"left_knee", "left_hip_pitch", "left_hip_roll", "left_hip_yaw"},
                )

                # Step response: non-controlled joints must stay rock-steady (ZERO whole-body jitter!)
                controlled_idxs = {cmd.idx for cmd in plan_sim.values()}
                q_before = app.backend.mj_data.qpos[app.backend._qpos_adrs].copy()
                tuner.trigger_manual_step(+1)
                for _ in range(30):
                    snap_sim = app.backend.step(substeps=8)
                    app._update_overlays(snap_sim)
                self.assertTrue(np.all(np.isfinite(snap_sim.joint_pos)))
                self.assertAlmostEqual(float(snap_sim.base_pos[2]), 0.65, places=3)
                non_ctrl_drift_deg = max(
                    abs(math.degrees(float(snap_sim.joint_pos[i] - q_before[i])))
                    for i in range(NUM_DOF)
                    if i not in controlled_idxs
                )
                self.assertLess(non_ctrl_drift_deg, 0.05, f"Non-controlled joints jittered by {non_ctrl_drift_deg}°")
                spheres = app.backend.get_draggable_body_spheres()
                self.assertGreaterEqual(len(spheres), 20)
                hud_sim = format_hud_payload(
                    snap_sim,
                    fps=60.0,
                    pace_applied=False,
                    motor_indices=app._display_indices,
                    drag_mode=True,
                    drag_bodies=spheres,
                )
                self.assertTrue(hud_sim["plot"]["show_des"])
                self.assertTrue(hud_sim["drag_mode"])
                self.assertEqual(len(hud_sim["drag_bodies"]), len(spheres))
                self.assertEqual(len(hud_sim["plot"]["q_des"]), NUM_DOF)

                # mjswan-style direct mouse-drag wire payload on left_knee child body
                knee_mjcf = app.backend.pace_cfg.by_name["left_knee"].mjcf_name
                knee_bid = app.backend._joint_child_body_id[knee_mjcf]
                link_p = app.backend.get_joint_child_world_pos("left_knee")
                tgt_p = link_p + np.array([0.22, 0.0, 0.0])
                app._handle_drag_wire_payload(
                    f"2,1,{knee_bid},{link_p[0]:.4f},{link_p[1]:.4f},{link_p[2]:.4f},{link_p[0]:.4f},{link_p[1]:.4f},{link_p[2]:.4f}"
                )
                app._handle_drag_wire_payload(
                    f"1,2,{knee_bid},{link_p[0]:.4f},{link_p[1]:.4f},{link_p[2]:.4f},{tgt_p[0]:.4f},{tgt_p[1]:.4f},{tgt_p[2]:.4f}"
                )
                app.backend.step(substeps=8)
                arrow = app.backend.get_drag_arrow()
                self.assertIsNotNone(arrow)
                self.assertGreater(arrow[2], 1.0)
                app._handle_drag_wire_payload("0,3")
                self.assertIsNone(app.backend.get_drag_arrow())

                # 2b) Verify true 1g gravity in SIM_PD_TUNE (hoist weld fixes base_link without free-fall weightlessness!)
                app.action_pd_select_joint("left_arm_roll")
                tuner.update_active_params(is_real=False, kp=0.0, kd=0.0, center_deg=0.0)
                lar_idx = CANONICAL_MJCF_JOINTS.index("left_arm_roll_joint")
                for _ in range(25):
                    snap_drop = app.backend.step(substeps=8)
                self.assertAlmostEqual(float(snap_drop.base_pos[2]), 0.65, places=3)
                self.assertLess(
                    math.degrees(float(snap_drop.joint_pos[lar_idx])),
                    -75.0,
                    "left_arm_roll should fall under 1g gravity when Kp=0!",
                )
                # Return to left_knee for subsequent workflow checks
                app.action_pd_select_joint("left_knee")
                tuner.update_active_params(
                    is_real=False,
                    kp=28.0,
                    kd=1.5,
                    center_deg=20.0,
                    step_amp_deg=8.0,
                    sine_amp_deg=10.0,
                    sine_freq_hz=0.8,
                    hold_target_deg=22.0,
                )

                # 3) Record simulation test range to YAML
                rec = app.action_pd_record_sim_range()
                self.assertTrue(rec["ok"])
                self.assertTrue(tuner.profile_path.is_file())
                self.assertTrue(tuner.profiles["left_knee"].sim_recorded)

                # 4) Switch to REAL_PD_TUNE: resets waveform to hold, shares verified range, blocks unconfirmed arm
                app.action_pd_enter_mode(TwinMode.REAL_PD_TUNE)
                self.assertEqual(tuner.waveform, "hold")
                self.assertFalse(app._pd_drag_cb.visible)
                self.assertTrue(app._pd_real_confirm_cb.visible)
                self.assertEqual(app._pd_real_toggle_btn.color, "blue")
                ok_blk, _ = app.action_pd_arm_real(safety_confirmed=False)
                self.assertFalse(ok_blk)
                self.assertFalse(app.hw_mirror.pd_active)

                # Arm with safety confirmation -> enables ONLY active + 3 upstream serial joints
                ok_arm, _ = app.action_pd_arm_real(safety_confirmed=True)
                self.assertTrue(ok_arm)
                self.assertTrue(app.hw_mirror.pd_active)
                self.assertEqual(len(app.hw_mirror.pd_armed_joints), 4)
                self.assertEqual(app._pd_real_toggle_btn.color, "orange")

                # Record current real PD params & switch to left_ankle_pitch -> disarms old & locks left_knee in upstream
                self.assertEqual(app._pd_mark_btn.color, "blue")
                app.action_pd_mark_tuned()
                self.assertTrue(tuner.profiles["left_knee"].real_tuned)
                self.assertTrue(tuner.profiles["left_knee"].locked_hold)
                self.assertEqual(app._pd_mark_btn.color, "green")
                saved_pd = yaml.safe_load(tuner.profile_path.read_text(encoding="utf-8"))
                self.assertTrue(saved_pd["joints"]["left_knee"]["real_tuned"])
                self.assertAlmostEqual(
                    float(saved_pd["joints"]["left_knee"]["real_kp"]),
                    float(tuner.profiles["left_knee"].real_kp),
                    places=2,
                )
                app.action_pd_select_joint("left_ankle_pitch")
                self.assertFalse(app.hw_mirror.pd_active)
                plan_ankle = tuner.build_control_plan(0.0, is_real=True)
                self.assertIn("left_knee", plan_ankle)
                self.assertAlmostEqual(math.degrees(plan_ankle["left_knee"].q_des_rad), 22.0, places=1)

                # Still blocked for whole-robot presets while only 1/20 real-tuned
                ok_blk_real, _ = app.action_pd_apply_preset("urdf_zero")
                self.assertFalse(ok_blk_real)

                # Once all 20/20 joints are marked tuned -> whole-robot urdf_zero & biped_stand UNLOCK!
                for p in tuner.profiles.values():
                    p.real_tuned = True
                ok_unlk_z, _ = app.action_pd_apply_preset("urdf_zero")
                self.assertTrue(ok_unlk_z)
                self.assertAlmostEqual(float(tuner.pose_goal_q[CANONICAL_MJCF_JOINTS.index("left_knee_joint")]), 0.0)
                self.assertAlmostEqual(tuner.profiles["left_knee"].hold_target_deg, 22.0, places=1)
                self.assertEqual(len(app.hw_mirror.pd_armed_joints), 20)
                ok_unlk_b, _ = app.action_pd_apply_preset("biped_stand")
                self.assertTrue(ok_unlk_b)

                # 5) Real-time interference check & updated arm_roll safe box [-85, 27] / [-27, 85] + global XML switch:
                # 5a) Unpowered hanging arms (-82.3 deg / +76.3 deg) are valid under both leg tuning and updated arm_roll safe box!
                hanging_arm_q = np.zeros(NUM_DOF, dtype=np.float64)
                l_ar_idx = app.backend.pace_cfg.by_name["left_arm_roll"].mjcf_name
                r_ar_idx = app.backend.pace_cfg.by_name["right_arm_roll"].mjcf_name
                hanging_arm_q[CANONICAL_MJCF_JOINTS.index(l_ar_idx)] = math.radians(-82.3)
                hanging_arm_q[CANONICAL_MJCF_JOINTS.index(r_ar_idx)] = math.radians(+76.3)
                ok_leg, _, _ = app.backend.check_pose_interference(
                    hanging_arm_q,
                    active_mjcf_names={"left_hip_pitch_joint", "left_knee_joint"},
                    use_xml_limits=False,
                )
                self.assertTrue(ok_leg)
                ok_arm_within, _, _ = app.backend.check_pose_interference(
                    hanging_arm_q,
                    active_mjcf_names={l_ar_idx, r_ar_idx},
                    use_xml_limits=False,
                )
                self.assertTrue(ok_arm_within)
                # 5b) Exceeding updated left_arm_roll safe box [-85, 27] (e.g. -88.5 deg): blocked under safe box, allowed under XML [-90, 90]!
                extreme_arm_q = np.zeros(NUM_DOF, dtype=np.float64)
                extreme_arm_q[CANONICAL_MJCF_JOINTS.index(l_ar_idx)] = math.radians(-88.5)
                ok_arm_safe, _, msg_arm_safe = app.backend.check_pose_interference(
                    extreme_arm_q,
                    active_mjcf_names={l_ar_idx},
                    use_xml_limits=False,
                )
                self.assertFalse(ok_arm_safe)
                self.assertIn("安全防干涉限位", msg_arm_safe)
                ok_arm_xml, _, _ = app.backend.check_pose_interference(
                    extreme_arm_q,
                    active_mjcf_names={l_ar_idx},
                    use_xml_limits=True,
                )
                self.assertTrue(ok_arm_xml)
                # 5c) Global XML limit toggle synchronizes backend, PD tuner, interference default, and all 23 manual sliders!
                lo_safe, hi_safe = tuner.safe_bounds_deg("left_arm_roll")
                self.assertAlmostEqual(app._slider_handles[l_ar_idx].min, -85.0, places=1)
                self.assertAlmostEqual(app._slider_handles[l_ar_idx].max, 27.0, places=1)
                self.assertAlmostEqual(app._slider_handles[r_ar_idx].min, -27.0, places=1)
                self.assertAlmostEqual(app._slider_handles[r_ar_idx].max, 85.0, places=1)
                app.action_set_global_xml_limits(True)
                self.assertTrue(app.backend.use_xml_limits)
                self.assertTrue(tuner.use_xml_limits)
                self.assertTrue(bool(app.twin_cfg["safety"]["use_xml_limits"]))
                self.assertAlmostEqual(app._slider_handles[l_ar_idx].min, -90.0, places=1)
                self.assertAlmostEqual(app._slider_handles[l_ar_idx].max, 90.0, places=1)
                ok_arm_global_xml, _, _ = app.backend.check_pose_interference(
                    extreme_arm_q,
                    active_mjcf_names={l_ar_idx},
                )
                self.assertTrue(ok_arm_global_xml)
                lo_xml, hi_xml = tuner.safe_bounds_deg("left_arm_roll")
                self.assertLess(lo_xml, lo_safe)
                self.assertGreater(hi_xml, hi_safe)
                app.action_set_global_xml_limits(False)
                self.assertFalse(app.backend.use_xml_limits)
                self.assertAlmostEqual(app._slider_handles[l_ar_idx].min, -85.0, places=1)
                self.assertAlmostEqual(app._slider_handles[l_ar_idx].max, 27.0, places=1)

                bad_q = np.zeros(NUM_DOF, dtype=np.float64)
                bad_q[0] = math.radians(135.0)  # exceeds left_arm_pitch safe limit 120 deg
                ok_i, _, msg_i = app.backend.check_pose_interference(bad_q)
                self.assertFalse(ok_i)
                self.assertIn("限位", msg_i)

                # 6) Test CSV+JSON test-data recorder during REAL_PD_TUNE
                app.pd_recorder.out_dir = Path(tmp) / "pd_runs"
                rec_start = app.action_pd_toggle_record_data()
                self.assertTrue(rec_start["ok"])
                self.assertTrue(app.pd_recorder.recording)
                self.assertEqual(app._pd_rec_data_btn.color, "orange")
                for _ in range(10):
                    s_rec = app.backend.step(substeps=1)
                    app._record_pd_sample_if_active(s_rec)
                rec_stop = app.action_pd_toggle_record_data()
                self.assertTrue(rec_stop["ok"])
                self.assertFalse(app.pd_recorder.recording)
                self.assertTrue(Path(rec_stop["csv_path"]).is_file())
                self.assertTrue(Path(rec_stop["json_path"]).is_file())
                self.assertEqual(rec_stop["summary"]["num_samples"], 10)

                # 7) E-STOP immediately disarms real PD & shows clear-alert button; CLEAR_ALERT clears safely
                ok_arm2, _ = app.action_pd_arm_real(safety_confirmed=True)
                self.assertTrue(ok_arm2)
                app.action_estop()
                self.assertFalse(app.hw_mirror.pd_active)
                self.assertTrue(app.backend.estop_active)
                self.assertTrue(app._btn_clear_alert.visible)
                app._handle_drag_wire_payload("CLEAR_ALERT,99")
                self.assertFalse(app.backend.estop_active)
                self.assertFalse(app.hw_mirror.pd_active)  # NEVER re-enables motors!
                self.assertFalse(app._btn_clear_alert.visible)

                # 8) Multi-thread stress test: concurrent step() + set_mode() + check_pose_interference() + clear_alerts()
                import threading

                errs: list[Exception] = []

                def _w_step() -> None:
                    try:
                        for _ in range(60):
                            with app.backend._mj_lock:
                                snap = app.backend.step(substeps=4)
                                app._update_overlays(snap)
                    except Exception as exc:
                        errs.append(exc)

                def _w_mode() -> None:
                    try:
                        for m in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE, TwinMode.IN_AIR, TwinMode.SYNC_MIRROR) * 6:
                            app.backend.set_mode(m)
                            app.backend.check_pose_interference(np.zeros(NUM_DOF, dtype=np.float64))
                    except Exception as exc:
                        errs.append(exc)

                def _w_clear() -> None:
                    try:
                        for _ in range(25):
                            app.action_clear_alerts()
                    except Exception as exc:
                        errs.append(exc)

                threads = [threading.Thread(target=fn) for fn in (_w_step, _w_mode, _w_clear)]
                for th in threads:
                    th.start()
                for th in threads:
                    th.join(timeout=15.0)
                self.assertEqual(errs, [], f"Thread race errors: {errs}")

                # 9) Test one-click 5-group automated Step+Sine batch runner (head 2-joint fast-phase run in REAL_PD_TUNE)
                app.action_clear_alerts()
                app.action_pd_enter_mode(TwinMode.REAL_PD_TUNE)
                app.pd_batch.base_out_dir = Path(tmp) / "batch_runs"
                # Fast phase schedule for unit test (same 8 phases, short durations)
                app.pd_batch.phases = (
                    ("ramp", 0.01, "hold", 0, False),
                    ("hold_pre", 0.01, "hold", 0, True),
                    ("step_pos1", 0.01, "hold", +1, True),
                    ("step_neg1", 0.01, "hold", -1, True),
                    ("sine", 0.02, "sine", 0, True),
                    ("hold_end", 0.01, "hold", 0, True),
                )
                # Blocked without safety confirmation
                blk_b = app.action_pd_start_batch("head", safety_confirmed=False)
                self.assertFalse(blk_b["ok"])
                # Start with safety confirmation -> completes both head_pitch & head_roll into ONE folder!
                t_sim_clk = 100.0
                st_b = app.action_pd_start_batch("head", safety_confirmed=True, now_wall=t_sim_clk)
                self.assertTrue(st_b["ok"])
                self.assertTrue(app.pd_batch.active)
                self.assertTrue(app._pd_batch_stop_btn.visible)
                for _ in range(40):
                    if not app.pd_batch.active:
                        break
                    t_sim_clk += 0.008
                    snap_b = app.backend.step(substeps=1)
                    app._record_pd_sample_if_active(snap_b)
                    app._tick_pd_batch(t_sim_clk)
                self.assertFalse(app.pd_batch.active)
                self.assertFalse(app.hw_mirror.pd_active)  # cleanly disarmed after batch
                run_dir = Path(st_b["run_dir"])
                self.assertTrue((run_dir / "batch_summary.json").is_file())
                self.assertTrue((run_dir / "batch_summary.md").is_file())
                csvs = list(run_dir.glob("*.csv"))
                self.assertEqual(len(csvs), 2)
            finally:
                app.close()

    def test_mirror_mode_23dof_step_jog_and_limit_guards(self) -> None:
        cfg = yaml.safe_load((REPO_ROOT / "digital_twin" / "configs" / "twin_config.yaml").read_text(encoding="utf-8"))
        app = PikachuDigitalTwinApp(
            cfg,
            host="127.0.0.1",
            port=0,
            use_mock_hw=True,
            use_mock_imu=True,
        )
        try:
            # 1) All 23 sliders are disabled (read-only) and every joint has a ±5° step button group
            self.assertEqual(len(app._slider_handles), NUM_DOF)
            self.assertEqual(len(app._jog_btn_handles), NUM_DOF)
            for h in app._slider_handles.values():
                self.assertTrue(h.disabled)

            # 2) Arming outside SYNC_MIRROR is rejected
            ok_out, msg_out = app.action_mirror_jog_toggle_arm(safety_confirmed=True)
            self.assertFalse(ok_out)
            self.assertIn("实机镜像映射", msg_out)

            # 3) Enter SYNC_MIRROR -> jog before arming is rejected; arm without safety checkbox is rejected
            app.action_one_click_sync()
            ok_unarmed, msg_unarmed = app.action_joint_jog_step("left_hip_pitch_joint", +5.0)
            self.assertFalse(ok_unarmed)
            self.assertIn("未使能", msg_unarmed)

            ok_nocb, msg_nocb = app.action_mirror_jog_toggle_arm(safety_confirmed=False)
            self.assertFalse(ok_nocb)
            self.assertIn("勾选", msg_nocb)

            # 4) Arm all 20 DM motors in SYNC_MIRROR with safety confirmed -> holds current angle cleanly
            ok_arm, _ = app.action_mirror_jog_toggle_arm(safety_confirmed=True)
            self.assertTrue(ok_arm)
            self.assertTrue(app._mirror_jog_active)
            self.assertTrue(app.hw_mirror.pd_active)
            self.assertEqual(len(app.hw_mirror.pd_armed_joints), 20)
            self.assertEqual(app._mirror_jog_arm_btn.color, "red")

            # 5) ±5° step on left_hip_pitch updates real motor target by exact +5.0° / -5.0°
            q0_deg = math.degrees(app._mirror_jog_targets_rad["left_hip_pitch"])
            ok_p, _ = app.action_joint_jog_step("left_hip_pitch_joint", +5.0)
            self.assertTrue(ok_p)
            self.assertAlmostEqual(math.degrees(app._mirror_jog_targets_rad["left_hip_pitch"]), q0_deg + 5.0, places=1)
            self.assertAlmostEqual(
                math.degrees(app.hw_mirror.get_pd_commands()["left_hip_pitch"].q_des_rad),
                q0_deg + 5.0,
                places=1,
            )
            ok_m, _ = app.action_joint_jog_step("left_hip_pitch_joint", -5.0)
            self.assertTrue(ok_m)
            self.assertAlmostEqual(math.degrees(app._mirror_jog_targets_rad["left_hip_pitch"]), q0_deg, places=1)

            # 6) Strict global SAFE limit enforcement: left_hip_pitch safe [-45°, +115°], xml [-139.8°, +139.8°]
            app._mirror_jog_targets_rad["left_hip_pitch"] = math.radians(113.0)
            ok_over_safe, msg_over_safe = app.action_joint_jog_step("left_hip_pitch_joint", +5.0)
            self.assertFalse(ok_over_safe)
            self.assertIn("限位拦截", msg_over_safe)
            self.assertAlmostEqual(math.degrees(app._mirror_jog_targets_rad["left_hip_pitch"]), 113.0, places=2)

            # 7) Switch global parameter to XML limits -> +5° to 118° is now ALLOWED, while exceeding XML 139.8° is REJECTED!
            app.action_set_global_xml_limits(True)
            ok_xml_step, _ = app.action_joint_jog_step("left_hip_pitch_joint", +5.0)
            self.assertTrue(ok_xml_step)
            self.assertAlmostEqual(math.degrees(app._mirror_jog_targets_rad["left_hip_pitch"]), 118.0, places=1)
            # Tightening global XML -> safe limits while armed & holding at 118° (>115°) MUST be blocked (no snap!)
            msg_tight = app.action_set_global_xml_limits(False)
            self.assertIn("已拦截", msg_tight)
            self.assertTrue(app.backend.use_xml_limits)
            # Stepping past XML upper limit 139.8° MUST be rejected
            app._mirror_jog_targets_rad["left_hip_pitch"] = math.radians(137.0)
            ok_over_xml, msg_over_xml = app.action_joint_jog_step("left_hip_pitch_joint", +5.0)
            self.assertFalse(ok_over_xml)
            self.assertIn("限位拦截", msg_over_xml)
            self.assertAlmostEqual(math.degrees(app._mirror_jog_targets_rad["left_hip_pitch"]), 137.0, places=2)

            # 8) Servo joint in SYNC_MIRROR real mode is cleanly refused (DM-only hardware)
            ok_sv, msg_sv = app.action_joint_jog_step("head_yaw_joint", +5.0)
            self.assertFalse(ok_sv)
            self.assertIn("舵机", msg_sv)

            # 9) Stepping SYNC_MIRROR backend reflects jog target and sets active_experiment="live_hardware_mirror(jog_armed)"
            snap = app.backend.step(substeps=1)
            self.assertEqual(snap.active_experiment, "live_hardware_mirror(jog_armed)")

            # 10) Leaving SYNC_MIRROR automatically disarms all 20 motors!
            app.backend.set_mode(TwinMode.IN_AIR)
            app._refresh_top_bar_buttons()
            self.assertFalse(app.hw_mirror.pd_active)
            self.assertFalse(app._mirror_jog_active)

            # 11) IN_AIR simulation mode ±5° step obeys the exact same global limit rejection
            app.action_set_global_xml_limits(False)
            app.backend.set_manual_joint("left_arm_roll_joint", math.radians(24.0))
            ok_sim_over, msg_sim_over = app.action_joint_jog_step("left_arm_roll_joint", +5.0)
            self.assertFalse(ok_sim_over)
            self.assertIn("限位拦截", msg_sim_over)
            ok_sim_ok, _ = app.action_joint_jog_step("left_arm_roll_joint", -5.0)
            self.assertTrue(ok_sim_ok)
            self.assertAlmostEqual(
                math.degrees(float(app.backend.manual_target_q[CANONICAL_MJCF_JOINTS.index("left_arm_roll_joint")])),
                19.0,
                places=1,
            )
        finally:
            app.close()


if __name__ == "__main__":
    unittest.main()
