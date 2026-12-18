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
from digital_twin.core.hardware_bridge import MockHardwareMirror  # noqa: E402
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
            self.assertIn("20/20", payload["hw_meta"])
            self.assertIn("motors", payload)
            self.assertEqual(len(payload["motors"]["rows"]), 20)
            self.assertEqual(payload["motors"]["rows"][0][0], "on")
            self.assertIn("plot", payload)
            self.assertEqual(len(payload["plot"]["q"]), 20)
            self.assertEqual(len(payload["plot"]["dq"]), 20)
            self.assertEqual(len(payload["plot"]["tau"]), 20)
            self.assertEqual(len(payload["plot"]["t_mos"]), 20)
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

            # Verify real2twin_mapping.yaml direction alignment (only left_elbow=+1, other 19 DM motors=-1)
            dm_joints = [j for j in app.hw_mirror.cfg.joints if j.is_dm_motor]
            self.assertEqual(len(dm_joints), 20)
            for j in dm_joints:
                expected_dir = 1 if j.name == "left_elbow" else -1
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
            self.assertIn("20/20", app._quick_status_md.content)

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
                motor_indices=app._dm_canonical_indices,
            )
            self.assertEqual(len(hud["motors"]["rows"]), 20)
            self.assertTrue(all(r[0] == "on" for r in hud["motors"]["rows"]))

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

            # 4) Test E-STOP button (broadcasts 3x 0xFD, pauses backend, sets trip tone)
            estop_msg = app.action_estop()
            self.assertIn("0xFD", estop_msg)
            self.assertTrue(app.backend.estop_active)
            self.assertTrue(app.backend.paused)
            snap_estop = app.backend.step(substeps=1)
            self.assertEqual(snap_estop.safety_tone, "trip")

            # 5) Test one-click sync disconnect button
            app.action_sync_disconnect()
            self.assertEqual(app.backend.mode, TwinMode.IN_AIR)
            self.assertFalse(app.hw_mirror.get_snapshot()["summary"].connected)
            self.assertFalse(app.imu_source.get_latest().connected)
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


if __name__ == "__main__":
    unittest.main()
