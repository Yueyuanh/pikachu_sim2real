"""End-to-end offline integration test: Digital Twin PACE Bridge <-> Standalone PACE Web Platform.

Verifies the complete 6-step visual workflow in simulation mode without opening any USB/CAN hardware:
  1. Digital Twin starts with companion HTTP/1.1 PACE Motor Bridge (TwinMode.PACE_REMOTE).
  2. PACE Web Server connects to Digital Twin over localhost, injects custom ground-truth
     friction/damping/bias/delay, and runs STL geometry preflight.
  3. Collects both Training & Cross-Gain Validation datasets over the live Twin Bridge.
  4. Runs CMA-ES PACE identification fitting, held-out cross-gain validation, and acceptance gate.
  5. Verifies SIMULATED demo export succeeds while official real-hardware overwrite is hard-blocked.
  6. Verifies Hardware mode safety checklist gating (never opens USB/CAN) and E-STOP.
"""

from __future__ import annotations

import http.client
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
PACE_DIR = REPO_ROOT / "02-real2sim-pace"
for _p in (str(REPO_ROOT), str(PACE_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from digital_twin.core.state_bus import TwinMode  # noqa: E402
from digital_twin.ui.viser_app import PikachuDigitalTwinApp  # noqa: E402
from web.server import PaceWebServer  # noqa: E402
from web.workbench import PaceWebWorkbench  # noqa: E402


def _http_json(port: int, method: str, path: str, payload: dict | None = None) -> tuple[int, dict]:
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=30.0)
    try:
        headers = {}
        body = None
        if payload is not None:
            headers["Content-Type"] = "application/json"
            body = json.dumps(payload).encode("utf-8")
        conn.request(method, path, body=body, headers=headers)
        resp = conn.getresponse()
        raw = resp.read().decode("utf-8")
        return resp.status, (json.loads(raw) if raw else {})
    finally:
        conn.close()


def _wait_job_done(web_port: int, timeout_s: float = 90.0) -> dict:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        code, st = _http_json(web_port, "GET", "/api/state")
        assert code == 200
        if not st["job"]["running"]:
            return st
        time.sleep(0.15)
    raise TimeoutError("PACE Web background job timed out")


class TestPaceWebAndTwinBridgeE2E(unittest.TestCase):
    def test_full_six_step_twin_remote_workflow_and_hardware_guards(self) -> None:
        cfg = yaml.safe_load((REPO_ROOT / "digital_twin" / "configs" / "twin_config.yaml").read_text(encoding="utf-8"))
        twin = PikachuDigitalTwinApp(
            cfg,
            host="127.0.0.1",
            port=0,
            use_mock_hw=True,
            use_mock_imu=True,
        )
        self.addCleanup(twin.close)
        self.assertIsNotNone(twin.pace_bridge)
        self.assertGreater(twin.pace_bridge_port, 0)

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            wb = PaceWebWorkbench(
                twin_target=f"127.0.0.1:{twin.pace_bridge_port}",
                datasets_root=tmp_dir / "datasets",
                fit_root=tmp_dir / "fits",
                sim_export_dir=tmp_dir / "sim_export",
                safety_record_path=tmp_dir / "operator_safety.local.yaml",
            )
            srv = PaceWebServer(wb, host="127.0.0.1", port=0)
            web_port = srv.start()
            self.addCleanup(srv.stop)

            # 0) HTML & static assets serve cleanly
            conn = http.client.HTTPConnection("127.0.0.1", web_port, timeout=5.0)
            conn.request("GET", "/")
            r_html = conn.getresponse()
            html_txt = r_html.read().decode("utf-8")
            conn.close()
            self.assertEqual(r_html.status, 200)
            self.assertIn("Real2Sim PACE", html_txt)

            # 1) Connect to live Digital Twin PACE Bridge & inject non-nominal ground truth
            code, c_res = _http_json(web_port, "POST", "/api/connect", {})
            self.assertEqual(code, 200)
            self.assertTrue(c_res["connected"])

            code, p_res = _http_json(
                web_port,
                "POST",
                "/api/sim_params",
                {"armature_scale": 1.35, "damping": 0.25, "friction": 0.14, "bias": 0.01, "delay_steps": 2},
            )
            self.assertEqual(code, 200)
            self.assertEqual(p_res["sim_params"]["delay_steps"], 2)

            # 2) Run STL geometry preflight for L2 single-joint left_knee
            code, pf = _http_json(
                web_port,
                "POST",
                "/api/preflight",
                {"stage": "L2_single", "joints": ["left_knee"], "duration_s": 2.5, "amp_scale": 0.4, "max_freq": 1.5},
            )
            self.assertEqual(code, 200)
            self.assertGreaterEqual(pf["min_clearance_mm"], 5.0)

            # 3a) Collect training dataset over LIVE Digital Twin PACE Bridge!
            code, st_tr = _http_json(
                web_port,
                "POST",
                "/api/collect/start",
                {
                    "stage": "L2_single",
                    "joints": ["left_knee"],
                    "round_kind": "train",
                    "duration_s": 2.5,
                    "amp_scale": 0.4,
                    "kp_scale": 0.6,
                    "max_freq": 1.5,
                    "real_time": False,
                },
            )
            self.assertEqual(code, 200)
            self.assertTrue(st_tr["started"])
            state_after_train = _wait_job_done(web_port)
            self.assertTrue(state_after_train["job"]["ok"], state_after_train["job"].get("error"))
            self.assertEqual(twin.backend.mode, TwinMode.PACE_REMOTE)
            self.assertGreater(twin.backend._pace_remote_step_count, 500)
            train_dir = state_after_train["job"]["result"]["run_dir"]

            # Preview dataset via Web API
            code, prev_ds = _http_json(web_port, "GET", f"/api/dataset_preview?path={train_dir}")
            self.assertEqual(code, 200)
            self.assertEqual(prev_ds["joint_names"], ["left_knee"])
            self.assertGreater(len(prev_ds["time"]), 20)

            # 3b) Collect held-out cross-gain validation dataset over LIVE Digital Twin PACE Bridge!
            code, st_va = _http_json(
                web_port,
                "POST",
                "/api/collect/start",
                {
                    "stage": "L2_single",
                    "joints": ["left_knee"],
                    "round_kind": "cross_gain_val",
                    "duration_s": 2.5,
                    "amp_scale": 0.4,
                    "kp_scale": 0.6,
                    "max_freq": 1.5,
                    "real_time": False,
                },
            )
            self.assertEqual(code, 200)
            state_after_val = _wait_job_done(web_port)
            self.assertTrue(state_after_val["job"]["ok"], state_after_val["job"].get("error"))
            val_dir = state_after_val["job"]["result"]["run_dir"]
            self.assertNotEqual(train_dir, val_dir)

            # 4) Run CMA-ES PACE fit via Web API
            code, st_fit = _http_json(
                web_port,
                "POST",
                "/api/fit/start",
                {"dataset_dir": train_dir, "population": 8, "iterations": 12, "max_delay": 4},
            )
            self.assertEqual(code, 200)
            state_after_fit = _wait_job_done(web_port)
            self.assertTrue(state_after_fit["job"]["ok"], state_after_fit["job"].get("error"))
            fit_run_dir = state_after_fit["job"]["result"]["run_dir"]
            self.assertLess(state_after_fit["job"]["result"]["best_joint_rms_rad"], 0.035)

            # 5) Run independent cross-gain validation & acceptance gate
            code, val_res = _http_json(
                web_port,
                "POST",
                "/api/validate",
                {"run_dir": fit_run_dir, "validation_dataset_dir": val_dir, "threshold_rad": 0.035},
            )
            self.assertEqual(code, 200)
            self.assertTrue(val_res["validation"]["cross_gain"])
            self.assertTrue(val_res["passed"], val_res["evaluation"])

            # 6) Export: SIMULATED demo succeeds, official real overwrite is HARD-BLOCKED!
            code, exp_demo = _http_json(
                web_port,
                "POST",
                "/api/export",
                {"run_dirs": [fit_run_dir], "target": "demo"},
            )
            self.assertEqual(code, 200)
            self.assertTrue(Path(exp_demo["identified_yaml"]).is_file())
            self.assertEqual(
                yaml.safe_load(Path(exp_demo["identified_yaml"]).read_text(encoding="utf-8"))["metadata"]["status"],
                "SIMULATED",
            )

            code_blk, exp_blk = _http_json(
                web_port,
                "POST",
                "/api/export",
                {"run_dirs": [fit_run_dir], "target": "official"},
            )
            self.assertEqual(code_blk, 400)
            self.assertIn("禁止覆盖", exp_blk["error"])

            # 7) Seamless mode switch to Hardware -> blocked without safety record & confirm_enable (zero USB open!)
            code, _ = _http_json(web_port, "POST", "/api/mode", {"mode": "hardware"})
            self.assertEqual(code, 200)
            code_hw_blk, hw_blk = _http_json(
                web_port,
                "POST",
                "/api/collect/start",
                {"stage": "L2_single", "joints": ["left_knee"], "confirm_enable": False},
            )
            self.assertEqual(code_hw_blk, 400)
            self.assertIn("勾选", hw_blk["error"])

            # Visual 7-item operator safety record signing works without hand-editing YAML
            code_sf, sf_res = _http_json(
                web_port,
                "POST",
                "/api/safety_record",
                {
                    "operator": "TestOperator",
                    "checks": {
                        "torso_rigidly_supported": True,
                        "passive_joints_fixed_at_chirp_centers": True,
                        "physical_estop_tested": True,
                        "motor_watchdog_tested": True,
                        "normal_disable_supported": True,
                        "workspace_and_cables_clear": True,
                        "digital_twin_acceptance_reviewed": True,
                    },
                },
            )
            self.assertEqual(code_sf, 200)
            self.assertTrue(sf_res["valid"])

            # 8) E-STOP endpoint works cleanly
            code_es, es_res = _http_json(web_port, "POST", "/api/estop", {})
            self.assertEqual(code_es, 200)
            self.assertTrue(es_res["ok"])

    def test_hardware_enumeration_dict_and_twin_sync_mirror_relay(self) -> None:
        from unittest.mock import patch
        from common.hardware_io import MockOfflineRig
        from common.config import load_pace_config

        cfg = yaml.safe_load((REPO_ROOT / "digital_twin" / "configs" / "twin_config.yaml").read_text(encoding="utf-8"))
        twin = PikachuDigitalTwinApp(
            cfg,
            host="127.0.0.1",
            port=0,
            use_mock_hw=True,
            use_mock_imu=True,
        )
        self.addCleanup(twin.close)
        # Simulate user already having 8082 Digital Twin connected in SYNC_MIRROR
        twin.action_one_click_sync()
        self.assertTrue(twin.hw_mirror.get_snapshot()["summary"].connected)

        pace_cfg = load_pace_config()
        fake_devs = [
            {"index": 0, "type": "USB2CANFD_D", "serial": pace_cfg.buses["can_lower"]["serial"], "access": True},
            {"index": 1, "type": "USB2CANFD_D", "serial": pace_cfg.buses["can_upper"]["serial"], "access": True},
        ]

        with tempfile.TemporaryDirectory() as tmp:
            wb = PaceWebWorkbench(
                twin_target=f"127.0.0.1:{twin.pace_bridge_port}",
                datasets_root=Path(tmp) / "datasets",
                fit_root=Path(tmp) / "fits",
                sim_export_dir=Path(tmp) / "sim_export",
                safety_record_path=Path(tmp) / "operator_safety.local.yaml",
            )
            wb.mode = "hardware"
            with patch("dmcan_fd.enumerate_dmcan_devices", return_value=fake_devs):
                chk = wb.check_connection()
            self.assertTrue(chk["connected"], chk)
            self.assertEqual(chk["matched_buses"], {"can_lower": True, "can_upper": True})
            self.assertTrue(chk["twin_relay_connected"])

            # Verify hardware relay opens inside 8082 Digital Twin in SYNC_MIRROR without USB conflict
            def _fake_dm_rig(_c, js):
                r = MockOfflineRig(js, real_time=False)
                r.backend_name = "hardware"
                return r

            with patch("common.hardware_io.DMCanFDRig", side_effect=_fake_dm_rig):
                res_open = twin.backend.pace_remote_open(["left_knee"], backend="hardware", label="hw_test")
                self.assertTrue(res_open["ok"])
                self.assertEqual(res_open["backend_name"], "hardware")
                self.assertEqual(twin.backend.mode, TwinMode.SYNC_MIRROR)
                # Background hw_mirror paused while DMCanFDRig holds USB exclusively
                self.assertFalse(twin.hw_mirror.get_snapshot()["summary"].connected)
                twin.backend.pace_remote_enable_joints(["left_knee"])
                res_step = twin.backend.pace_remote_send_mit_robot({"left_knee": [10.0, 0.5, 0.4, 0.0, 0.0]}, wait_ms=0.0)
                self.assertTrue(res_step["ok"])
                snap = twin.backend.step(substeps=0)
                self.assertTrue(snap.active_experiment.startswith("live_hardware_mirror(pace_hw:"))
                self.assertTrue(snap.hw_summary.connected)
                # Closing PACE hardware session restores background SYNC_MIRROR polling automatically!
                twin.backend.pace_remote_close()
                self.assertTrue(twin.hw_mirror.get_snapshot()["summary"].connected)

    def test_head_dm_group_web_workflow_end_to_end(self) -> None:
        cfg = yaml.safe_load((REPO_ROOT / "digital_twin" / "configs" / "twin_config.yaml").read_text(encoding="utf-8"))
        twin = PikachuDigitalTwinApp(
            cfg,
            host="127.0.0.1",
            port=0,
            use_mock_hw=True,
            use_mock_imu=True,
        )
        self.addCleanup(twin.close)

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            wb = PaceWebWorkbench(
                twin_target=f"127.0.0.1:{twin.pace_bridge_port}",
                datasets_root=tmp_dir / "datasets",
                fit_root=tmp_dir / "fits",
                sim_export_dir=tmp_dir / "sim_export",
                safety_record_path=tmp_dir / "operator_safety.local.yaml",
            )
            srv = PaceWebServer(wb, host="127.0.0.1", port=0)
            web_port = srv.start()
            self.addCleanup(srv.stop)

            code, st = _http_json(web_port, "GET", "/api/state")
            self.assertEqual(code, 200)
            self.assertEqual(st["calibration"]["total_dm_joints"], 20)
            cal_names = [r["name"] for r in st["calibration"]["rows"]]
            self.assertIn("head_pitch", cal_names)
            self.assertIn("head_roll", cal_names)
            group_keys = [g["key"] for g in st["groups"]]
            self.assertIn("head_dm", group_keys)
            self.assertIn("arms_head_10", group_keys)

            # Collect train & cross-gain validation for head_dm (L3_limb)
            code, _ = _http_json(
                web_port,
                "POST",
                "/api/sim_params",
                {"armature_scale": 1.3, "damping": 0.22, "friction": 0.12, "bias": 0.008, "delay_steps": 1},
            )
            self.assertEqual(code, 200)

            code, _ = _http_json(
                web_port,
                "POST",
                "/api/collect/start",
                {
                    "stage": "L3_limb",
                    "group": "head_dm",
                    "round_kind": "train",
                    "amp_scale": 0.7,
                    "max_freq": 2.0,
                    "real_time": False,
                },
            )
            self.assertEqual(code, 200)
            st_tr = _wait_job_done(web_port)
            self.assertTrue(st_tr["job"]["ok"], st_tr["job"].get("error"))
            train_dir = st_tr["job"]["result"]["run_dir"]
            self.assertEqual(st_tr["job"]["result"]["joint_names"], ["head_pitch", "head_roll"])

            code, _ = _http_json(
                web_port,
                "POST",
                "/api/collect/start",
                {
                    "stage": "L3_limb",
                    "group": "head_dm",
                    "round_kind": "cross_gain_val",
                    "amp_scale": 0.7,
                    "max_freq": 2.0,
                    "real_time": False,
                },
            )
            self.assertEqual(code, 200)
            st_va = _wait_job_done(web_port)
            self.assertTrue(st_va["job"]["ok"], st_va["job"].get("error"))
            val_dir = st_va["job"]["result"]["run_dir"]

            for directory, scale in ((train_dir, 1.0), (val_dir, 0.70)):
                meta = json.loads((Path(directory) / "pace_meta.json").read_text())
                self.assertEqual(meta["num_raw_chirp_samples"], 4000)
                controller = meta["controller"]
                self.assertEqual(controller["kp"], [24.0 * scale, 22.0 * scale])
                self.assertEqual(controller["kd"], [1.8, 1.2])

            # CMA-ES fit + held-out cross-gain validation + demo export
            code, _ = _http_json(
                web_port,
                "POST",
                "/api/fit/start",
                {"dataset_dir": train_dir, "population": 10, "iterations": 15, "max_delay": 4},
            )
            self.assertEqual(code, 200)
            st_fit = _wait_job_done(web_port, timeout_s=480)
            self.assertTrue(st_fit["job"]["ok"], st_fit["job"].get("error"))
            fit_run_dir = st_fit["job"]["result"]["run_dir"]

            code, val_res = _http_json(
                web_port,
                "POST",
                "/api/validate",
                {"run_dir": fit_run_dir, "validation_dataset_dir": val_dir, "threshold_rad": 0.035},
            )
            self.assertEqual(code, 200)
            self.assertTrue(val_res["validation"]["cross_gain"])
            self.assertTrue(val_res["passed"], val_res["evaluation"])

            code, exp_res = _http_json(
                web_port,
                "POST",
                "/api/export",
                {"run_dirs": [fit_run_dir], "target": "demo"},
            )
            self.assertEqual(code, 200)
            self.assertEqual(exp_res["exported_joint_count"], 2)
            exported_json = json.loads(Path(exp_res["mjlab_export_json"]).read_text(encoding="utf-8"))
            self.assertEqual(sorted(exported_json["joints"].keys()), ["head_pitch_joint", "head_roll_joint"])


if __name__ == "__main__":
    unittest.main()
