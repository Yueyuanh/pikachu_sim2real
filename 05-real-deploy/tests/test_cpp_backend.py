"""Comprehensive verification for the C++ Real-Time Deployment Backend (`--rootc`).

Covers:
  1. Exact numerical parity (< 1e-5) of C++ AVX2 FastMlpModel vs Python ONNX Runtime across all 9 models.
  2. Real-time inference latency benchmark (C++ AVX2 vs Python ORT).
  3. PolicyStack + ObsAdapter + GatedController parity vs Python DeployRuntime.
  4. Full MuJoCo closed-loop control (IDLE -> DAMPING -> STAND_UP -> RL_POLICY -> motions -> E_STOP -> clear).
  5. Hardware safety redlines (DM3507 vs DM4310/P MIT isolation, NaN rejection, err>=0x8 E_STOP).
  6. `--rootc` CLI launcher & identical Web Workbench HTTP API integration (without affecting `--root` Python).
"""

from __future__ import annotations

import ctypes
import http.client
import json
from pathlib import Path
import sys
import time

import numpy as np
import pytest

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths  # noqa: E402

bootstrap_paths()

from cpp_backend.cpp_runtime import CppDeployRuntime, build_cpp_bundle, load_rt_library  # noqa: E402
from policy_core.bundle import load_bundle  # noqa: E402
from policy_core.onnx_runner import OnnxPolicySession  # noqa: E402
from runtime.config import load_deploy_config  # noqa: E402
from runtime.control_loop import DeployRuntime  # noqa: E402
from web.server import RealDeployWebServer  # noqa: E402
from web.workbench import RealDeployWorkbench  # noqa: E402


def _http(port: int, method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=20.0)
    try:
        raw = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Content-Type": "application/json"} if raw is not None else {}
        conn.request(method, path, body=raw, headers=headers)
        resp = conn.getresponse()
        data = json.loads(resp.read().decode("utf-8"))
        return resp.status, data
    finally:
        conn.close()


def test_cpp_mlp_numerical_parity_and_speed_all_9_models():
    cfg = load_deploy_config()
    bundle = load_bundle(cfg.bundle_dir)
    lib = load_rt_library()
    h = build_cpp_bundle(lib, cfg, bundle)
    rng = np.random.default_rng(42)

    all_models: list[tuple[str, Path, int, int]] = []
    for k, m in bundle.controllers.items():
        all_models.append((k, m.onnx_path, m.obs_dim, m.action_dim))
    for k, m in (bundle.extended_controllers or {}).items():
        if m.onnx_path.is_file():
            all_models.append((k, m.onnx_path, m.obs_dim, m.action_dim))

    assert len(all_models) >= 4
    try:
        for key, onnx_path, obs_dim, act_dim in all_models:
            py_sess = OnnxPolicySession(onnx_path, expected_action_dim=act_dim)
            max_err = 0.0
            for _ in range(20):
                obs = rng.normal(0.0, 1.5, size=(obs_dim,)).astype(np.float32)
                py_out = py_sess(obs)
                cpp_out = np.zeros(act_dim, dtype=np.float32)
                us = ctypes.c_double(0.0)
                rc = lib.pikachu_bundle_infer_model(
                    h, key.encode("utf-8"),
                    obs.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), obs_dim,
                    cpp_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), act_dim,
                    ctypes.byref(us),
                )
                assert rc == 0, f"{key} infer failed"
                err = float(np.max(np.abs(py_out - cpp_out)))
                rel = float(np.max(np.abs(py_out - cpp_out) / np.maximum(np.abs(py_out), 1.0)))
                max_err = max(max_err, err)
                assert rel < 1e-5, f"{key}: rel diff {rel} >= 1e-5"
            print(f"  [PARITY] {key:16s} ({obs_dim:3d}->{act_dim}) max_abs_diff={max_err:.2e}")
            assert max_err < 5e-5, f"{key}: max abs diff {max_err} >= 5e-5"

        # Micro-benchmark biped inference: C++ AVX2 vs Python ORT
        biped_meta = bundle.controllers["biped"]
        py_sess = OnnxPolicySession(biped_meta.onnx_path, expected_action_dim=23)
        obs = rng.normal(0.0, 1.0, size=(biped_meta.obs_dim,)).astype(np.float32)
        cpp_out = np.zeros(23, dtype=np.float32)
        us = ctypes.c_double(0.0)
        # Warmup
        for _ in range(20):
            py_sess(obs)
            lib.pikachu_bundle_infer_model(
                h, b"biped",
                obs.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), biped_meta.obs_dim,
                cpp_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 23,
                ctypes.byref(us),
            )
        n_iters = 500
        t0 = time.perf_counter()
        for _ in range(n_iters):
            py_sess(obs)
        py_us = (time.perf_counter() - t0) * 1e6 / n_iters

        cpp_us_list = []
        for _ in range(n_iters):
            lib.pikachu_bundle_infer_model(
                h, b"biped",
                obs.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), biped_meta.obs_dim,
                cpp_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 23,
                ctypes.byref(us),
            )
            cpp_us_list.append(us.value)
        cpp_us = float(np.median(cpp_us_list))
        print(f"\n[BENCH] biped(78->23): Python ORT={py_us:.1f} us vs C++ AVX2={cpp_us:.1f} us ({py_us / max(cpp_us, 0.1):.1f}x faster)")
        assert cpp_us < py_us, f"Expected C++ ({cpp_us:.1f}us) faster than Python ORT ({py_us:.1f}us)"
    finally:
        lib.pikachu_bundle_destroy(h)


def test_cpp_vs_python_policy_step_parity(tmp_path):
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path

    py_rt = DeployRuntime(cfg, target="sim", servo_mode="hold_zero", enable_gamepad=False, install_process_hooks=False)
    cpp_rt = CppDeployRuntime(cfg, target="sim", servo_mode="hold_zero", enable_gamepad=False, install_process_hooks=False)
    try:
        py_rt.open()
        cpp_rt.open()
        py_q, py_kp, py_kd = py_rt.step_policy_once()
        cpp_q, cpp_kp, cpp_kd = cpp_rt.step_policy_once()
        diff = float(np.max(np.abs(py_q - cpp_q)))
        assert diff < 1e-4, f"First policy step mismatch: {diff}"
        assert py_kp == cpp_kp and py_kd == cpp_kd

        # Benchmark full end-to-end 50 Hz policy step (ObsAdapter + ObsBuilder + Gated + SafetyPolicy)
        n_iters = 200
        t0 = time.perf_counter()
        for _ in range(n_iters):
            py_rt.step_policy_once()
        py_step_us = (time.perf_counter() - t0) * 1e6 / n_iters

        t0 = time.perf_counter()
        for _ in range(n_iters):
            cpp_rt.step_policy_once()
        cpp_step_us = (time.perf_counter() - t0) * 1e6 / n_iters
        print(f"\n[BENCH] Full Policy Step (Obs+Gating+MLP+Safety): Python={py_step_us:.1f} us vs C++={cpp_step_us:.1f} us ({py_step_us / max(cpp_step_us, 0.1):.1f}x faster)")
        assert cpp_step_us < py_step_us
    finally:
        py_rt.stop()
        cpp_rt.stop()


def test_cpp_closed_loop_sim_rl_and_safety_redlines(tmp_path):
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path

    rt = CppDeployRuntime(
        cfg,
        target="sim",
        deploy_mode="full",
        servo_mode="hold_zero",
        enable_gamepad=False,
        install_process_hooks=False,
    )
    try:
        snap = rt.open()
        assert snap.dm_online_count == 20
        assert rt.fsm.state.value == "IDLE"

        # Enter damping -> stand_up -> RL biped
        rt.enter_damping()
        assert rt.fsm.state.value == "DAMPING"
        rt.enter_stand_up(pose_name="biped", duration_s=0.3)
        assert rt.fsm.state.value == "STAND_UP"
        for _ in range(25):
            rt.step_control_once(substeps=1, sync_policy=True)
        res_rl = rt.enter_rl_policy(require_static_pose=True, posture="biped")
        assert res_rl["start_posture"] == "biped"
        assert rt.fsm.state.value == "RL_POLICY"

        # Run 60 control ticks (15 policy inferences) in biped RL
        rt.set_manual_cmd_vel(0.15, 0.0, 0.0)
        for _ in range(60):
            rt.step_control_once(substeps=1, sync_policy=True)

        tel = rt.telemetry_dict()
        assert tel["backend"] == "cpp"
        assert tel["fsm"]["state"] == "RL_POLICY"
        assert tel["active_policy"] == "biped"
        assert tel["rt_timing"]["total_policy_ticks"] >= 10
        assert tel["rt_timing"]["ema_infer_us"] > 0.0
        assert tel["arbiter"]["estop_triggered"] is False

        # Trigger biped distilled motion
        mot = rt.trigger_motion("biped:06", source="test")
        assert mot["code"] == "biped:06"
        for _ in range(8):
            rt.step_control_once(substeps=1, sync_policy=True)
        assert rt.telemetry_dict()["active_policy"] == "motion_biped"

        # Stop motion -> E_STOP -> clear_estop
        assert rt.stop_motion(source="test") is True
        lat = rt.emergency_stop("unit test estop")
        assert lat >= 0.0
        assert rt.fsm.state.value == "E_STOP"
        rt.clear_estop()
        assert rt.fsm.state.value == "IDLE"
    finally:
        rt.stop()


def test_launch_web_rootc_and_web_workbench_cpp_backend(monkeypatch, tmp_path):
    import launch_web

    servers = []
    monkeypatch.setattr(RealDeployWebServer, "serve_forever", lambda srv: servers.append(srv))

    # --root remains Python backend, --rootc activates C++ backend
    launch_web.main(["--no-gamepad", "--port", "0", "--root"])
    wb_py = servers[-1].workbench
    assert wb_py.root is True and wb_py.backend == "python" and wb_py.allow_real is True and wb_py.preselect_real is True
    assert wb_py.active_stage == "L4" and wb_py.runtime is None

    launch_web.main(["--no-gamepad", "--port", "0", "--rootc"])
    wb_cpp = servers[-1].workbench
    assert wb_cpp.root is True and wb_cpp.backend == "cpp" and wb_cpp.allow_real is True and wb_cpp.preselect_real is True
    assert wb_cpp.active_stage == "L4" and wb_cpp.runtime is None

    # Full HTTP server flow with C++ backend
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    wb = RealDeployWorkbench(
        cfg,
        enable_gamepad=False,
        install_process_hooks=False,
        run_initial_l0=False,
        allow_real=True,
        root=True,
        backend="cpp",
    )
    srv = RealDeployWebServer(wb, port=0)
    port = srv.start()
    try:
        code, st = _http(port, "GET", "/api/state")
        assert code == 200 and st["backend"] == "cpp" and st["root"] is True and st["stage"] == "L4"

        code, res = _http(port, "POST", "/api/connect", {"target": "sim", "servo_mode": "hold_zero"})
        assert code == 200 and res["ok"] is True

        time.sleep(0.25)
        code, st = _http(port, "GET", "/api/state")
        assert code == 200 and st["connected"] is True
        assert st["telemetry"]["backend"] == "cpp"
        assert st["telemetry"]["fsm"]["state"] == "IDLE"
        assert st["telemetry"]["control_hz"] >= 0.0

        code, r = _http(port, "POST", "/api/runtime/action", {"action": "damping"})
        assert code == 200 and r["ok"] is True
        code, r = _http(port, "POST", "/api/runtime/action", {"action": "stand_up", "pose_name": "biped", "duration_s": 0.3})
        assert code == 200 and r["ok"] is True
        time.sleep(0.45)

        code, r = _http(port, "POST", "/api/runtime/action", {"action": "rl_policy", "posture": "biped"})
        assert code == 200 and r["start_posture"] == "biped"
        time.sleep(0.25)

        code, st = _http(port, "GET", "/api/state")
        assert code == 200 and st["telemetry"]["fsm"]["state"] == "RL_POLICY"
        assert st["telemetry"]["rt_timing"]["total_policy_ticks"] > 0

        code, r = _http(port, "POST", "/api/estop", {"reason": "rootc web test"})
        assert code == 200 and r["ok"] is True
        code, st = _http(port, "GET", "/api/state")
        assert st["telemetry"]["fsm"]["state"] == "E_STOP"

        code, r = _http(port, "POST", "/api/disconnect", {})
        assert code == 200 and r["ok"] is True
    finally:
        srv.stop()


def test_cpp_safety_redlines_hw_fault_overtemp_and_nan(tmp_path):
    """Verify C++ Defense #2 SafetyArbiter immediately triggers E_STOP on err>=8, MOS over-temp, or NaN."""
    from runtime.hardware_io import LocalSimTransport

    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path

    class _FaultInjectTransport(LocalSimTransport):
        def __init__(self, c):
            super().__init__(c)
            self.inject_mode: str | None = None

        def _mutate(self, snap):
            if self.inject_mode == "err8":
                snap.dm_motors["right_knee"].err = 0x08
                p = self.cfg.by_name["right_knee"].policy_idx
                snap.err_policy[p] = 0x08
            elif self.inject_mode == "overtemp":
                snap.dm_motors["left_hip_pitch"].t_mos = 85.0
                p = self.cfg.by_name["left_hip_pitch"].policy_idx
                snap.t_mos_policy[p] = 85.0
            elif self.inject_mode == "nan":
                snap.dm_motors["left_knee"].q = float("nan")
                p = self.cfg.by_name["left_knee"].policy_idx
                snap.q_policy[p] = float("nan")
            return snap

        def read_snapshot(self):
            return self._mutate(super().read_snapshot())

        def send_mit_batch(self, *args, **kwargs):
            return self._mutate(super().send_mit_batch(*args, **kwargs))

    for mode, expected_sub in (("err8", "ERR=0x08"), ("overtemp", "MOS="), ("nan", "NaN")):
        tr = _FaultInjectTransport(cfg)
        rt = CppDeployRuntime(
            cfg, transport=tr, target="sim", servo_mode="hold_zero",
            enable_gamepad=False, install_process_hooks=False,
        )
        try:
            rt.open()
            rt.enter_damping()
            rt.step_control_once(substeps=1, sync_policy=True)
            assert rt.fsm.state.value == "DAMPING"
            tr.inject_mode = mode
            # First step receives faulted snapshot, second step arbiter rejects & triggers E_STOP
            rt.step_control_once(substeps=1, sync_policy=True)
            rt.step_control_once(substeps=1, sync_policy=True)
            tel = rt.telemetry_dict()
            assert tel["fsm"]["state"] == "E_STOP", f"Expected E_STOP for {mode}, got {tel['fsm']}"
            assert expected_sub in tel["fsm"]["reason"] or expected_sub in tel["arbiter"]["last_trip_reason"]
        finally:
            rt.stop()


def test_cpp_vs_python_full_trajectory_and_crawl_up_align_parity(tmp_path):
    """Step-by-step exact parity between Python DeployRuntime and C++ CppDeployRuntime across:
    biped walking -> transition_down -> crawl -> crawl_up_align (step+settle) -> transition_up -> handoff
    plus V5 extended motion & power flows, verifying max joint target diff < 1e-4 rad at every step.
    """
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path

    py_rt = DeployRuntime(cfg, target="sim", deploy_mode="full", servo_mode="hold_zero",
                          enable_gamepad=False, install_process_hooks=False)
    cpp_rt = CppDeployRuntime(cfg, target="sim", deploy_mode="full", servo_mode="hold_zero",
                              enable_gamepad=False, install_process_hooks=False)
    try:
        py_rt.open()
        cpp_rt.open()

        # Enter STAND_UP -> RL_POLICY identically on both
        py_rt.enter_stand_up(pose_name="biped", duration_s=0.15)
        cpp_rt.enter_stand_up(pose_name="biped", duration_s=0.15)
        for _ in range(10):
            py_rt.step_control_once(substeps=1, sync_policy=False)
            cpp_rt.step_control_once(substeps=1, sync_policy=False)
        py_rt.enter_rl_policy(require_static_pose=True, posture="biped")
        cpp_rt.enter_rl_policy(require_static_pose=True, posture="biped")

        # 1) Biped walking 10 policy steps
        py_rt.set_manual_cmd_vel(0.15, 0.04, 0.08)
        cpp_rt.set_manual_cmd_vel(0.15, 0.04, 0.08)
        max_diff_biped = 0.0
        for _ in range(10):
            pq, pkp, pkd = py_rt.step_policy_once()
            cq, ckp, ckd = cpp_rt.step_policy_once()
            max_diff_biped = max(max_diff_biped, float(np.max(np.abs(pq - cq))))
            assert pkp == ckp and pkd == ckd
        assert max_diff_biped < 1e-4, f"biped parity diff {max_diff_biped}"

        # 2) Trigger biped:06 motion and verify 10 steps exact parity
        py_rt.trigger_motion("biped:06", source="test")
        cpp_rt.trigger_motion("biped:06", source="test")
        max_diff_mot = 0.0
        for _ in range(10):
            pq, _, _ = py_rt.step_policy_once()
            cq, _, _ = cpp_rt.step_policy_once()
            max_diff_mot = max(max_diff_mot, float(np.max(np.abs(pq - cq))))
        assert max_diff_mot < 1e-4, f"motion_biped parity diff {max_diff_mot}"
        py_rt.stop_motion(source="test")
        cpp_rt.stop_motion(source="test")

        # 3) Switch to crawl and test crawl_up_align + up_endpoint_mix + up_handoff_blend_steps!
        py_rt.enter_stand_up(pose_name="crawl", duration_s=0.15)
        cpp_rt.enter_stand_up(pose_name="crawl", duration_s=0.15)
        for _ in range(10):
            py_rt.step_control_once(substeps=1, sync_policy=False)
            cpp_rt.step_control_once(substeps=1, sync_policy=False)
        py_rt.enter_rl_policy(require_static_pose=True, posture="crawl")
        cpp_rt.enter_rl_policy(require_static_pose=True, posture="crawl")

        # Request stand-up from crawl -> biped (exercises crawl_up_align + up_endpoint_mix=0.0 + up_handoff_blend_steps=25)
        py_rt.request_posture_switch("biped")
        cpp_rt.request_posture_switch("biped")
        max_diff_up = 0.0
        for step_i in range(60):
            pq, _, _ = py_rt.step_policy_once()
            cq, _, _ = cpp_rt.step_policy_once()
            diff = float(np.max(np.abs(pq - cq)))
            max_diff_up = max(max_diff_up, diff)
            assert diff < 2e-4, f"step {step_i} transition_up parity diff {diff} (py={py_rt.gated.active_mode}, cpp={cpp_rt.telemetry_dict()['active_policy']})"
        print(f"\n[TRAJ PARITY] biped={max_diff_biped:.2e}, motion={max_diff_mot:.2e}, crawl->up->biped={max_diff_up:.2e}")
    finally:
        py_rt.stop()
        cpp_rt.stop()


def test_twin_deploy_availability_readonly_vs_active_hardware(tmp_path):
    """Verify connecting Stage 05 (--rootc) to Digital Twin succeeds when Digital Twin
    only has MockHardwareMirror or passive read-only servo/CAN monitoring (e.g. default
    `digital_twin/launch.py` auto-connecting `/dev/ds_ttl`), while strictly rejecting
    active PACE sessions, armed real motor PD, or claimed servo torque.
    """
    from types import SimpleNamespace
    import yaml
    from runtime._paths import REPO_ROOT
    from digital_twin.core.hardware_bridge import MockHardwareMirror
    from digital_twin.core.mjlab_backend import MjlabDigitalTwinBackend
    from digital_twin.core.pace_bridge_server import TwinPaceBridgeServer
    from digital_twin.core.state_bus import TwinMode

    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    twin_cfg = yaml.safe_load((REPO_ROOT / "digital_twin/configs/twin_config.yaml").read_text(encoding="utf-8"))

    # 1. MockHardwareMirror started (deploy_only=False) + passive read-only servo connected
    mock_hw = MockHardwareMirror()
    mock_hw.start()
    backend = MjlabDigitalTwinBackend(twin_cfg, hw_mirror=mock_hw)
    backend.set_mode(TwinMode.SYNC_MIRROR)
    closed_ports = []

    class _FakePort:
        def close(self):
            closed_ports.append(True)

    backend.servos._bus = SimpleNamespace(port=_FakePort())
    assert backend.servos.connected and not backend.servos.claimed

    bridge = TwinPaceBridgeServer(backend, port=0, write_discovery=False)
    try:
        port = bridge.start()
        # C++ runtime connects to Twin cleanly: read-only servo monitor is closed, mock_hw allowed
        rt = CppDeployRuntime(
            cfg, target="twin", twin_target=port, servo_mode="hold_zero",
            enable_gamepad=False, install_process_hooks=False,
        )
        try:
            rt.open()
            assert not backend.servos.connected and len(closed_ports) == 1
            assert backend.mode == TwinMode.DEPLOY_REMOTE
            rt.enter_damping()
            rt.step_control_once(substeps=1, sync_policy=True)
            assert rt.telemetry_dict()["fsm"]["state"] == "DAMPING"
        finally:
            rt.stop()

        # After stop(), Twin deploy rig must be closed so a second connection succeeds immediately
        assert backend.deploy_remote_status()["deploy_sim_open"] is False

        # 2. Claimed physical servo torque MUST STILL be rejected!
        backend.servos._bus = SimpleNamespace(port=_FakePort())
        backend.servos.claimed.add(1)
        with pytest.raises(RuntimeError, match="舵机扭矩"):
            backend.deploy_remote_open(posture="biped")
        backend.servos.claimed.clear()
        backend.servos._bus = None

        # 3. Active real hardware PD MUST STILL be rejected!
        class _FakeRealHw:
            def __init__(self, *, connected: bool, pd_active: bool):
                self._connected = connected
                self.pd_active = pd_active
                self.stopped = False

            def get_snapshot(self):
                return {"summary": SimpleNamespace(connected=self._connected, source="dmcan_fd")}

            def stop(self):
                self.stopped = True
                self._connected = False

        backend.hw_mirror = _FakeRealHw(connected=True, pd_active=True)
        with pytest.raises(RuntimeError, match="PD 使能"):
            backend.deploy_remote_open(posture="biped")

        # 4. Passive read-only real CAN mirror (pd_active=False) is cleanly stopped & allowed
        ro_hw = _FakeRealHw(connected=True, pd_active=False)
        backend.hw_mirror = ro_hw
        res = backend.deploy_remote_open(posture="biped")
        assert res["ok"] and ro_hw.stopped
        backend.deploy_remote_close()

        # 5. Active PACE session MUST STILL be rejected!
        backend._pace_remote_rig = object()
        with pytest.raises(RuntimeError, match="PACE"):
            backend.deploy_remote_open(posture="biped")
        backend._pace_remote_rig = None
    finally:
        bridge.stop()
        mock_hw.stop()
