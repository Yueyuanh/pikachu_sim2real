"""End-to-end L0 test: DeployRuntime <-> TwinDeployTransport <-> Digital Twin Bridge (port 0)."""

from __future__ import annotations

from pathlib import Path
import sys
import numpy as np

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from digital_twin.core.mjlab_backend import MjlabDigitalTwinBackend
from digital_twin.core.pace_bridge_server import TwinPaceBridgeServer
from digital_twin.core.state_bus import TwinMode
from runtime.config import load_deploy_config
from runtime.control_loop import DeployRuntime
from telemetry.replay_compare import summarize_recording


def test_l0_twin_deploy_end_to_end_and_blackbox_estop(tmp_path):
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path

    # Spin up in-process Digital Twin backend + keep-alive bridge on ephemeral port
    import yaml
    from runtime._paths import REPO_ROOT

    twin_cfg = yaml.safe_load((REPO_ROOT / "digital_twin/configs/twin_config.yaml").read_text(encoding="utf-8"))
    backend = MjlabDigitalTwinBackend(twin_cfg)
    backend.set_mode(TwinMode.IN_AIR)
    bridge = TwinPaceBridgeServer(backend, port=0, write_discovery=False)
    bridge_port = bridge.start()

    rt = DeployRuntime(
        cfg,
        target="twin",
        twin_target=bridge_port,
        deploy_mode="biped-only",
        servo_mode="hold_zero",
        torque_scale=1.0,
        enable_gamepad=False,
        install_process_hooks=False,
        head_backlash=True,
    )
    try:
        snap0 = rt.open()
        assert backend.mode == TwinMode.DEPLOY_REMOTE
        assert snap0.dm_online_count == 20
        assert snap0.servo_online_count == 3

        # 0. IDLE must NOT collapse the robot onto the floor, and RL must require static pose first!
        import pytest
        import time

        t_sim = time.monotonic()
        for _ in range(40):
            t_sim += cfg.low_level_dt
            snap_idle = rt.step_control_once(substeps=1, now=t_sim)
        assert snap_idle.base_pos_w is not None and snap_idle.base_pos_w[2] > 0.20

        with pytest.raises(RuntimeError, match="双足静态"):
            rt.enter_rl_policy()

        # 1. Enter powered biped static pose first, then switch into RL policy & walk forward!
        rt.enter_stand_up(pose_name="biped", duration_s=0.5)
        for _ in range(20):
            t_sim += cfg.low_level_dt
            snap_st = rt.step_control_once(substeps=1, now=t_sim)
        assert snap_st.base_pos_w is not None and snap_st.base_pos_w[2] > 0.18

        # Record full-rate data
        rt.blackbox.start(target="twin", mode="biped-only", servo_mode="hold_zero", tag="e2e")

        # Enter RL policy from powered static pose & run 100 policy steps (2.0 s @ 50 Hz) with vx=+0.25
        res_rl = rt.enter_rl_policy()
        assert res_rl["start_posture"] == "biped"
        rt.set_manual_cmd_vel(0.25, 0.0, 0.0)
        for _ in range(100):
            rt.step_policy_once()
            for _sub in range(4):
                t_sim += cfg.low_level_dt
                snap = rt.step_control_once(substeps=1, now=t_sim)
            assert np.isfinite(snap.q_policy).all()
            assert rt.fsm.state.value == "RL_POLICY", rt.fsm.reason

        # Verify robot stayed upright AND actually walked forward (> 0.08 m)
        assert snap.base_pos_w is not None and snap.base_pos_w[2] > 0.16
        assert snap.base_pos_w[0] > 0.08, f"Robot did not move forward: base_pos_w={snap.base_pos_w}"
        tel = rt.telemetry_dict()
        assert tel["safety_policy"]["latched"] is False
        assert tel["imu"]["tilt_deg"] < 20.0

        # Stop, exercise the UI's timed reverse command, then check automatic stop.
        rt.set_manual_cmd_vel(0, 0, 0)
        hz = round(1 / cfg.low_level_dt)
        stride = round(cfg.policy_dt * hz)
        for i in range(3 * hz):
            if i == hz:
                x0 = snap.base_pos_w[0]
                rt.walk_briefly(reverse=True)
                t_sim = rt._walk_until - 1.0
            if i % stride == 0:
                rt.step_policy_once()
            t_sim += cfg.low_level_dt
            snap = rt.step_control_once(now=t_sim)
            assert rt.fsm.state.value == "RL_POLICY", rt.fsm.reason
            assert not rt.safety_policy.monitor.latched
        assert snap.base_pos_w[0] < x0 - 0.08
        assert not rt._active_cmd_vel.any()

        # 2. Verify crawl static pose -> crawl RL policy transition
        rt.enter_stand_up(pose_name="crawl_clamped", duration_s=0.5)
        res_crawl = rt.enter_rl_policy()
        assert res_crawl["start_posture"] == "quad"
        assert rt.gated.active_mode == "crawl"

        # Trigger E-STOP and verify auto-flush + latency
        lat_ms = rt.emergency_stop("L0 测试急停")
        assert lat_ms < 500.0
        assert rt.fsm.state.value == "E_STOP"
        rt.blackbox.stop_and_flush()  # explicit wait outside the safety callback
        assert rt.blackbox.last_saved_path is not None
        assert rt.blackbox.last_saved_path.is_file()

        summary = summarize_recording(rt.blackbox.last_saved_path)
        assert summary["estop_frames"] >= 1
        assert summary["num_frames"] >= 400
        assert summary["max_tilt_deg"] < 25.0
        mirror = {"q_policy": snap.q_policy.tolist(), "quat_wxyz": snap.imu.quat_wxyz.tolist()}
        with pytest.raises(RuntimeError, match="占用"):
            backend.deploy_remote_mirror_push(mirror)
        backend.estop_active = True
        with pytest.raises(RuntimeError, match="急停"):
            backend.deploy_remote_reset()
        assert backend.estop_active
        backend.estop_active = False
        rt.stop()
        with pytest.raises(ValueError):
            backend.deploy_remote_mirror_push(dict(mirror, quat_wxyz=[0]*4))
        assert backend.deploy_remote_mirror_push(mirror)["ok"]
    finally:
        rt.stop()
        bridge.stop()


def test_biped_hold_zero_walk_forward_and_backward():
    cfg = load_deploy_config()
    rt = DeployRuntime(cfg, target="sim", deploy_mode="biped-only", servo_mode="hold_zero",
                       enable_gamepad=False, install_process_hooks=False)
    try:
        rt.open()
        rt.enter_stand_up()
        rt.step_control_once()
        rt.enter_rl_policy()
        start = rt.fsm.state_entered_at
        hz = round(1 / cfg.low_level_dt)
        stride = round(cfg.policy_dt * hz)
        tick = 0
        for vx, seconds in ((0, 1), (-0.2, 2), (0, 1), (0.2, 2), (0, 1)):
            x0 = rt.latest_snapshot.base_pos_w[0]
            rt.set_manual_cmd_vel(vx, 0, 0)
            for _ in range(seconds * hz):
                if tick and tick % stride == 0:
                    rt.step_policy_once()
                tick += 1
                snap = rt.step_control_once(now=start + tick / hz)
                assert rt.fsm.state.value == "RL_POLICY", rt.fsm.reason
                assert not rt.safety_policy.monitor.latched
                assert rt.transport._rig.servo_mode == "hold_zero"
                assert not any(s.torque_enabled for s in snap.servos.values())
                assert snap.base_pos_w[2] > 0.16
            if vx:
                assert (snap.base_pos_w[0] - x0) * np.sign(vx) > 0.2
    finally:
        rt.stop()


def test_real_limits_twin_rejects_passive_tail_limit(tmp_path):
    import pytest
    import yaml
    from runtime._paths import REPO_ROOT
    from preflight.rehearsal import run_rehearsal
    from web.workbench import RealDeployWorkbench

    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    twin_cfg = yaml.safe_load((REPO_ROOT / "digital_twin/configs/twin_config.yaml").read_text())
    backend = MjlabDigitalTwinBackend(twin_cfg)
    backend.set_mode(TwinMode.IN_AIR)
    bridge = TwinPaceBridgeServer(backend, port=0, write_discovery=False)
    try:
        port = bridge.start()
        wb = RealDeployWorkbench(cfg, enable_gamepad=False, install_process_hooks=False, run_initial_l0=False)
        try:
            wb.connect_runtime(target="twin-limits", twin_port=port, start_loops=False)
            tel = wb.get_state()["telemetry"]
            assert tel["real_limits"] and not tel["is_real_hardware"]
            assert tel["servo_mode"] == "hold_zero" and tel["deploy_mode"] == "biped-only"
            with pytest.raises(RuntimeError, match="锁定"):
                wb.runtime_action({"action": "set_options", "servo_mode": "full"})
        finally:
            wb.close()
        result = run_rehearsal(cfg, twin_port=port)
        print(result)
        # BUG-097: preserve the real soft limits while the passive tail is unresolved.
        assert not result["passed"] and result["scale"] == 1.0, result
        assert result["phase"] == "原地平衡" and not result["walks"]
        assert "tail_pitch" in result["reason"] and "软限位" in result["reason"]
        assert result["seconds"] < 6
    finally:
        bridge.stop()
