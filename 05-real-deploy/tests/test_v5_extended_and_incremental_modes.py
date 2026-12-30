"""Comprehensive offline + L0 MuJoCo tests for V5 extended models, incremental deploy modes,
B-button power toggle, D-pad motion config/triggers, and Web UI APIs.
"""

from __future__ import annotations

import http.client
import json
from pathlib import Path
import sys

import numpy as np
import pytest

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from policy_core.bundle import load_bundle, resolve_bundle_dir
from policy_core.gamepad import DriveMapping, GamepadCommandBackend, GamepadSnapshot
from runtime.config import (
    INCREMENTAL_DEPLOY_MODES,
    get_deploy_mode_capabilities,
    load_deploy_config,
    load_gamepad_motion_bindings,
)
from runtime.control_loop import DeployRuntime
from web.server import RealDeployWebServer
from web.workbench import RealDeployWorkbench


class FakePad:
    def __init__(self) -> None:
        self.axes = [0.0] * 8
        self.buttons = [False] * 16

    def poll(self) -> GamepadSnapshot:
        return GamepadSnapshot(
            connected=True,
            name="FakeGameSir",
            path="/dev/input/js0",
            axes=tuple(self.axes),
            buttons=tuple(self.buttons),
        )

    def close(self) -> None:
        pass

    def refresh(self) -> None:
        pass


def _enter_rl_sim(rt: DeployRuntime, posture: str = "biped") -> float:
    rt.open()
    rt.enter_stand_up(pose_name=posture, duration_s=0.4)
    t = rt.fsm.state_entered_at
    for _ in range(100):
        t += 0.005
        rt.step_control_once(now=t)
    rt.enter_rl_policy(posture=posture)
    return rt.fsm.state_entered_at


def _step_rl(rt: DeployRuntime, t: float, policy_steps: int) -> float:
    for _ in range(policy_steps):
        rt.step_policy_once()
        for _ in range(4):
            t += 0.005
            rt.step_control_once(now=t)
    return t


def test_v5_bundle_loads_all_9_models_and_v3_remains_compatible():
    v5 = load_bundle(resolve_bundle_dir(version="v5"))
    assert v5.has_extended_models is True
    assert set(v5.controllers.keys()) == {"biped", "crawl", "transition_down", "transition_up"}
    assert set(v5.extended_controllers.keys()) == {
        "motion_biped",
        "motion_crawl",
        "getup_getdown",
        "getup",
        "recovery",
    }
    for name, meta in v5.extended_controllers.items():
        assert meta.onnx_path.is_file(), f"Missing extended ONNX: {name} -> {meta.onnx_path}"
    assert "prone" in v5.init_states
    assert v5.init_joint_pos_vec("prone").shape == (23,)

    # Backward compatibility with V3 (no extended models)
    v3 = load_bundle(resolve_bundle_dir(version="v3"))
    assert v3.has_extended_models is False
    assert v3.extended_controllers == {}


def test_incremental_deploy_modes_are_strictly_cumulative_and_enforced(tmp_path):
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path

    # Verify exact 7 incremental levels in order
    expected_keys = [
        "crawl-only",
        "biped-crawl",
        "allow-transition",
        "allow-power",
        "allow-motions",
        "allow-recovery",
        "full",
    ]
    assert [m.key for m in INCREMENTAL_DEPLOY_MODES] == expected_keys

    # Check cumulative progression of capabilities
    caps_list = [get_deploy_mode_capabilities(k) for k in expected_keys]
    assert caps_list[0].allow_crawl and not caps_list[0].allow_biped
    assert caps_list[1].allow_biped and not caps_list[1].allow_down and not caps_list[1].allow_up
    assert caps_list[2].allow_down and caps_list[2].allow_up and not caps_list[2].allow_power
    assert caps_list[3].allow_power and not caps_list[3].allow_motion_crawl and not caps_list[3].allow_motion_biped
    assert caps_list[4].allow_motion_crawl and caps_list[4].allow_motion_biped and not caps_list[4].allow_recovery
    assert caps_list[5].allow_recovery
    assert caps_list[6].allow_recovery and caps_list[6].allow_motion_biped and caps_list[6].allow_power

    # Enforce runtime gating at each incremental stage
    rt = DeployRuntime(cfg, target="sim", deploy_mode="crawl-only", servo_mode="hold_zero",
                       enable_gamepad=False, install_process_hooks=False)
    try:
        # Stage 1: crawl-only -> biped RL rejected, crawl RL allowed
        rt.open()
        rt.enter_stand_up(pose_name="biped", duration_s=0.3)
        with pytest.raises(RuntimeError, match="双足"):
            rt.enter_rl_policy(posture="biped")
        rt.emergency_stop("reset mode")
        rt.clear_estop()

        # Stage 2: biped-crawl -> biped RL allowed, transition rejected
        rt.set_deploy_mode("biped-crawl")
        _enter_rl_sim(rt, "biped")
        with pytest.raises(RuntimeError, match="姿态转换"):
            rt.request_posture_switch("quad")
        with pytest.raises(RuntimeError, match="开关机"):
            rt.toggle_power()
        rt.emergency_stop("reset mode")
        rt.clear_estop()

        # Stage 3: allow-transition -> transition allowed, power rejected
        rt.set_deploy_mode("allow-transition")
        _enter_rl_sim(rt, "biped")
        with pytest.raises(RuntimeError, match="开关机"):
            rt.toggle_power()
        with pytest.raises(RuntimeError, match="表演动作"):
            rt.trigger_motion("biped:06")
        rt.emergency_stop("reset mode")
        rt.clear_estop()

        # Stage 4: allow-power -> power allowed, motions rejected
        rt.set_deploy_mode("allow-power")
        _enter_rl_sim(rt, "crawl")
        with pytest.raises(RuntimeError, match="表演动作"):
            rt.trigger_motion("crawl:02")
        with pytest.raises(RuntimeError, match="倒地恢复"):
            rt.trigger_recovery()
        rt.emergency_stop("reset mode")
        rt.clear_estop()

        # Stage 5: allow-motions -> motions allowed, recovery rejected
        rt.set_deploy_mode("allow-motions")
        _enter_rl_sim(rt, "biped")
        res = rt.trigger_motion("biped:06")
        assert res["code"] == "biped:06"
        with pytest.raises(RuntimeError, match="姿态隔离"):
            rt.trigger_motion("crawl:01")
        with pytest.raises(RuntimeError, match="倒地恢复"):
            rt.trigger_recovery()
        rt.emergency_stop("reset mode")
        rt.clear_estop()

        # Stage 6: allow-recovery -> recovery allowed
        rt.set_deploy_mode("allow-recovery")
        _enter_rl_sim(rt, "crawl")
        res_r = rt.trigger_recovery()
        assert res_r["phase"] == "recovery"
    finally:
        rt.stop()


def test_prone_hold_getup_shadow_eval_and_b_button_power_rules_l0_sim(tmp_path):
    """L0 MuJoCo end-to-end:
    1. STAND_UP(prone) -> getup shadow eval succeeds cleanly.
    2. Pressing B while in STAND_UP(prone) starts getup RL -> auto enters CRAWL.
    3. Pressing B while in CRAWL runs getdown -> SHUTDOWN (Kp=0).
    4. Pressing B while in SHUTDOWN runs getup -> returns to CRAWL.
    5. Pressing B while in BIPED is strictly rejected (shutdown only allowed in crawl!).
    """
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    rt = DeployRuntime(cfg, target="sim", deploy_mode="allow-power", servo_mode="hold_zero",
                       enable_gamepad=False, install_process_hooks=False)
    pad = FakePad()
    rt.gamepad_backend = GamepadCommandBackend(mapping=DriveMapping(fraction=1.0), reader=pad)
    try:
        # 1) Prone static hold + getup shadow evaluation
        rt.open()
        info = rt.enter_stand_up(pose_name="prone", duration_s=0.4)
        assert info["pose_name"] == "prone"
        t = rt.fsm.state_entered_at
        for _ in range(100):
            t += 0.005
            rt.step_control_once(now=t)
        assert rt.fsm.state.value == "STAND_UP" and rt.fsm.pose_name == "prone" and rt.fsm.stand_progress >= 1.0

        sh = rt.run_shadow_inference_eval(posture="getup", duration_s=0.3)
        assert sh["posture"] == "getup"
        assert sh["valid_frames"] == 15
        assert sh["safety_trips"] == 0
        assert sh["all_finite"] is True

        # 2) Press B (buttons[1]) from STAND_UP(prone) -> enters RL directly in getup -> auto enters CRAWL!
        pad.buttons[1] = True
        t += 0.005
        rt.step_control_once(now=t)
        pad.buttons[1] = False
        assert rt.fsm.state.value == "RL_POLICY"
        assert rt.gated.active_mode == "getup"

        # Finish getup (225 steps + blend) -> automatically enters steady crawl!
        t = _step_rl(rt, t, 250)
        assert rt.gated.active_mode == "crawl"
        assert rt._policy_kp_scale == 1.0
        assert rt.fsm.state.value == "RL_POLICY"
        assert not rt.safety_policy.monitor.latched

        # 3) Press B in steady CRAWL -> starts power:getdown -> SHUTDOWN (Kp=0 damping)
        pad.buttons[1] = True
        t += 0.005
        rt.step_control_once(now=t)
        pad.buttons[1] = False
        assert rt.gated.active_mode == "getdown"
        t = _step_rl(rt, t, 435)
        assert rt.gated.active_mode == "shutdown"
        assert rt.gated.is_shutdown_damped is True
        assert rt._policy_kp_scale == 0.0
        assert rt.fsm.state.value == "RL_POLICY"
        assert not rt.safety_policy.monitor.latched

        # 4) Press B in SHUTDOWN -> starts power:getup -> returns to CRAWL!
        t = _step_rl(rt, t, 15)
        pad.buttons[1] = True
        t += 0.005
        rt.step_control_once(now=t)
        pad.buttons[1] = False
        assert rt.gated.active_mode == "getup"
        t = _step_rl(rt, t, 250)
        assert rt.gated.active_mode == "crawl"
        assert not rt.safety_policy.monitor.latched

        # 5) Switch to BIPED -> pressing B MUST be rejected (shutdown only in crawl!)
        rt.emergency_stop("switch to biped check")
        rt.clear_estop()
        t = _enter_rl_sim(rt, "biped")
        t = _step_rl(rt, t, 15)
        assert rt.gated.active_mode == "biped"
        with pytest.raises(RuntimeError, match="四足"):
            rt.toggle_power(source="test")
        pad.buttons[1] = True
        t += 0.005
        rt.step_control_once(now=t)
        pad.buttons[1] = False
        assert rt.gated.active_mode == "biped"
        assert "四足" in rt._last_error
    finally:
        rt.stop()


def test_gamepad_dpad_motions_and_joystick_preemption_in_biped_and_crawl(tmp_path):
    """Verify D-pad (axes 6/7, NOT joysticks 0..3) triggers posture-specific motions and sticks preempt."""
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    bindings = load_gamepad_motion_bindings()
    assert bindings.dpad_x_axis == 6 and bindings.dpad_y_axis == 7
    assert bindings.skill_for("biped", "up") == "biped:06"
    assert bindings.skill_for("crawl", "up") == "crawl:02"

    rt = DeployRuntime(cfg, target="sim", deploy_mode="allow-motions", servo_mode="hold_zero",
                       enable_gamepad=False, install_process_hooks=False)
    pad = FakePad()
    rt.gamepad_backend = GamepadCommandBackend(mapping=DriveMapping(fraction=1.0), reader=pad)
    try:
        # 1) Biped: D-pad UP triggers biped:06 (stand_wave), analog stick does NOT trigger D-pad
        t = _enter_rl_sim(rt, "biped")
        t = _step_rl(rt, t, 20)
        # Moving left joystick alone must NOT trigger motion
        pad.axes[1] = -0.3
        t = _step_rl(rt, t, 5)
        assert rt.gated.active_mode == "biped"
        pad.axes[1] = 0.0
        t = _step_rl(rt, t, 10)

        # Press D-pad UP (axes[7] = -1.0) -> triggers biped:06
        pad.axes[7] = -1.0
        t += 0.005
        rt.step_control_once(now=t)
        pad.axes[7] = 0.0
        assert rt.gated.active_mode == "motion_biped"
        assert rt.gated.status_dict()["active_skill_code"] == "biped:06"

        # Step 40 policy ticks (0.8s) -> robot stays standing & stable
        t = _step_rl(rt, t, 40)
        assert rt.fsm.state.value == "RL_POLICY"
        assert not rt.safety_policy.monitor.latched
        assert rt.latest_snapshot.base_pos_w[2] > 0.18

        # Push joystick forward -> immediately preempts motion back to biped locomotion!
        pad.axes[1] = -0.8
        t = _step_rl(rt, t, 5)
        assert rt.gated.active_mode == "biped"
        pad.axes[1] = 0.0

        # 2) Crawl: D-pad UP triggers crawl:02 (crawl_rhythm)
        rt.emergency_stop("switch to crawl")
        rt.clear_estop()
        t = _enter_rl_sim(rt, "crawl")
        t = _step_rl(rt, t, 20)
        pad.axes[7] = -1.0
        t += 0.005
        rt.step_control_once(now=t)
        pad.axes[7] = 0.0
        assert rt.gated.active_mode == "motion_crawl"
        assert rt.gated.status_dict()["active_skill_code"] == "crawl:02"
        t = _step_rl(rt, t, 40)
        assert rt.fsm.state.value == "RL_POLICY"
        assert not rt.safety_policy.monitor.latched
    finally:
        rt.stop()


def test_web_workbench_extended_apis_and_incremental_mode_ui_state(tmp_path):
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    wb = RealDeployWorkbench(cfg, enable_gamepad=False, install_process_hooks=False, run_initial_l0=False)
    srv = RealDeployWebServer(wb, port=0)
    port = srv.start()

    def _http(method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=15.0)
        try:
            raw = json.dumps(body).encode("utf-8") if body is not None else None
            headers = {"Content-Type": "application/json"} if raw is not None else {}
            conn.request(method, path, body=raw, headers=headers)
            resp = conn.getresponse()
            return resp.status, json.loads(resp.read().decode("utf-8"))
        finally:
            conn.close()

    try:
        code, st = _http("GET", "/api/state")
        assert code == 200
        assert len(st["deploy_modes"]) == 7
        assert len(st["skills_catalog"]["biped"]) == 6
        assert len(st["skills_catalog"]["crawl"]) == 6
        assert st["gamepad_motion_bindings"]["biped"]["up"] == "biped:06"

        code, res = _http("POST", "/api/connect", {"target": "sim", "deploy_mode": "full", "servo_mode": "hold_zero"})
        assert code == 200 and res["ok"]

        # Enter biped RL via stand_up + rl_policy
        rt = wb.runtime
        assert rt is not None
        rt.stop()
        # Connect without loops for deterministic stepping
        wb.runtime = None
        wb.connect_runtime(target="sim", deploy_mode="full", servo_mode="hold_zero", start_loops=False)
        _enter_rl_sim(wb.runtime, "biped")

        # Click motion via Web API
        code, mres = _http("POST", "/api/runtime/action", {"action": "trigger_motion", "skill": "biped:02"})
        assert code == 200 and mres["motion"]["code"] == "biped:02"

        # Stop motion via Web API
        code, sres = _http("POST", "/api/runtime/action", {"action": "stop_motion"})
        assert code == 200 and sres["stopped"] is True

        # Trigger power toggle from biped -> rejected (only allowed in crawl!)
        code, pres = _http("POST", "/api/runtime/action", {"action": "power_toggle"})
        assert code == 400 and "四足" in pres["error"]

        # Prone static -> getup shadow eval -> getup RL takeover via Web API
        wb.runtime.emergency_stop("switch to prone")
        wb.runtime.clear_estop()
        code, st_p = _http("POST", "/api/runtime/action", {"action": "stand_up", "pose_name": "prone", "duration_s": 0.3})
        assert code == 200 and st_p["pose_name"] == "prone"
        t = wb.runtime.fsm.state_entered_at
        for _ in range(80):
            t += 0.005
            wb.runtime.step_control_once(now=t)
        code, sh_g = _http("POST", "/api/runtime/action", {"action": "shadow_eval", "posture": "getup", "duration_s": 0.3})
        assert code == 200 and sh_g["shadow_eval"]["posture"] == "getup" and sh_g["shadow_eval"]["safety_trips"] == 0
        code, rl_g = _http("POST", "/api/runtime/action", {"action": "rl_policy", "posture": "getup"})
        assert code == 200 and rl_g["start_posture"] == "getup"
        assert wb.runtime.gated.active_mode == "getup"
    finally:
        srv.stop()
