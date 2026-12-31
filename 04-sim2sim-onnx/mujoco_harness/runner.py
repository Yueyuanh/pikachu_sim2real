"""Standalone runner for 04-sim2sim-onnx (strictly 4 PACE V2 models via continuous gating)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Literal
import time

import numpy as np

from policy_core.bundle import DEFAULT_BUNDLE_DIR, load_bundle
from policy_core.gamepad import DEFAULT_GAMEPAD_CONFIG_PATH, GamepadCommandBackend
from policy_core.gating import GateConfig, GatedController
from policy_core.safety import SafetyPolicy

from .sim_env import StandaloneMuJoCoEnv


@dataclass(frozen=True)
class StandaloneRunConfig:
    bundle: str = str(DEFAULT_BUNDLE_DIR)
    start_posture: Literal["biped", "quad"] = "biped"
    viewer: Literal["viser", "native", "none"] = "viser"
    host: str = "0.0.0.0"
    port: int = 8080
    max_steps: int | None = None
    script: str | None = None
    slew_rate: float | None = None
    endpoint_mix: float | None = None
    endpoint_sharpness: int | None = None
    up_playback_speed: float | None = None
    slew_profile: str = "linear"
    zero_twist_in_interior: bool | None = None
    settle_steps: int = 0
    head_backlash: bool = True
    head_backlash_deg: float = 1.0
    head_yaw_lock: bool = False
    sim_dt: float | None = None
    ground_friction: float | None = None
    contact_profile: str | None = None
    ground_solref: tuple[float, float] | None = None
    ground_solimp: tuple[float, ...] | None = None
    transitions_yaml: str | None = None
    safety_yaml: str | None = None


def build_standalone_runtime(cfg: StandaloneRunConfig):
    bundle = load_bundle(cfg.bundle)
    env = StandaloneMuJoCoEnv(
        bundle,
        start_posture=cfg.start_posture,
        head_backlash=cfg.head_backlash,
        head_backlash_deg=cfg.head_backlash_deg,
        sim_dt=cfg.sim_dt,
        ground_friction=cfg.ground_friction,
        contact_profile=cfg.contact_profile,
        ground_solref=cfg.ground_solref,
        ground_solimp=cfg.ground_solimp,
    )
    info = env.verify_physics()
    contact_info = env.active_ground_contact_summary()
    backlash_status = (
        f"ON ({cfg.head_backlash_deg:.1f}°)" if cfg.head_backlash else "OFF"
    )
    yaw_lock_status = "ON (0°)" if cfg.head_yaw_lock else "OFF"
    ref_s = f"({contact_info['target_solref'][0]:.4g}, {contact_info['target_solref'][1]:.3g})"
    imp_s = "(" + ", ".join(f"{v:.4g}" for v in contact_info["target_solimp"]) + ")"
    verified_s = (
        f"verified({contact_info['n_contacts']}con, pen={contact_info['max_penetration_mm']:.2f}mm)"
        if contact_info["matches_target"] is True
        else ("MISMATCH" if contact_info["matches_target"] is False else "no-contact-yet")
    )
    print(
        f"[04-sim2sim-onnx] Loaded {bundle.bundle_id} | {bundle.display_label} | {info['pace_version']} | "
        f"mass={info['total_mass_kg']:.5f} kg | dm_motors={info['verified_dm_motors']} | "
        f"dt={env.sim_dt * 1000:.2g}ms (decim={env.decimation}) | "
        f"head_backlash={backlash_status} | head_yaw_lock={yaw_lock_status}"
    )
    prio_s = (
        f"prio={contact_info['ground_priority']}>{contact_info['max_robot_priority']}"
        if contact_info["priority_ok"]
        else f"PRIO_WARN(ground={contact_info['ground_priority']},robot={contact_info['max_robot_priority']},npair={contact_info['npair']})"
    )
    print(
        f"[04-sim2sim-onnx] Ground contact [{contact_info['profile']}]: "
        f"mu={env.ground_friction:.2f} | solref={ref_s} | solimp={imp_s} | {prio_s} | {verified_s}"
    )
    if contact_info["timestep_warning"]:
        print(
            f"[04-sim2sim-onnx] WARNING: solref timeconst ({contact_info['target_solref'][0]*1000:.2f} ms) "
            f"< 2 * sim_dt ({2 * env.sim_dt * 1000:.2f} ms); consider passing --sim-dt 0.0025 or 0.001"
        )
    transitions_yaml = (
        Path(cfg.transitions_yaml) if cfg.transitions_yaml else bundle.default_transitions_yaml
    )
    safety_yaml = Path(cfg.safety_yaml) if cfg.safety_yaml else bundle.default_safety_yaml
    gated = GatedController(
        bundle,
        GateConfig(
            up_playback_speed=1.0 if cfg.up_playback_speed is None else cfg.up_playback_speed,
            slew_rate=0.25 if cfg.slew_rate is None else cfg.slew_rate,
            endpoint_mix=0.10 if cfg.endpoint_mix is None else cfg.endpoint_mix,
            endpoint_sharpness=2 if cfg.endpoint_sharpness is None else cfg.endpoint_sharpness,
            zero_twist_in_interior=(
                True if cfg.zero_twist_in_interior is None else cfg.zero_twist_in_interior
            ),
            settle_steps=cfg.settle_steps,
            slew_profile=cfg.slew_profile,
            match_reference_duration=True,
            interior_eps=1e-6,
            handoff_blend_steps=15,
        ),
        start_posture=cfg.start_posture,
        transitions_yaml=transitions_yaml,
    )
    # Explicit CLI flags override YAML defaults.
    if cfg.up_playback_speed is not None:
        gated.config.up_playback_speed = cfg.up_playback_speed
    if cfg.slew_rate is not None:
        gated.config.slew_rate = cfg.slew_rate
        gated._slew.slew_rate = cfg.slew_rate
    if cfg.endpoint_mix is not None:
        gated.config.endpoint_mix = cfg.endpoint_mix
    if cfg.endpoint_sharpness is not None:
        gated.config.endpoint_sharpness = cfg.endpoint_sharpness
    if cfg.zero_twist_in_interior is not None:
        gated.config.zero_twist_in_interior = cfg.zero_twist_in_interior

    print(f"[04-sim2sim-onnx] strictly 4 {bundle.short_version.upper()} gated models (continuous gating)")
    for name, cm in bundle.controllers.items():
        print(f"  {name:16s} [{cm.version_label()}] obs={cm.obs_dim:4d} (H={cm.history_length}) act={cm.action_dim:3d} onnx={cm.onnx_path}")

    safety = SafetyPolicy(
        gated,
        joint_names=bundle.joint_names,
        effort_limits=env.effort_limits,
        dt=bundle.step_dt,
        safety_yaml=safety_yaml,
        head_yaw_lock=cfg.head_yaw_lock,
    )
    return env, safety


def _parse_script(script: str | None) -> list[tuple[int, str]]:
    if not script:
        return []
    events = []
    for item in script.split(","):
        item = item.strip()
        if not item:
            continue
        step_s, _, posture = item.partition(":")
        if posture not in ("biped", "quad"):
            raise ValueError(f"Unknown posture {posture!r}")
        events.append((int(step_s), posture))
    events.sort()
    return events


def run_headless(env: StandaloneMuJoCoEnv, safety: SafetyPolicy, cfg: StandaloneRunConfig) -> int:
    if cfg.max_steps is None:
        raise ValueError("--viewer none requires --max-steps")
    events = _parse_script(cfg.script)
    event_idx = 0
    log_every = max(cfg.max_steps // 20, 1)
    cmd = np.zeros(3, dtype=np.float32)
    state = env.get_state()
    for step in range(cfg.max_steps):
        while event_idx < len(events) and events[event_idx][0] == step:
            tgt = events[event_idx][1]
            safety.policy.request_posture(tgt)
            print(f"[script] step {step}: request {tgt}")
            event_idx += 1
        target, kp_s, kd_s, _zt = safety.step(state, cmd)
        state = env.step(target, kp_scale=kp_s, kd_scale=kd_s)
        if step % log_every == 0 or step == cfg.max_steps - 1:
            print(
                f"[step {step:5d}] base_z={state.root_pos_w[2]:.3f} "
                f"{safety.status_line()} safety={safety.monitor.reason or 'monitoring'}"
            )
    print(f"[04-sim2sim-onnx] done: {safety.status_line()}")
    return 0


def run_native(env: StandaloneMuJoCoEnv, safety: SafetyPolicy, cfg: StandaloneRunConfig) -> int:
    import mujoco.viewer

    cmd = np.zeros(3, dtype=np.float32)
    gamepad_backend = GamepadCommandBackend(config_path=DEFAULT_GAMEPAD_CONFIG_PATH)
    state = env.get_state()
    try:
        with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
            while viewer.is_running() and (cfg.max_steps is None or env.step_index < cfg.max_steps):
                t0 = time.monotonic()
                mode = safety.policy.active_mode
                blocked = (
                    safety.monitor.latched
                    or mode.startswith("transition_")
                    or safety.policy._pending_request is not None
                )
                limits = env.bundle.twist_ranges["crawl" if mode == "crawl" else "biped"]
                gp = gamepad_backend.poll_command(
                    enabled=True,
                    blocked=blocked,
                    limits=limits,
                    dt=env.step_dt,
                    now=t0,
                )
                if gp.action == "stop":
                    cmd[:] = 0.0
                    safety.request_manual_stop()
                elif gp.action == "reset":
                    cmd[:] = 0.0
                    gamepad_backend.reset()
                    state = env.reset()
                    safety.restart()
                    continue
                elif gp.action == "posture" and not blocked:
                    tgt = "biped" if mode == "crawl" else "quad"
                    cmd[:] = 0.0
                    gamepad_backend.reset()
                    safety.policy.request_posture(tgt)
                if gp.velocity_cmd is not None:
                    cmd[:] = np.asarray(gp.velocity_cmd, dtype=np.float32)
                target, kp_s, kd_s, zero_tw = safety.step(state, cmd)
                if zero_tw:
                    cmd[:] = 0.0
                state = env.step(target, kp_scale=kp_s, kd_scale=kd_s)
                viewer.sync()
                remain = env.step_dt - (time.monotonic() - t0)
                if remain > 0:
                    time.sleep(remain)
    finally:
        gamepad_backend.close()
    return 0


def run(cfg: StandaloneRunConfig) -> int:
    env, safety = build_standalone_runtime(cfg)
    if cfg.viewer == "none":
        return run_headless(env, safety, cfg)
    if cfg.viewer == "native":
        return run_native(env, safety, cfg)
    from .viser_viewer import StandaloneViserViewer

    viewer = StandaloneViserViewer(env, safety, host=cfg.host, port=cfg.port, run_cfg=cfg)
    viewer.run(num_steps=cfg.max_steps)
    return 0
