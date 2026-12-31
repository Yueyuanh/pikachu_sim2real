#!/usr/bin/env python3
"""Validate and bridge V6 long-run YAML configs into mjlab (with contact compliance DR).

Usage:
    # 1) Pure schema + physics safety validation (no GPU needed)
    python training/build_v6_env.py --config training/v6_longrun_biped.yaml --dry-run

    # 2) Build & verify mjlab EventTermCfg binding (requires mjlab_pikachu + local-v51 snapshot)
    python training/build_v6_env.py --config training/v6_longrun_biped.yaml --verify-mjlab
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
from typing import Any

import yaml

REPO_ROOT = next(
    (p for p in Path(__file__).resolve().parents if (p / "04-sim2sim-onnx").is_dir()),
    Path(__file__).resolve().parents[1],
)


def load_v6_yaml(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML mapping in {path}")
    return data


def validate_v6_config(cfg: dict[str, Any]) -> list[str]:
    """Static physics, contract, and DR safety checks before spending GPU hours."""
    warnings: list[str] = []
    mode = cfg.get("mode")
    if mode not in ("biped", "crawl"):
        raise ValueError(f"Unsupported mode: {mode!r}")

    sim = cfg["sim"]
    dt = float(sim["physics_dt_s"])
    decim = int(sim["decimation"])
    step_dt = float(sim["step_dt_s"])
    if not math.isclose(dt * decim, step_dt, rel_tol=1e-4, abs_tol=1e-6):
        raise ValueError(f"physics_dt_s ({dt}) * decimation ({decim}) != step_dt_s ({step_dt})")

    freq = int(cfg["contract"]["control_freq_hz"])
    if not math.isclose(1.0 / step_dt, freq, rel_tol=1e-4):
        raise ValueError(f"1 / step_dt_s ({1.0/step_dt}) != control_freq_hz ({freq})")

    # Verify Actor observation dimensions (single_frame_dim * history_length) strictly preserve contract.
    actor_obs = cfg["observations"]["actor"]
    actor_terms = actor_obs["terms"]
    single_dim = sum(int(v["dim"]) for v in actor_terms.values())
    hist_len = int(actor_obs.get("history_length", 1))
    contract_hist = int(cfg["contract"].get("actor_history_length", 1))
    if hist_len != contract_hist:
        raise ValueError(f"Actor history_length mismatch: obs={hist_len} != contract={contract_hist}")
    obs_dim = single_dim * hist_len
    expected_dim = int(cfg["contract"]["actor_obs_dim"])
    if obs_dim != expected_dim:
        raise ValueError(
            f"Actor obs dim mismatch: {single_dim} * {hist_len} = {obs_dim} != contract={expected_dim}"
        )
    forbidden = set(cfg["contract"].get("forbidden_actor_terms", ()))
    leaked = forbidden & set(actor_terms.keys())
    if leaked:
        raise ValueError(f"Privileged terms leaked into Actor: {sorted(leaked)}")

    # Verify every contact compliance profile satisfies solver stability (tau >= 2 * dt).
    dr_cfg = cfg["domain_randomization"]
    contact_key = "foot_contact_compliance" if "foot_contact_compliance" in dr_cfg else "contact_compliance"
    cc = dr_cfg[contact_key]
    profile_groups = []
    for k, v in cc.items():
        if k.endswith("profiles") and isinstance(v, list):
            profile_groups.append((k, v))
    if not profile_groups:
        raise ValueError(f"No contact profile list found in domain_randomization.{contact_key}")

    for group_name, entries in profile_groups:
        w_sum = 0.0
        for row in entries:
            w = float(row["weight"])
            if w <= 0.0:
                raise ValueError(f"{group_name}/{row['name']}: weight must be > 0")
            w_sum += w
            ref = row["solref"]
            imp = row["solimp"]
            if len(ref) != 2 or len(imp) != 5:
                raise ValueError(f"{group_name}/{row['name']}: expected len(solref)=2, len(solimp)=5")
            tau, zeta = float(ref[0]), float(ref[1])
            d0, dw = float(imp[0]), float(imp[1])
            if tau > 0.0 and tau < 2.0 * dt - 1e-9:
                raise ValueError(
                    f"{group_name}/{row['name']}: solref timeconst ({tau*1000:.2f}ms) < 2*dt ({2*dt*1000:.2f}ms)"
                )
            if zeta < 0.6:
                warnings.append(f"{group_name}/{row['name']}: low dampratio {zeta} may bounce on touchdown")
            if d0 > dw + 1e-9 or d0 < 0.45:
                warnings.append(f"{group_name}/{row['name']}: unusual solimp d0={d0}, dw={dw}")
        if not math.isclose(w_sum, 1.0, abs_tol=1e-3):
            raise ValueError(f"{group_name}: weights sum to {w_sum:.4f}, expected 1.0")

    # Verify curriculum stage coverage matches ppo.max_iterations.
    total_updates = int(cfg["ppo"]["max_iterations"])
    stages = cfg["curriculum"]["stages"]
    if stages[0]["updates"][0] != 0 or stages[-1]["updates"][1] != total_updates:
        raise ValueError(
            f"Curriculum updates [{stages[0]['updates'][0]}..{stages[-1]['updates'][1]}] "
            f"do not span [0..{total_updates}]"
        )
    for prev, nxt in zip(stages, stages[1:]):
        if prev["updates"][1] != nxt["updates"][0]:
            raise ValueError(f"Curriculum gap/overlap between {prev['name']} and {nxt['name']}")

    return warnings


def build_contact_dr_event_cfg(v6_cfg: dict[str, Any], *, stage: str = "stage2_full_profiles"):
    """Construct an mjlab EventTermCfg bound to dr.geom_contact_profiles."""
    from mjlab.envs.mdp import dr
    from mjlab.managers import EventTermCfg, SceneEntityCfg

    dr_cfg = v6_cfg["domain_randomization"]
    contact_key = "foot_contact_compliance" if "foot_contact_compliance" in dr_cfg else "contact_compliance"
    cc = dr_cfg[contact_key]
    entries = cc.get(stage) or cc.get("profiles")
    if not entries:
        raise ValueError(f"Contact profile group {stage!r} not found in {contact_key}")
    profiles = tuple((tuple(r["solref"]), tuple(r["solimp"])) for r in entries)
    weights = tuple(float(r["weight"]) for r in entries)
    asset = cc["asset_cfg"]
    return EventTermCfg(
        func=dr.geom_contact_profiles,
        mode=str(cc.get("mode", "reset")),
        params={
            "profiles": profiles,
            "weights": weights,
            "asset_cfg": SceneEntityCfg(
                asset["name"],
                geom_names=tuple(asset["geom_names"]),
            ),
            "shared_random": bool(cc.get("shared_random", True)),
            "verify_priority": bool(cc.get("verify_priority", True)),
        },
    )


def build_friction_dr_event_cfg(v6_cfg: dict[str, Any]):
    """Construct an mjlab EventTermCfg for foot/body friction with priority dominance check."""
    from mjlab.envs.mdp import dr
    from mjlab.managers import EventTermCfg, SceneEntityCfg

    ff = v6_cfg["domain_randomization"]["foot_friction"]
    asset = ff["asset_cfg"]
    return EventTermCfg(
        func=dr.geom_friction,
        mode=str(ff.get("mode", "reset")),
        params={
            "ranges": tuple(float(x) for x in ff["ranges"]),
            "operation": "abs",
            "asset_cfg": SceneEntityCfg(
                asset["name"],
                geom_names=tuple(asset["geom_names"]),
            ),
            "shared_random": bool(ff.get("shared_random", True)),
            "verify_priority": bool(ff.get("verify_priority", True)),
        },
    )


def verify_live_training_contact_dominance(v6_cfg: dict[str, Any]) -> dict[str, Any]:
    """Compile the actual training scene and prove BOTH foot friction and solref/solimp govern ground contacts."""
    import copy
    import re
    import subprocess
    import json

    mjlab_root = REPO_ROOT.parent / "pikachu_playground/mjlab_pikachu"
    snap_src = mjlab_root / "logs/pace/pikachu_v0385/local-v51-20261230/src"
    probe_code = """
import copy, json, math, re, sys
import mujoco as mj
import numpy as np
import mjlab.tasks
from mjlab.scene import Scene
from mjlab.tasks.registry import load_env_cfg

cfg = json.loads(sys.argv[1])
env_cfg = load_env_cfg(cfg["base_task"], play=False)
env_cfg.scene.num_envs = 1
scene = Scene(env_cfg.scene, device="cpu")
model = copy.copy(scene.compile())

if int(model.npair) != 0:
    raise RuntimeError(f"Training scene has npair={model.npair} != 0")

dr_cfg = cfg["domain_randomization"]
contact_key = "foot_contact_compliance" if "foot_contact_compliance" in dr_cfg else "contact_compliance"
patterns = dr_cfg[contact_key]["asset_cfg"]["geom_names"]

def is_terrain(g):
    if not (model.geom_contype[g] or model.geom_conaffinity[g]):
        return False
    bid = int(model.geom_bodyid[g])
    if bid == 0:
        return True
    gname = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, g) or ""
    bname = mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY, bid) or ""
    return "terrain" in gname or "terrain" in bname

world_ids = [g for g in range(model.ngeom) if is_terrain(g)]
if not world_ids:
    raise RuntimeError("No colliding terrain geoms found in training scene")
max_world_prio = max(int(model.geom_priority[g]) for g in world_ids)

target_ids = []
for g in range(model.ngeom):
    if g in world_ids:
        continue
    name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, g) or ""
    short = name.split("/", 1)[-1]
    if any(re.fullmatch(p, short) or re.fullmatch(p, name) for p in patterns):
        if model.geom_contype[g] or model.geom_conaffinity[g]:
            target_ids.append(g)
            if int(model.geom_priority[g]) <= max_world_prio:
                raise RuntimeError(f"Training geom {name} priority {model.geom_priority[g]} <= terrain {max_world_prio}")
if not target_ids:
    raise RuntimeError(f"No colliding robot geoms matched {patterns!r}")

if cfg["mode"] == "biped":
    for side in ("left", "right"):
        gid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, f"robot/{side}_ankle_link_collision")
        if gid >= 0 and (model.geom_contype[gid] or model.geom_conaffinity[gid]):
            raise RuntimeError(f"robot/{side}_ankle_link_collision enabled in biped training")

test_mu = 0.41
test_ref = np.array([0.031, 1.18], dtype=np.float64)
test_imp = np.array([0.73, 0.86, 0.002, 0.5, 2.0], dtype=np.float64)
model.geom_friction[target_ids, 0] = test_mu
model.geom_solref[target_ids] = test_ref
model.geom_solimp[target_ids] = test_imp
model.opt.timestep = float(cfg["sim"]["physics_dt_s"])

data = mj.MjData(model)
mj.mj_resetData(model, data)
if model.nkey > 0:
    mj.mj_resetDataKeyframe(model, data, 0)
data.qpos[2] = 0.22
ground_contacts = []
for _ in range(40):
    mj.mj_step(model, data)
    ground_contacts = [
        data.contact[i]
        for i in range(int(data.ncon))
        if int(data.contact[i].geom1) in world_ids or int(data.contact[i].geom2) in world_ids
    ]
    if ground_contacts:
        break
if not ground_contacts:
    raise RuntimeError("Probe simulation produced 0 ground contacts")
checked = 0
for c in ground_contacts:
    other = int(c.geom2) if int(c.geom1) in world_ids else int(c.geom1)
    if other not in target_ids:
        continue
    checked += 1
    if not math.isclose(float(c.friction[0]), test_mu, abs_tol=1e-5):
        raise RuntimeError(f"Live contact friction {c.friction[0]} != {test_mu}")
    if not np.allclose(c.solref, test_ref, atol=1e-5):
        raise RuntimeError(f"Live contact solref {c.solref} != {test_ref}")
    if not np.allclose(c.solimp, test_imp, atol=1e-5):
        raise RuntimeError(f"Live contact solimp {c.solimp} != {test_imp}")
if checked == 0:
    raise RuntimeError("No ground contacts involved target robot geoms")
print(json.dumps({
    "terrain_priority": max_world_prio,
    "robot_target_geoms": len(target_ids),
    "robot_min_priority": min(int(model.geom_priority[g]) for g in target_ids),
    "probe_ground_contacts": checked,
    "verified_mu": test_mu,
    "verified_solref": test_ref.tolist(),
    "verified_solimp": test_imp.tolist(),
}))
"""
    env = dict(**__import__("os").environ)
    if snap_src.is_dir():
        env["PYTHONPATH"] = f"{snap_src}:{env.get('PYTHONPATH', '')}".rstrip(":")
    proc = subprocess.run(
        [sys.executable, "-c", probe_code, json.dumps(v6_cfg)],
        capture_output=True,
        text=True,
        env=env,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"Live training dominance probe failed:\n{proc.stderr or proc.stdout}")
    return json.loads(proc.stdout.strip().splitlines()[-1])


def build_reset_lag_fn(v6_cfg: dict[str, Any]):
    """Return an mjlab reset-mode event function that resamples actuator delays every episode."""
    import torch

    lags = v6_cfg["domain_randomization"]["actuator_lag_ticks_at_2p5ms"]

    def reset_actuator_lags(env, env_ids: torch.Tensor) -> None:
        if env_ids is None or env_ids.numel() == 0:
            return
        n = int(env_ids.numel())
        for act in env.scene["robot"].actuators:
            if not getattr(act, "has_delay", False):
                continue
            name = act.target_names[0]
            if name == "head_pitch_joint":
                lo, hi = lags["head_pitch"]
            elif name in ("head_roll_joint", "head_yaw_joint"):
                lo, hi = lags["head_roll_yaw"]
            elif any(k in name for k in ("hip_", "knee_", "ankle_")):
                lo, hi = lags.get("legs_hip_knee_ankle", lags.get("legs_arms", (0, 12)))
            else:
                lo, hi = lags.get("arms_elbow", lags.get("legs_arms", (0, 12)))
            sampled = torch.randint(int(lo), int(hi) + 1, (n,), device=env.device)
            act.set_lags(
                sampled.clamp(act.cfg.delay_min_lag, act.cfg.delay_max_lag),
                env_ids,
            )

    return reset_actuator_lags


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True, help="Path to v6_longrun_*.yaml")
    parser.add_argument("--dry-run", action="store_true", help="Run static physics/contract/DR checks only")
    parser.add_argument("--verify-mjlab", action="store_true", help="Verify mjlab dr.geom_contact_profiles binding")
    args = parser.parse_args()

    cfg = load_v6_yaml(args.config)
    warnings = validate_v6_config(cfg)
    print(
        f"[v6-config] PASS static checks: {cfg['recipe_id']} ({cfg['mode']}) | "
        f"obs={cfg['contract']['actor_obs_dim']}D -> act={cfg['contract']['action_dim']}D | "
        f"dt={cfg['sim']['physics_dt_s']*1000:.2f}ms x {cfg['sim']['decimation']} (50Hz) | "
        f"envs={cfg['ppo']['num_envs']} x {cfg['ppo']['max_iterations']} updates | "
        f"rewards={len(cfg['rewards'])} terms"
    )
    for w in warnings:
        print(f"  [WARN] {w}")

    if args.verify_mjlab:
        ev = build_contact_dr_event_cfg(cfg)
        ff_ev = build_friction_dr_event_cfg(cfg)
        fields = getattr(ev.func, "model_fields", None)
        print(
            f"[v6-config] PASS mjlab binding: func={ev.func.__name__} | mode={ev.mode} | "
            f"profiles={len(ev.params['profiles'])} | required_model_fields={fields} | "
            f"friction_verify_priority={ff_ev.params['verify_priority']}"
        )
        assert fields == ("geom_solref", "geom_solimp"), f"Unexpected model_fields: {fields}"
        dom = verify_live_training_contact_dominance(cfg)
        print(
            f"[v6-config] PASS live contact dominance: robot_geoms={dom['robot_target_geoms']} "
            f"(prio={dom['robot_min_priority']} > terrain={dom['terrain_priority']}) | "
            f"contacts={dom['probe_ground_contacts']} | mu={dom['verified_mu']} & solref/solimp 100% matched"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
