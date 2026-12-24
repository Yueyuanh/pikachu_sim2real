#!/usr/bin/env python3
"""Scripted 6-phase standalone Stage 04 acceptance evaluation (ZERO mjlab)."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys

HARNESS_ROOT = Path(__file__).resolve().parent.parent
REPO_ROOT = HARNESS_ROOT.parent


def _auto_reexec() -> None:
    try:
        import mujoco  # noqa: F401
        import numpy  # noqa: F401
        import onnxruntime  # noqa: F401
        import yaml  # noqa: F401
        return
    except ImportError:
        pass
    candidates = []
    if os.environ.get("PIKACHU_SIM2REAL_PYTHON"):
        candidates.append(Path(os.environ["PIKACHU_SIM2REAL_PYTHON"]))
    pace_cfg = REPO_ROOT / "02-real2sim-pace/configs/pace_v038.yaml"
    if pace_cfg.is_file():
        import yaml as _yaml

        py = _yaml.safe_load(pace_cfg.read_text(encoding="utf-8")).get("mjlab", {}).get("python_bin")
        if py:
            candidates.append(Path(py))
    for c in candidates:
        if c.exists() and Path(sys.executable).resolve() != c.resolve():
            os.execv(str(c), [str(c), str(Path(__file__).resolve()), *sys.argv[1:]])


_auto_reexec()

if str(HARNESS_ROOT) not in sys.path:
    sys.path.insert(0, str(HARNESS_ROOT))

import numpy as np  # noqa: E402

from mujoco_harness.runner import StandaloneRunConfig, build_standalone_runtime  # noqa: E402
from policy_core.bundle import BUNDLE_DIRS, DEFAULT_VERSION, resolve_bundle_dir  # noqa: E402

READY_BASE_Z = {"biped": 0.20, "quad": 0.19}
READY_STEPS = 10
DISTURBANCE_LEVELS = {"L1": 20.0, "L2": 40.0, "L3": 60.0, "L4": 80.0, "none": 0.0}


@dataclass(frozen=True)
class Phase:
    kind: str
    seconds: float
    posture: str
    vx: float = 0.0
    label: str = ""


DEFAULT_TIMELINE: tuple[Phase, ...] = (
    Phase("walk", 2.0, "biped", vx=0.3, label="biped_walk_0p3"),
    Phase("switch", 8.0, "quad", label="switch_quad"),
    Phase("walk", 3.0, "quad", vx=0.2, label="quad_walk_0p2"),
    Phase("walk", 1.0, "quad", vx=0.0, label="quad_stand"),
    Phase("switch", 8.0, "biped", label="switch_biped"),
    Phase("walk", 3.0, "biped", vx=0.3, label="biped_walk_0p3_again"),
)


def main() -> int:
    parser = argparse.ArgumentParser(description="Standalone Stage 04 6-phase acceptance eval.")
    parser.add_argument(
        "--version",
        default=DEFAULT_VERSION,
        choices=tuple(sorted(BUNDLE_DIRS.keys())),
        help=f"Select PACE model version (default: {DEFAULT_VERSION}; overridden by --bundle)",
    )
    parser.add_argument("--bundle", default=None)
    parser.add_argument("--trial", default=None)
    parser.add_argument("--out-root", default=str(HARNESS_ROOT / "reports"))
    parser.add_argument("--disturbance-body", default="")
    parser.add_argument("--disturbance-level", default="none", choices=list(DISTURBANCE_LEVELS))
    parser.add_argument("--disturbance-pulse-s", type=float, default=0.1)
    parser.add_argument(
        "--head-backlash",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Enable head_pitch backlash model (default: True; pass --no-head-backlash to disable)",
    )
    parser.add_argument("--head-backlash-deg", type=float, default=1.0)
    args = parser.parse_args()

    bundle_path = resolve_bundle_dir(version=args.version, bundle=args.bundle)
    trial_name = args.trial or f"{bundle_path.name}_clean"
    env, safety = build_standalone_runtime(
        StandaloneRunConfig(
            bundle=str(bundle_path),
            viewer="none",
            start_posture="biped",
            head_backlash=bool(args.head_backlash),
            head_backlash_deg=float(args.head_backlash_deg),
        )
    )
    step_dt = env.step_dt
    force_n = DISTURBANCE_LEVELS[args.disturbance_level] if args.disturbance_body else 0.0

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    trial_dir = Path(args.out_root) / f"{trial_name}_{stamp}"
    trial_dir.mkdir(parents=True, exist_ok=True)
    csv_path = trial_dir / "metrics.csv"
    summary_path = trial_dir / "timeline.json"

    state = env.get_state()
    phases_out = []
    step = 0
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["step", "time_s", "phase", "mode", "base_z", "tilt_deg", "p_state", "safety_latched"])
        for phase in DEFAULT_TIMELINE:
            if phase.kind == "switch":
                safety.policy.request_posture(phase.posture)
                cmd = np.zeros(3, dtype=np.float32)
            else:
                cmd = np.array([phase.vx, 0.0, 0.0], dtype=np.float32)
            limit = max(int(round(phase.seconds / step_dt)), 1)
            pulse_steps = max(int(round(args.disturbance_pulse_s / step_dt)), 1) if force_n else 0
            zs, tilts = [], []
            fell = False
            ready = 0
            start_step = step
            for local in range(limit):
                if force_n:
                    if local < pulse_steps:
                        env.apply_external_force(args.disturbance_body, np.array([force_n, 0.0, 0.0]))
                    else:
                        env.clear_external_wrench()
                target, kp_s, kd_s, _zt = safety.step(state, cmd)
                state = env.step(target, kp_scale=kp_s, kd_scale=kd_s)
                z = float(state.root_pos_w[2])
                g = state.projected_gravity_b
                tilt = math.degrees(math.acos(float(np.clip(-g[2], -1.0, 1.0))))
                zs.append(z)
                tilts.append(tilt)
                fell = fell or z < 0.10 or tilt > 100.0
                w.writerow([step, f"{state.sim_time:.3f}", phase.label, safety.policy.active_mode, f"{z:.4f}", f"{tilt:.2f}", f"{safety.policy.posture_state:.3f}", int(safety.monitor.latched)])
                step += 1
                if phase.kind == "switch":
                    p_tgt = 1.0 if phase.posture == "biped" else 0.0
                    settled = abs(p_tgt - safety.policy.posture_state) < 0.02 and z >= READY_BASE_Z[phase.posture]
                    ready = ready + 1 if settled else 0
                    if ready >= READY_STEPS:
                        break
            entry = {
                "phase": phase.label,
                "kind": phase.kind,
                "steps": step - start_step,
                "min_base_z_m": round(min(zs), 3),
                "max_tilt_deg": round(max(tilts), 1),
                "fell": bool(fell),
                "posture_state": round(safety.policy.posture_state, 3),
                "safety_latched": bool(safety.monitor.latched),
                "safety_reason": safety.monitor.reason,
            }
            phases_out.append(entry)
            print(
                f"  {phase.label:24s} steps={entry['steps']:3d} "
                f"min_z={entry['min_base_z_m']:.3f} max_tilt={entry['max_tilt_deg']:5.1f}° "
                f"{'FELL' if fell else 'ok'}  p={entry['posture_state']:.2f} "
                f"safety={entry['safety_reason'] or 'ok'}"
            )

    report = {
        "trial": args.trial,
        "bundle": str(env.bundle.bundle_dir),
        "pace_version": env.bundle.pace_version,
        "head_backlash": bool(args.head_backlash),
        "head_backlash_deg": float(args.head_backlash_deg),
        "mjlab_imported": "mjlab" in sys.modules,
        "phases": phases_out,
        "all_passed": all(not p["fell"] and not p["safety_latched"] for p in phases_out),
    }
    summary_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\nCSV     : {csv_path}")
    print(f"Summary : {summary_path}")
    print(f"Passed  : {report['all_passed']} (mjlab_imported={report['mjlab_imported']})")
    return 0 if report["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
