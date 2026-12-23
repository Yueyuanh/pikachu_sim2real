"""Loader for Stage 03 model-bridge bundles (strictly 4 PACE V2 models)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_BUNDLE_DIR = REPO_ROOT / "03-model-bridge/imported/v038_pace_v2"


@dataclass(frozen=True)
class ControllerMeta:
    name: str
    task_id: str
    onnx_path: Path
    obs_dim: int
    action_dim: int
    default_joint_pos: np.ndarray  # (23,) float32
    action_scale: np.ndarray       # (23,) float32
    experiment: str = ""
    checkpoint_rel: str = ""

    def version_label(self) -> str:
        parts = self.experiment.split("-")
        exp_short = "-".join(parts[:2]) if len(parts) >= 2 else self.experiment
        ckpt_stem = Path(self.checkpoint_rel).stem if self.checkpoint_rel else ""
        if exp_short and ckpt_stem:
            return f"{exp_short} · {ckpt_stem}"
        return exp_short or ckpt_stem or self.onnx_path.name


@dataclass(frozen=True)
class BundleMeta:
    bundle_dir: Path
    bundle_id: str
    pace_version: str
    assembly_version: str
    scene_xml: Path
    total_mass_kg: float
    control_freq_hz: float
    sim_dt: float
    decimation: int
    step_dt: float
    biped_stand_height_m: float
    joint_names: tuple[str, ...]
    controllers: dict[str, ControllerMeta]
    motions: dict[str, dict[str, Any]]
    init_states: dict[str, dict[str, Any]]
    twist_ranges: dict[str, list[tuple[float, float]]]
    actuators: dict[str, dict[str, Any]]
    default_transitions_yaml: Path
    default_safety_yaml: Path
    crawl_period_s: float
    crawl_moving_threshold: float

    def init_joint_pos_vec(self, name: str) -> np.ndarray:
        jp = self.init_states[name]["joint_pos"]
        return np.array([float(jp[j]) for j in self.joint_names], dtype=np.float32)


def load_bundle(bundle_dir: Path | str = DEFAULT_BUNDLE_DIR) -> BundleMeta:
    bdir = Path(bundle_dir).resolve()
    meta_path = bdir / "policy_meta.yaml"
    if not meta_path.is_file():
        raise FileNotFoundError(f"Bundle policy_meta.yaml not found: {meta_path}")
    raw: dict[str, Any] = yaml.safe_load(meta_path.read_text(encoding="utf-8"))

    controllers: dict[str, ControllerMeta] = {}
    for name, info in raw["controllers"].items():
        controllers[name] = ControllerMeta(
            name=name,
            task_id=str(info["task_id"]),
            onnx_path=(bdir / info["onnx_path"]).resolve(),
            obs_dim=int(info["obs_dim"]),
            action_dim=int(info["action_dim"]),
            default_joint_pos=np.array(info["default_joint_pos"], dtype=np.float32),
            action_scale=np.array(info["action_scale"], dtype=np.float32),
            experiment=str(info.get("experiment", "")),
            checkpoint_rel=str(info.get("checkpoint_rel", "")),
        )

    motions = {}
    for direction, info in raw.get("motions", {}).items():
        entry = dict(info)
        entry["motion_path"] = (bdir / info["motion_file"]).resolve()
        motions[direction] = entry

    twist_ranges = {}
    for mode, tr in raw["twist_ranges"].items():
        twist_ranges[mode] = [
            (float(tr["lin_vel_x"][0]), float(tr["lin_vel_x"][1])),
            (float(tr["lin_vel_y"][0]), float(tr["lin_vel_y"][1])),
            (float(tr["ang_vel_z"][0]), float(tr["ang_vel_z"][1])),
        ]

    sim_dt = float(raw["sim_dt"])
    decimation = int(raw["decimation"])
    gait = raw.get("gait", {})
    defaults = raw.get("default_configs", {})

    return BundleMeta(
        bundle_dir=bdir,
        bundle_id=str(raw.get("bundle_id", bdir.name)),
        pace_version=str(raw["pace_version"]),
        assembly_version=str(raw["assembly_version"]),
        scene_xml=(bdir / raw["scene_xml"]).resolve(),
        total_mass_kg=float(raw["total_mass_kg"]),
        control_freq_hz=float(raw["control_freq_hz"]),
        sim_dt=sim_dt,
        decimation=decimation,
        step_dt=sim_dt * decimation,
        biped_stand_height_m=float(raw["biped_stand_height_m"]),
        joint_names=tuple(raw["joint_names"]),
        controllers=controllers,
        motions=motions,
        init_states=raw["init_states"],
        twist_ranges=twist_ranges,
        actuators=raw["actuators"],
        default_transitions_yaml=(
            bdir / defaults.get("transitions_yaml", "v038_pace_transitions.yaml")
        ).resolve(),
        default_safety_yaml=(
            bdir / defaults.get("safety_yaml", "v038_pace_safety_guard.yaml")
        ).resolve(),
        crawl_period_s=float(gait.get("crawl_period_s", 0.66)),
        crawl_moving_threshold=float(gait.get("crawl_moving_threshold", 0.04)),
    )
