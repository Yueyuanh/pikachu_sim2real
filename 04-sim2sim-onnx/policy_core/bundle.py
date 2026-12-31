"""Loader for Stage 03 model-bridge bundles (strictly 4 PACE V2 models)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
BUNDLE_DIRS: dict[str, Path] = {
    "v2": REPO_ROOT / "03-model-bridge/imported/v038_pace_v2",
    "v3": REPO_ROOT / "03-model-bridge/imported/v038_pace_v3",
    "v4h15": REPO_ROOT / "03-model-bridge/imported/v038_pace_v4h15",
    "v4": REPO_ROOT / "03-model-bridge/imported/v038_pace_v4",
    "v4opt": REPO_ROOT / "03-model-bridge/imported/v038_pace_v4opt",
    "v5": REPO_ROOT / "03-model-bridge/imported/v0385_pace_v5",
    "v5_1": REPO_ROOT / "03-model-bridge/imported/v0385_pace_v5_1",
    "v5_2": REPO_ROOT / "03-model-bridge/imported/v0385_pace_v5_2",
    "v5_4": REPO_ROOT / "03-model-bridge/imported/v0385_pace_v5_4",
}
DEFAULT_VERSION = "v5_1"
DEFAULT_BUNDLE_DIR = BUNDLE_DIRS[DEFAULT_VERSION]


def resolve_bundle_dir(
    *,
    version: str | None = None,
    bundle: Path | str | None = None,
) -> Path:
    """Resolve a bundle path from explicit ``bundle`` path or shorthand ``version`` (v2/v3/v4)."""
    if bundle:
        raw = str(bundle).strip()
        low = raw.lower()
        if low in BUNDLE_DIRS:
            return BUNDLE_DIRS[low]
        for key, path in BUNDLE_DIRS.items():
            if low == path.name.lower():
                return path
        return Path(raw).resolve()
    key = (version or DEFAULT_VERSION).strip().lower()
    if key in BUNDLE_DIRS:
        return BUNDLE_DIRS[key]
    for path in BUNDLE_DIRS.values():
        if key == path.name.lower():
            return path
    raise ValueError(f"Unknown model version {version!r}; choose from {sorted(BUNDLE_DIRS)}")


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
    obs_terms: tuple[str, ...] = ()
    history_length: int = 1

    def version_label(self) -> str:
        parts = self.experiment.split("-")
        exp_short = "-".join(parts[:2]) if len(parts) >= 2 else self.experiment
        ckpt_stem = Path(self.checkpoint_rel).stem if self.checkpoint_rel else ""
        if exp_short and ckpt_stem:
            return f"{exp_short} · {ckpt_stem}"
        return exp_short or ckpt_stem or self.onnx_path.name


@dataclass(frozen=True)
class ExtendedControllerMeta:
    name: str
    kind: str  # "distilled_motion" | "smooth_posture"
    onnx_path: Path
    obs_dim: int
    action_dim: int
    group: str = ""
    default_init_state: str = ""
    duration_s: float = 0.0
    time_constant_s: float = 0.14
    max_vel_rad_s: float = 2.0
    onnx_sha256: str = ""
    experiment: str = ""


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
    deployable_proprioceptive: bool = False
    extended_controllers: dict[str, ExtendedControllerMeta] = field(default_factory=dict)

    @property
    def has_extended_models(self) -> bool:
        return bool(self.extended_controllers)

    def has_extended(self, name: str) -> bool:
        meta = self.extended_controllers.get(name)
        return meta is not None and meta.onnx_path.is_file()

    @property
    def short_version(self) -> str:
        if self.bundle_id == "v0385_pace_v5_4":
            return "v5_4"
        if self.bundle_id == "v0385_pace_v5_2":
            return "v5_2"
        if self.bundle_id == "v0385_pace_v5_1_biped":
            return "v5_1_biped"
        if self.bundle_id == "v0385_pace_v5_1":
            return "v5_1"
        if self.bundle_id == "v0385_pace_v5":
            return "v5"
        if self.bundle_id == "v038_pace_v4opt":
            return "v4opt"
        if self.bundle_id == "v038_pace_v4h15":
            return "v4h15"
        if self.bundle_id == "v038_pace_v4":
            return "v4"
        if self.pace_version.startswith("pace-v3") or self.bundle_id.endswith("_v3"):
            return "v3"
        if self.pace_version.startswith("pace-v2") or self.bundle_id.endswith("_v2"):
            return "v2"
        return self.bundle_id

    @property
    def display_label(self) -> str:
        if self.short_version == "v5_4":
            return "PACE V5.4 v0385 (双足 R03 + 四足 R05 · 仿真候选)"
        if self.short_version == "v5_2":
            return "PACE V5.2 v0385 (双足第 600 轮 · 仿真候选 · 其余沿用 V5.1)"
        if self.short_version == "v5_1_biped":
            return "PACE V5.1-Biped v0385 (仅双足V5.1低速平顺起步 · 四足及扩展模型V5)"
        if self.short_version == "v5_1":
            return "PACE V5.1 v0385 (四足全向+自恢复 · 双足低速平顺起步)"
        if self.short_version == "v5":
            return "PACE V5 v0385 (实机称重全套 · 稳态抗扰转换)"
        if self.short_version == "v4opt":
            return "PACE V4-Opt R12 (双足抗晃/重心自适应/柔步后退)"
        if self.short_version == "v4h15":
            return "PACE V4 R07 (双足承重 · 15 帧)"
        if self.short_version == "v4":
            return "PACE V4 R08 (双足承重 · 单帧)"
        if self.short_version == "v3":
            return "PACE V3 Body01 (纯本体 · BAM)"
        if self.short_version == "v2":
            return "PACE V2 Body01"
        return self.bundle_id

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
            obs_terms=tuple(
                str(t["name"] if isinstance(t, dict) else t)
                for t in info.get("obs_terms", ())
            ),
            history_length=int(info.get("history_length", 1) or 1),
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

    extended_controllers: dict[str, ExtendedControllerMeta] = {}
    for name, info in (raw.get("pace_extended_controllers") or {}).items():
        if not isinstance(info, dict):
            continue
        onnx_path = (bdir / info["onnx_path"]).resolve()
        extended_controllers[str(name)] = ExtendedControllerMeta(
            name=str(name),
            kind=str(info["kind"]),
            onnx_path=onnx_path,
            obs_dim=int(info["obs_dim"]),
            action_dim=int(info["action_dim"]),
            group=str(info.get("group", "")),
            default_init_state=str(info.get("default_init_state", "")),
            duration_s=float(info.get("duration_s", 0.0)),
            time_constant_s=float(info.get("time_constant_s", 0.14)),
            max_vel_rad_s=float(info.get("max_vel_rad_s", 2.0)),
            onnx_sha256=str(info.get("onnx_sha256", "")),
            experiment=str(info.get("experiment", "")),
        )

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
        deployable_proprioceptive=bool(raw.get("deployable_proprioceptive", False)),
        extended_controllers=extended_controllers,
    )
