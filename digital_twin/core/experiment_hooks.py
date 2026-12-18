"""Unified experiment plugin contract & built-in experiments for Pikachu V038 Digital Twin.

Every future experiment (PACE chirp verification, calibration jog preview, transition motion,
Stage 03/04 ONNX RL policy, disturbance rejection test) implements `TwinExperiment` and can
be validated inside the Digital Twin before touching real motors.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Sequence

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
PACE_DIR = REPO_ROOT / "02-real2sim-pace"
if str(PACE_DIR) not in sys.path:
    sys.path.insert(0, str(PACE_DIR))

from common.config import PaceWorkspaceConfig  # noqa: E402
from common.trajectory import build_safe_chirp_segment  # noqa: E402

from .state_bus import CANONICAL_MJCF_JOINTS, MJCF_TO_IDX, NUM_DOF, RobotCommand, RobotStateSnapshot  # noqa: E402


class TwinExperiment:
    """Base protocol for all experiments running on the Pikachu Digital Twin."""

    name: str = "idle"
    description: str = "保持当前目标姿态"

    def on_start(self, initial_q: np.ndarray) -> None:
        pass

    def compute_command(self, state: RobotStateSnapshot, dt: float) -> RobotCommand:
        raise NotImplementedError

    def on_stop(self) -> None:
        pass


class HoldPoseExperiment(TwinExperiment):
    """Hold user-selected target posture (sliders or preset poses)."""

    name = "hold_pose"
    description = "保持手动滑块或预设姿态"

    def __init__(self, target_q: np.ndarray | None = None) -> None:
        self.target_q = (
            np.zeros(NUM_DOF, dtype=np.float64)
            if target_q is None
            else np.asarray(target_q, dtype=np.float64).copy()
        )

    def set_target(self, target_q: np.ndarray) -> None:
        self.target_q = np.asarray(target_q, dtype=np.float64).copy()

    def compute_command(self, state: RobotStateSnapshot, dt: float) -> RobotCommand:
        return RobotCommand(q_des=self.target_q.copy())


class SafeChirpPreviewExperiment(TwinExperiment):
    """Preview Stage 02 V038 collision-free hanging PACE chirp inside Digital Twin."""

    name = "pace_chirp_preview"
    description = "V038 悬空无干涉 PACE Chirp 扫频预演（与真机完全同源）"

    def __init__(
        self,
        pace_cfg: PaceWorkspaceConfig,
        *,
        group: str = "all_23",
        duration_s: float = 6.0,
        dt: float = 0.005,
        amp_scale: float = 1.0,
        max_freq_hz: float | None = None,
    ) -> None:
        self.pace_cfg = pace_cfg
        self.group = group
        self.duration_s = duration_s
        self.dt = dt
        self.amp_scale = amp_scale
        self.max_freq_hz = max_freq_hz

        joints = pace_cfg.resolve_joints(group=group)
        _, traj = build_safe_chirp_segment(
            joints,
            duration_s=duration_s,
            dt=dt,
            amp_scale=amp_scale,
            max_frequency=max_freq_hz,
        )
        # Embed into full 23-DoF array, holding unexcited joints at collision-free neutral
        full = np.zeros((traj.shape[0], NUM_DOF), dtype=np.float64)
        for j in pace_cfg.joints:
            full[:, MJCF_TO_IDX[j.mjcf_name]] = j.chirp_center_rad
        for col, j in enumerate(joints):
            full[:, MJCF_TO_IDX[j.mjcf_name]] = traj[:, col]
        self._traj = full
        self._dq = np.gradient(full, dt, axis=0)
        self._step = 0

    def on_start(self, initial_q: np.ndarray) -> None:
        self._step = 0

    def compute_command(self, state: RobotStateSnapshot, dt: float) -> RobotCommand:
        idx = self._step % self._traj.shape[0]
        self._step += 1
        return RobotCommand(q_des=self._traj[idx].copy(), dq_des=self._dq[idx].copy())


class SingleJointSineExperiment(TwinExperiment):
    """Preview single-joint gentle sine motion (L2 pre-flight check)."""

    name = "single_joint_sine"
    description = "单关节正弦预演（L2 上机前方向与净空核对）"

    def __init__(
        self,
        pace_cfg: PaceWorkspaceConfig,
        joint_name: str,
        *,
        amp_deg: float = 12.0,
        freq_hz: float = 0.6,
    ) -> None:
        self.joint = pace_cfg.get_joint(joint_name)
        self.idx = MJCF_TO_IDX[self.joint.mjcf_name]
        self.amp_rad = math.radians(amp_deg)
        self.freq_hz = float(freq_hz)
        self.base_q = np.zeros(NUM_DOF, dtype=np.float64)
        for j in pace_cfg.joints:
            self.base_q[MJCF_TO_IDX[j.mjcf_name]] = j.chirp_center_rad
        self._t = 0.0

    def on_start(self, initial_q: np.ndarray) -> None:
        self._t = 0.0

    def compute_command(self, state: RobotStateSnapshot, dt: float) -> RobotCommand:
        self._t += dt
        q = self.base_q.copy()
        dq = np.zeros(NUM_DOF, dtype=np.float64)
        lo, hi = self.joint.safe_range_rad
        ctr = self.joint.chirp_center_rad
        amp = min(self.amp_rad, max(0.0, ctr - lo), max(0.0, hi - ctr))
        w = 2.0 * math.pi * self.freq_hz
        q[self.idx] = ctr + amp * math.sin(w * self._t)
        dq[self.idx] = amp * w * math.cos(w * self._t)
        return RobotCommand(q_des=q, dq_des=dq)


@dataclass
class ReplayClip:
    """Loaded trajectory clip (from raw_hardware_log.npz or chirp_data.pt)."""

    source_path: str
    dt: float
    q_measured: np.ndarray    # (T, 23)
    q_target: np.ndarray      # (T, 23)
    active_mask: np.ndarray   # (23,) bool

    @property
    def num_frames(self) -> int:
        return int(self.q_measured.shape[0])


def load_replay_clip(path: Path, pace_cfg: PaceWorkspaceConfig) -> ReplayClip:
    """Load either `raw_hardware_log.npz`, `chirp_data_200hz.npz`, or PACE `chirp_data.pt`."""
    neutral = np.zeros(NUM_DOF, dtype=np.float64)
    for j in pace_cfg.joints:
        neutral[MJCF_TO_IDX[j.mjcf_name]] = j.chirp_center_rad

    suffix = path.suffix.lower()
    if suffix == ".npz":
        arr = np.load(path, allow_pickle=False)
        if "q_robot" in arr:
            q_m = np.asarray(arr["q_robot"], dtype=np.float64)
            q_d = np.asarray(arr["q_des_robot"], dtype=np.float64)
            t = np.asarray(arr["t_host_s"], dtype=np.float64)
            dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.005
            names = [str(x) for x in arr["mjcf_names"].tolist()]
        else:
            q_m = np.asarray(arr["dof_pos"], dtype=np.float64)
            q_d = np.asarray(arr["des_dof_pos"], dtype=np.float64)
            dt = float(arr["dt"]) if "dt" in arr else 0.005
            names = [str(x) for x in arr["mjcf_names"].tolist()]
    elif suffix == ".pt":
        import json
        import torch

        d = torch.load(path, map_location="cpu", weights_only=True)
        q_m = d["dof_pos"].detach().cpu().numpy().astype(np.float64)
        q_d = d["des_dof_pos"].detach().cpu().numpy().astype(np.float64)
        t = d["time"].detach().cpu().numpy().astype(np.float64)
        dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.005
        meta_path = path.parent / "pace_meta.json"
        if meta_path.is_file():
            names = list(json.loads(meta_path.read_text(encoding="utf-8"))["mjcf_names"])
        elif q_m.shape[1] == NUM_DOF:
            names = list(CANONICAL_MJCF_JOINTS)
        elif q_m.shape[1] == 10:
            names = [j.mjcf_name for j in pace_cfg.resolve_joints(group="legs_10")]
        else:
            raise ValueError(f"无法推断 {path} 的关节顺序，缺少同目录 pace_meta.json")
    else:
        raise ValueError(f"不支持的回放文件格式: {path.suffix}（支持 .npz / .pt）")

    T = q_m.shape[0]
    full_m = np.repeat(neutral[None, :], T, axis=0)
    full_d = np.repeat(neutral[None, :], T, axis=0)
    mask = np.zeros(NUM_DOF, dtype=bool)
    for col, nm in enumerate(names):
        if nm in MJCF_TO_IDX:
            idx = MJCF_TO_IDX[nm]
            full_m[:, idx] = q_m[:, col]
            full_d[:, idx] = q_d[:, col]
            mask[idx] = True
    return ReplayClip(
        source_path=str(path),
        dt=max(dt, 1e-4),
        q_measured=full_m,
        q_target=full_d,
        active_mask=mask,
    )


def discover_replay_files(search_roots: Sequence[Path]) -> list[Path]:
    found: list[Path] = []
    for root in search_roots:
        if not root.is_dir():
            continue
        for pat in ("raw_hardware_log.npz", "chirp_data_200hz.npz", "chirp_data.pt"):
            found.extend(sorted(root.rglob(pat)))
    return sorted(set(found), key=lambda p: p.stat().st_mtime, reverse=True)
