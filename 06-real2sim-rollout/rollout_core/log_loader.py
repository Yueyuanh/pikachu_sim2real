"""Real-robot blackbox `.npz` / `.json` loader, segment finder, and SSOT topology metadata."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from ._paths import RECORDINGS_DIR, TOPOLOGY_YAML

SHORT_ZH: dict[str, str] = {
    "left_arm_pitch_joint": "左肩俯仰",
    "left_arm_roll_joint": "左肩横滚",
    "left_arm_yaw_joint": "左臂偏航",
    "left_elbow_joint": "左肘",
    "right_arm_pitch_joint": "右肩俯仰",
    "right_arm_roll_joint": "右肩横滚",
    "right_arm_yaw_joint": "右臂偏航",
    "right_elbow_joint": "右肘",
    "left_hip_pitch_joint": "左髋俯仰",
    "left_hip_roll_joint": "左髋横滚",
    "left_hip_yaw_joint": "左髋偏航",
    "left_knee_joint": "左膝",
    "left_ankle_joint": "左踝",
    "right_hip_pitch_joint": "右髋俯仰",
    "right_hip_roll_joint": "右髋横滚",
    "right_hip_yaw_joint": "右髋偏航",
    "right_knee_joint": "右膝",
    "right_ankle_joint": "右踝",
    "head_pitch_joint": "头俯仰",
    "head_roll_joint": "头横滚",
    "head_yaw_joint": "头偏航",
    "tail_pitch_joint": "尾俯仰",
    "tail_yaw_joint": "尾偏航",
}


def infer_joint_group(jname: str) -> str:
    if jname.startswith(("left_hip", "left_knee", "left_ankle")):
        return "leg_l"
    if jname.startswith(("right_hip", "right_knee", "right_ankle")):
        return "leg_r"
    if jname.startswith(("left_arm", "left_elbow")):
        return "arm_l"
    if jname.startswith(("right_arm", "right_elbow")):
        return "arm_r"
    if jname.startswith("head_"):
        return "head"
    if jname.startswith("tail_"):
        return "tail"
    return "other"


def load_topology_meta(joint_names: tuple[str, ...]) -> list[dict[str, Any]]:
    """Read joint metadata & soft limits strictly from configs/robot_topology.yaml (SSOT)."""
    by_mjcf: dict[str, dict[str, Any]] = {}
    if TOPOLOGY_YAML.is_file():
        topo = yaml.safe_load(TOPOLOGY_YAML.read_text(encoding="utf-8")) or {}
        for item in topo.get("joints", ()):
            by_mjcf[str(item["mjcf_name"])] = item
    out: list[dict[str, Any]] = []
    for idx, jname in enumerate(joint_names):
        entry = by_mjcf.get(jname, {})
        act = str(entry.get("actuator", "DM4310"))
        is_servo = act == "DSPOWER_SERVO" or jname in (
            "head_yaw_joint",
            "tail_pitch_joint",
            "tail_yaw_joint",
        )
        if is_servo:
            jid = f"S{entry.get('servo_id', idx - 19)}"
        elif "tx_id" in entry:
            jid = f"0x{int(entry['tx_id']):02X}"
        else:
            jid = f"J{idx}"
        soft = entry.get("soft_limit_rad", [-3.1416, 3.1416])
        out.append(
            {
                "idx": idx,
                "id": jid,
                "name": jname,
                "short": SHORT_ZH.get(jname, jname.replace("_joint", "")),
                "group": str(entry.get("group", infer_joint_group(jname))),
                "actuator": act,
                "servo": is_servo,
                "soft_limit_rad": [float(soft[0]), float(soft[1])],
            }
        )
    return out


@dataclass(frozen=True)
class RecordingSegment:
    seg_id: int
    start_idx: int
    end_idx: int  # exclusive
    t_start_s: float
    t_end_s: float
    fsm_state: str
    active_policy: str

    @property
    def num_frames(self) -> int:
        return self.end_idx - self.start_idx

    @property
    def duration_s(self) -> float:
        return max(0.0, self.t_end_s - self.t_start_s)

    @property
    def label(self) -> str:
        pol = self.active_policy if self.active_policy != "inactive" else "-"
        return (
            f"#{self.seg_id} {self.fsm_state} ({pol}) "
            f"[{self.t_start_s:.1f}s–{self.t_end_s:.1f}s, {self.duration_s:.1f}s]"
        )


@dataclass
class RealRecording:
    path: Path
    name: str
    target: str
    mode: str
    servo_mode: str
    flush_reason: str
    started_at: str
    joint_names: tuple[str, ...]
    t_rel: np.ndarray          # (N,) float64 seconds from 0
    dt_median: float
    avg_hz: float
    q: np.ndarray              # (N, 23) float32
    dq: np.ndarray             # (N, 23) float32
    tau: np.ndarray            # (N, 23) float32
    q_des: np.ndarray          # (N, 23) float32
    dq_des: np.ndarray         # (N, 23) float32
    tau_ff: np.ndarray         # (N, 23) float32
    kp: np.ndarray             # (N, 23) float32
    kd: np.ndarray             # (N, 23) float32
    quat_wxyz: np.ndarray      # (N, 4) float32
    gyro_b: np.ndarray         # (N, 3) float32
    acc_b: np.ndarray          # (N, 3) float32
    cmd_vel: np.ndarray        # (N, 3) float32
    fsm_state: np.ndarray      # (N,) str
    active_policy: np.ndarray  # (N,) str
    servo_torque: np.ndarray   # (N, 3) bool
    servo_passive: np.ndarray  # (N,) bool
    data_age_ms: np.ndarray    # (N, 23) float64
    imu_age_ms: np.ndarray     # (N,) float64
    estop: np.ndarray          # (N,) int8
    err_code: np.ndarray       # (N, 23) int32
    segments: list[RecordingSegment] = field(default_factory=list)
    meta: dict[str, Any] = field(default_factory=dict)

    @property
    def num_frames(self) -> int:
        return int(len(self.t_rel))

    @property
    def duration_s(self) -> float:
        return float(self.t_rel[-1]) if len(self.t_rel) > 1 else 0.0

    def index_at_time(self, t_s: float) -> int:
        idx = int(np.searchsorted(self.t_rel, float(t_s), side="left"))
        return max(0, min(self.num_frames - 1, idx))

    def best_rl_segment(self) -> RecordingSegment | None:
        rl_segs = [s for s in self.segments if s.fsm_state == "RL_POLICY" and s.duration_s >= 0.5]
        if rl_segs:
            return max(rl_segs, key=lambda s: s.duration_s)
        if self.segments:
            return max(self.segments, key=lambda s: s.duration_s)
        return None

    def first_estop_index(self) -> int | None:
        hits = np.where(self.estop > 0)[0]
        if len(hits) > 0:
            return int(hits[0])
        hits = np.where(self.fsm_state == "E_STOP")[0]
        if len(hits) > 0:
            return int(hits[0])
        if self.flush_reason.startswith("estop:"):
            return max(0, self.num_frames - 1)
        return None

    def max_can_age_index(self, start_idx: int = 0, end_idx: int | None = None) -> tuple[int, float, str]:
        end = self.num_frames if end_idx is None else min(self.num_frames, end_idx)
        sub = self.data_age_ms[start_idx:end, :20]
        if sub.size == 0 or not np.isfinite(sub).any():
            return start_idx, 0.0, ""
        flat_idx = int(np.nanargmax(sub))
        r, c = divmod(flat_idx, sub.shape[1])
        return start_idx + r, float(sub[r, c]), self.joint_names[c]


def _extract_segments(
    t_rel: np.ndarray,
    fsm_state: np.ndarray,
    active_policy: np.ndarray,
    min_frames: int = 40,
) -> list[RecordingSegment]:
    n = len(t_rel)
    if n == 0:
        return []
    segs: list[RecordingSegment] = []
    start = 0
    cur_fsm = str(fsm_state[0])
    cur_pol = str(active_policy[0])
    seg_id = 0
    for i in range(1, n + 1):
        changed = i == n or str(fsm_state[i]) != cur_fsm or str(active_policy[i]) != cur_pol
        if changed:
            if i - start >= min_frames:
                segs.append(
                    RecordingSegment(
                        seg_id=seg_id,
                        start_idx=start,
                        end_idx=i,
                        t_start_s=float(t_rel[start]),
                        t_end_s=float(t_rel[i - 1]),
                        fsm_state=cur_fsm,
                        active_policy=cur_pol,
                    )
                )
                seg_id += 1
            if i < n:
                start = i
                cur_fsm = str(fsm_state[i])
                cur_pol = str(active_policy[i])
    return segs


def load_recording(npz_path: str | Path) -> RealRecording:
    """Load a Stage 05 blackbox `.npz` (and optional `.json` sidecar)."""
    path = Path(npz_path).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Recording not found: {path}")

    meta: dict[str, Any] = {}
    meta_path = path.with_suffix(".json")
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
            meta = {}

    with np.load(path, allow_pickle=False) as d:
        keys = set(d.files)
        if "t" not in keys or "q" not in keys or "q_des" not in keys:
            raise ValueError(
                f"{path.name} is not a Stage 05 blackbox recording (missing t/q/q_des; keys={sorted(keys)})"
            )
        t_raw = np.asarray(d["t"], dtype=np.float64).reshape(-1)
        n = len(t_raw)
        if n < 2:
            raise ValueError(f"{path.name}: too few frames ({n})")
        t_rel = t_raw - t_raw[0]
        dt_arr = np.diff(t_rel)
        pos_dt = dt_arr[dt_arr > 1e-6]
        dt_med = float(np.median(pos_dt)) if len(pos_dt) else 0.005
        dur = float(t_rel[-1])
        avg_hz = ((n - 1) / dur) if dur > 1e-4 else (1.0 / dt_med)

        jnames = tuple(str(x) for x in d["joint_names"])
        nj = len(jnames)
        q = np.asarray(d["q"], dtype=np.float32)
        dq = np.asarray(d["dq"], dtype=np.float32)
        tau = np.asarray(d["tau"], dtype=np.float32) if "tau" in keys else np.zeros((n, nj), dtype=np.float32)
        q_des = np.asarray(d["q_des"], dtype=np.float32)
        dq_des = np.asarray(d["dq_des"], dtype=np.float32) if "dq_des" in keys else np.zeros((n, nj), dtype=np.float32)
        tau_ff = np.asarray(d["tau_ff"], dtype=np.float32) if "tau_ff" in keys else np.zeros((n, nj), dtype=np.float32)
        kp = np.asarray(d["kp"], dtype=np.float32) if "kp" in keys else np.zeros((n, nj), dtype=np.float32)
        kd = np.asarray(d["kd"], dtype=np.float32) if "kd" in keys else np.zeros((n, nj), dtype=np.float32)
        quat_wxyz = np.asarray(d["quat_wxyz"], dtype=np.float32)
        gyro_b = np.asarray(d["gyro_b"], dtype=np.float32)
        acc_b = np.asarray(d["acc_b"], dtype=np.float32) if "acc_b" in keys else np.zeros((n, 3), dtype=np.float32)
        cmd_vel = np.asarray(d["cmd_vel"], dtype=np.float32) if "cmd_vel" in keys else np.zeros((n, 3), dtype=np.float32)
        fsm_state = np.asarray(d["fsm_state"]).astype(str) if "fsm_state" in keys else np.full(n, "UNKNOWN")
        active_policy = np.asarray(d["active_policy"]).astype(str) if "active_policy" in keys else np.full(n, "inactive")
        servo_torque = (
            np.asarray(d["servo_torque"], dtype=bool)
            if "servo_torque" in keys
            else np.zeros((n, 3), dtype=bool)
        )
        servo_passive = (
            np.asarray(d["servo_passive"], dtype=bool).reshape(-1)
            if "servo_passive" in keys
            else np.ones(n, dtype=bool)
        )
        data_age_ms = (
            np.asarray(d["data_age_ms"], dtype=np.float64)
            if "data_age_ms" in keys
            else np.full((n, nj), np.nan, dtype=np.float64)
        )
        imu_age_ms = (
            np.asarray(d["imu_age_ms"], dtype=np.float64).reshape(-1)
            if "imu_age_ms" in keys
            else np.zeros(n, dtype=np.float64)
        )
        estop = np.asarray(d["estop"], dtype=np.int8).reshape(-1) if "estop" in keys else np.zeros(n, dtype=np.int8)
        err_code = (
            np.asarray(d["err_code"], dtype=np.int32)
            if "err_code" in keys
            else np.zeros((n, nj), dtype=np.int32)
        )

    segments = _extract_segments(t_rel, fsm_state, active_policy)
    return RealRecording(
        path=path,
        name=path.name,
        target=str(meta.get("target", "unknown")),
        mode=str(meta.get("mode", "")),
        servo_mode=str(meta.get("servo_mode", "")),
        flush_reason=str(meta.get("flush_reason", "")),
        started_at=str(meta.get("started_at", "")),
        joint_names=jnames,
        t_rel=t_rel,
        dt_median=dt_med,
        avg_hz=avg_hz,
        q=q,
        dq=dq,
        tau=tau,
        q_des=q_des,
        dq_des=dq_des,
        tau_ff=tau_ff,
        kp=kp,
        kd=kd,
        quat_wxyz=quat_wxyz,
        gyro_b=gyro_b,
        acc_b=acc_b,
        cmd_vel=cmd_vel,
        fsm_state=fsm_state,
        active_policy=active_policy,
        servo_torque=servo_torque,
        servo_passive=servo_passive,
        data_age_ms=data_age_ms,
        imu_age_ms=imu_age_ms,
        estop=estop,
        err_code=err_code,
        segments=segments,
        meta=meta,
    )


def discover_recordings(
    recordings_dir: Path | str = RECORDINGS_DIR,
    *,
    include_twin: bool = True,
    min_duration_s: float = 1.0,
) -> list[dict[str, Any]]:
    """Scan Stage 05 recordings directory and return rich summaries sorted by usefulness."""
    rdir = Path(recordings_dir)
    if not rdir.is_dir():
        return []
    rows: list[dict[str, Any]] = []
    for npz_path in sorted(rdir.glob("*.npz"), reverse=True):
        if npz_path.name.startswith("shadow_"):
            continue
        meta: dict[str, Any] = {}
        jpath = npz_path.with_suffix(".json")
        if jpath.is_file():
            try:
                meta = json.loads(jpath.read_text(encoding="utf-8"))
            except Exception:
                meta = {}
        target = str(meta.get("target", "unknown"))
        if not include_twin and target != "real":
            continue
        dur = float(meta.get("duration_s", 0.0) or 0.0)
        if dur < min_duration_s:
            continue
        # Quick peek at RL frames without unpacking all arrays
        rl_s = 0.0
        rl_pol = ""
        try:
            with np.load(npz_path, allow_pickle=False) as d:
                if "fsm_state" in d.files and "active_policy" in d.files:
                    fsm = d["fsm_state"]
                    rl_mask = fsm == "RL_POLICY"
                    rl_cnt = int(np.sum(rl_mask))
                    hz = float(meta.get("avg_hz", 200.0) or 200.0)
                    rl_s = round(rl_cnt / max(hz, 1.0), 1)
                    if rl_cnt > 0:
                        vals, counts = np.unique(d["active_policy"][rl_mask], return_counts=True)
                        rl_pol = str(vals[int(np.argmax(counts))])
        except Exception:
            continue
        tag_target = "REAL" if target == "real" else target.upper()
        pol_part = f"{rl_pol} RL {rl_s:.1f}s" if rl_s > 0 else "无RL段"
        label = f"[{tag_target}] {npz_path.stem} · {dur:.1f}s ({pol_part})"
        rows.append(
            {
                "label": label,
                "name": npz_path.name,
                "path": str(npz_path.resolve()),
                "target": target,
                "duration_s": dur,
                "rl_duration_s": rl_s,
                "rl_policy": rl_pol,
                "flush_reason": str(meta.get("flush_reason", "")),
            }
        )
    # Prioritize real recordings with RL segments first, newest first within each bucket
    rows.sort(key=lambda r: r["name"], reverse=True)
    rows.sort(
        key=lambda r: (
            0 if (r["target"] == "real" and r["rl_duration_s"] > 0) else (1 if r["target"] == "real" else 2),
        )
    )
    return rows
