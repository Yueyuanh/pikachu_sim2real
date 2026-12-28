"""Pure numpy observation builders matching mjlab PACE V2 contracts exactly."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .bundle import BundleMeta
from .math_utils import (
    crawl_heading_quat,
    heading_from_quat,
    matrix_from_quat,
    projected_gravity,
    quat_apply,
    quat_apply_inverse,
    quat_inv,
    quat_mul,
    subtract_frame_transforms,
    yaw_quat,
)


@dataclass
class RobotState:
    """Unified robot state snapshot (policy joint order, MuJoCo wxyz convention)."""

    root_pos_w: np.ndarray        # (3,)
    root_quat_w: np.ndarray       # (4,) wxyz
    root_lin_vel_w: np.ndarray    # (3,)
    root_ang_vel_w: np.ndarray    # (3,)
    imu_lin_vel_b: np.ndarray     # (3,)
    imu_ang_vel_b: np.ndarray     # (3,)
    imu_acc_b: np.ndarray         # (3,)
    imu_quat_w: np.ndarray        # (4,) wxyz
    joint_pos: np.ndarray         # (23,) policy order
    joint_vel: np.ndarray         # (23,) policy order
    joint_torque: np.ndarray      # (23,) policy order
    joint_limits: np.ndarray      # (23, 2) [lo, hi]
    step_index: int = 0
    sim_time: float = 0.0
    neutral_joint_indices: tuple[int, ...] = ()

    @property
    def heading_w(self) -> float:
        return heading_from_quat(self.root_quat_w)

    @property
    def projected_gravity_b(self) -> np.ndarray:
        return projected_gravity(self.root_quat_w)


class HoldState:
    """Exact numpy port of mjlab stand_hold.HoldState (biped 6-dim anchor observation)."""

    def __init__(self, height: float = 0.225) -> None:
        self.height = float(height)
        self.anchor = np.zeros(3, dtype=np.float64)
        self.yaw = 0.0
        self.elapsed = 0.0
        self.last_step = -1
        self.initial = True
        self.was_stand = False
        self.captured = False
        self.valid = False

    def reset(self) -> None:
        self.initial = True
        self.was_stand = False
        self.captured = False
        self.valid = False
        self.elapsed = 0.0
        self.last_step = -1

    def observe(self, state: RobotState, command: np.ndarray, dt: float) -> np.ndarray:
        stand = bool(np.linalg.norm(command[:2]) < 0.01 and abs(command[2]) < 0.02)
        entering = stand and not self.was_stand
        moving = not stand
        if entering or moving:
            self.elapsed = 0.0
            self.captured = False
        if self.last_step != state.step_index and self.last_step >= 0 and stand and not entering:
            self.elapsed += dt
        if moving:
            self.initial = False
        if stand and not self.captured and (self.initial or self.elapsed >= 0.5 - 1e-6):
            self.anchor = state.root_pos_w.astype(np.float64).copy()
            self.anchor[2] = self.height
            self.yaw = state.heading_w
            self.captured = True
        delay = 0.2 if self.initial else 0.5
        self.valid = stand and self.captured and (self.elapsed >= delay - 1e-6)
        self.was_stand = stand
        self.last_step = state.step_index
        if not self.valid:
            return np.zeros(6, dtype=np.float32)
        pos = state.root_pos_w.astype(np.float64) - self.anchor
        c, t = math.cos(self.yaw), math.sin(self.yaw)
        local = np.array(
            [
                (c * pos[0] + t * pos[1]) / 0.01,
                (-t * pos[0] + c * pos[1]) / 0.01,
                pos[2] / 0.005,
            ],
            dtype=np.float64,
        )
        angle = state.heading_w - self.yaw
        return np.array(
            [local[0], local[1], local[2], math.sin(angle), math.cos(angle), 1.0],
            dtype=np.float32,
        )


class MotionClipPlayer:
    """Exact numpy port of mjlab HoldMotionCommand (re-anchor on start, hold without wrap)."""

    def __init__(self, info: dict[str, Any]) -> None:
        self.motion_path = Path(info["motion_path"])
        self.anchor_body_name = str(info["anchor_body_name"])
        self.body_names = tuple(info["body_names"])
        self.anchor_idx = self.body_names.index(self.anchor_body_name)
        data = np.load(self.motion_path)
        self.joint_pos = np.asarray(data["joint_pos"], dtype=np.float32)  # (T, 23)
        self.joint_vel = np.asarray(data["joint_vel"], dtype=np.float32)  # (T, 23)
        self._base_body_pos_w = np.asarray(data["body_pos_w"], dtype=np.float64)
        self._base_body_quat_w = np.asarray(data["body_quat_w"], dtype=np.float64)
        self._base_body_lin_vel_w = np.asarray(data["body_lin_vel_w"], dtype=np.float64)
        self._base_body_ang_vel_w = np.asarray(data["body_ang_vel_w"], dtype=np.float64)
        self.body_pos_w = self._base_body_pos_w.copy()
        self.body_quat_w = self._base_body_quat_w.copy()
        self.body_lin_vel_w = self._base_body_lin_vel_w.copy()
        self.body_ang_vel_w = self._base_body_ang_vel_w.copy()
        self.total_frames = int(self.joint_pos.shape[0])
        self.frame = 0
        self.active = False

    def reset(self) -> None:
        self.body_pos_w = self._base_body_pos_w.copy()
        self.body_quat_w = self._base_body_quat_w.copy()
        self.body_lin_vel_w = self._base_body_lin_vel_w.copy()
        self.body_ang_vel_w = self._base_body_ang_vel_w.copy()
        self.frame = 0
        self.active = False

    def start(self, state: RobotState, frame: int = 0) -> None:
        frame = int(min(max(frame, 0), self.total_frames - 1))
        self._reanchor(state, frame)
        self.frame = frame
        self.active = True

    def hold(self) -> None:
        self.active = False

    def set_frame(self, frame: int) -> None:
        self.frame = int(min(max(frame, 0), self.total_frames - 1))

    def _reanchor(self, state: RobotState, frame: int) -> None:
        ref_pos = self.body_pos_w[frame, self.anchor_idx]
        ref_quat = self.body_quat_w[frame, self.anchor_idx]
        robot_pos = state.root_pos_w.astype(np.float64)
        robot_quat = state.root_quat_w.astype(np.float64)
        q_delta = yaw_quat(quat_mul(robot_quat, quat_inv(ref_quat)))
        q_exp = np.broadcast_to(q_delta, self.body_quat_w.shape)
        self.body_pos_w = quat_apply(q_exp, self.body_pos_w - ref_pos) + robot_pos
        self.body_quat_w = quat_mul(q_exp, self.body_quat_w)
        self.body_lin_vel_w = quat_apply(q_exp, self.body_lin_vel_w)
        self.body_ang_vel_w = quat_apply(q_exp, self.body_ang_vel_w)

    def root_quat_at(self, frame: int | None = None) -> np.ndarray:
        idx = self.frame if frame is None else int(min(max(frame, 0), self.total_frames - 1))
        return self.body_quat_w[idx, self.anchor_idx]

    def tracking_obs(self, state: RobotState) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        cmd = np.concatenate((self.joint_pos[self.frame], self.joint_vel[self.frame]), axis=0)
        anc_pos = self.body_pos_w[self.frame, self.anchor_idx]
        anc_quat = self.body_quat_w[self.frame, self.anchor_idx]
        pos_b, ori_q_b = subtract_frame_transforms(
            state.root_pos_w, state.root_quat_w, anc_pos, anc_quat
        )
        ori_mat = matrix_from_quat(ori_q_b)
        ori_6d = ori_mat[:, :2].reshape(6)
        return cmd.astype(np.float32), pos_b.astype(np.float32), ori_6d.astype(np.float32)


class ObservationBuilder:
    """Construct exact actor observation vectors for all 4 PACE V2 base controllers."""

    def __init__(self, bundle: BundleMeta) -> None:
        self.bundle = bundle
        self.hold_state = HoldState(height=bundle.biped_stand_height_m)
        self.motion_down = MotionClipPlayer(bundle.motions["down"])
        self.motion_up = MotionClipPlayer(bundle.motions["up"])
        # Term-major history buffers matching mjlab ObservationManager:
        # [term0_t0..term0_t(H-1), term1_t0..term1_t(H-1), ...] where t(H-1) is newest.
        self._history: dict[str, dict[str, deque[np.ndarray]]] = {}
        for name, meta in bundle.controllers.items():
            if meta.history_length > 1:
                self._history[name] = {}

    def reset(self) -> None:
        self.hold_state.reset()
        self.motion_down.reset()
        self.motion_up.reset()
        for buf_map in self._history.values():
            buf_map.clear()

    def _default_obs_terms(self, controller: str) -> tuple[str, ...]:
        if controller == "biped":
            return (
                "base_lin_vel",
                "base_ang_vel",
                "projected_gravity",
                "joint_pos",
                "joint_vel",
                "actions",
                "command",
                "stand_hold",
            )
        if controller == "crawl":
            return (
                "base_lin_vel",
                "base_ang_vel",
                "projected_gravity",
                "joint_pos",
                "joint_vel",
                "actions",
                "command",
                "crawl_phase",
            )
        if controller in ("transition_down", "transition_up"):
            return (
                "command",
                "motion_anchor_pos_b",
                "motion_anchor_ori_b",
                "base_lin_vel",
                "base_ang_vel",
                "joint_pos",
                "joint_vel",
                "actions",
            )
        raise ValueError(f"Unknown base controller: {controller!r}")

    def build(
        self,
        controller: str,
        state: RobotState,
        command_b: np.ndarray,
        prev_raw_action: np.ndarray,
    ) -> np.ndarray:
        meta = self.bundle.controllers[controller]
        q_rel = (state.joint_pos - meta.default_joint_pos).astype(np.float32)
        qd = state.joint_vel.astype(np.float32)
        last_raw = np.asarray(prev_raw_action, dtype=np.float32)
        # Gating evaluates several actors per frame, each with its own neutral pose.
        # For transition motion-tracking policies, masked joints must track the active
        # clip reference (not 0.0) so tail_pitch (-115 deg -> 0 deg) does not inject a
        # massive fake tracking error into transition_up / transition_down.
        if state.neutral_joint_indices:
            indices = list(state.neutral_joint_indices)
            last_raw = last_raw.copy()
            if controller in ("transition_down", "transition_up"):
                player = self.motion_down if controller == "transition_down" else self.motion_up
                ref_q = player.joint_pos[player.frame]
                ref_dq = player.joint_vel[player.frame]
                q_rel[indices] = (ref_q[indices] - meta.default_joint_pos[indices]).astype(np.float32)
                qd = qd.copy()
                qd[indices] = ref_dq[indices].astype(np.float32)
                scale = meta.action_scale[indices]
                safe_scale = np.where(scale != 0.0, scale, 1.0)
                last_raw[indices] = np.where(
                    scale != 0.0,
                    (ref_q[indices] - meta.default_joint_pos[indices]) / safe_scale,
                    0.0,
                ).astype(np.float32)
            else:
                q_rel[indices] = 0.0
                last_raw[indices] = 0.0
        cmd = np.asarray(command_b, dtype=np.float32).reshape(3)
        terms = meta.obs_terms or self._default_obs_terms(controller)

        computed: dict[str, np.ndarray] = {}
        if controller == "biped":
            if "base_lin_vel" in terms:
                computed["base_lin_vel"] = state.imu_lin_vel_b.astype(np.float32)
            if "base_ang_vel" in terms:
                computed["base_ang_vel"] = state.imu_ang_vel_b.astype(np.float32)
            if "projected_gravity" in terms:
                computed["projected_gravity"] = state.projected_gravity_b.astype(np.float32)
            if "joint_pos" in terms:
                computed["joint_pos"] = q_rel
            if "joint_vel" in terms:
                computed["joint_vel"] = qd
            if "actions" in terms:
                computed["actions"] = last_raw
            if "command" in terms:
                computed["command"] = cmd
            if "stand_hold" in terms:
                computed["stand_hold"] = self.hold_state.observe(state, cmd, self.bundle.step_dt)
        elif controller == "crawl":
            chq = crawl_heading_quat(state.root_quat_w)
            if "base_lin_vel" in terms:
                computed["base_lin_vel"] = quat_apply_inverse(chq, state.root_lin_vel_w).astype(np.float32)
            if "base_ang_vel" in terms:
                computed["base_ang_vel"] = quat_apply_inverse(chq, state.root_ang_vel_w).astype(np.float32)
            if "projected_gravity" in terms:
                computed["projected_gravity"] = state.projected_gravity_b.astype(np.float32)
            if "joint_pos" in terms:
                computed["joint_pos"] = q_rel
            if "joint_vel" in terms:
                computed["joint_vel"] = qd
            if "actions" in terms:
                computed["actions"] = last_raw
            if "command" in terms:
                computed["command"] = cmd
            if "crawl_phase" in terms:
                moving = float(np.linalg.norm(cmd[:2]) + abs(cmd[2]) > self.bundle.crawl_moving_threshold)
                phase = (state.step_index * self.bundle.step_dt) / self.bundle.crawl_period_s
                computed["crawl_phase"] = np.array(
                    [math.sin(2.0 * math.pi * phase) * moving, math.cos(2.0 * math.pi * phase) * moving],
                    dtype=np.float32,
                )
        elif controller in ("transition_down", "transition_up"):
            player = self.motion_down if controller == "transition_down" else self.motion_up
            m_cmd, anc_pos_b, anc_ori_b = player.tracking_obs(state)
            if "command" in terms:
                computed["command"] = m_cmd
            if "motion_anchor_pos_b" in terms:
                computed["motion_anchor_pos_b"] = anc_pos_b
            if "motion_anchor_ori_b" in terms:
                computed["motion_anchor_ori_b"] = anc_ori_b
            if "base_lin_vel" in terms:
                computed["base_lin_vel"] = state.imu_lin_vel_b.astype(np.float32)
            if "base_ang_vel" in terms:
                computed["base_ang_vel"] = state.imu_ang_vel_b.astype(np.float32)
            if "joint_pos" in terms:
                computed["joint_pos"] = q_rel
            if "joint_vel" in terms:
                computed["joint_vel"] = qd
            if "actions" in terms:
                computed["actions"] = last_raw
        else:
            raise ValueError(f"Unknown base controller: {controller!r}")

        h = int(meta.history_length)
        if h <= 1:
            obs = np.concatenate([computed[t] for t in terms], axis=0)
        else:
            buf_map = self._history.setdefault(controller, {})
            stacked: list[np.ndarray] = []
            for t in terms:
                vec = computed[t]
                buf = buf_map.get(t)
                if buf is None:
                    # Match mjlab CircularBuffer reset: backfill with first frame.
                    buf = deque((vec.copy() for _ in range(h)), maxlen=h)
                    buf_map[t] = buf
                else:
                    buf.append(vec.copy())
                stacked.extend(buf)
            obs = np.concatenate(stacked, axis=0)

        if obs.shape != (meta.obs_dim,):
            raise RuntimeError(f"{controller}: obs dim {obs.shape} != expected ({meta.obs_dim},)")
        return obs
