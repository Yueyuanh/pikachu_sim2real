"""Pure numpy continuous 4-model gating controller (exact parity with sim2sim_gate)."""

from __future__ import annotations

import math
from dataclasses import dataclass

from pathlib import Path

import numpy as np
import yaml

from .bundle import BundleMeta
from .observations import ObservationBuilder, RobotState
from .onnx_runner import OnnxPolicySession

P_QUAD = 0.0
P_BIPED = 1.0


def endpoint_weight(p: float, sharpness: int = 2) -> float:
    return float(abs(2.0 * p - 1.0) ** sharpness)


def reference_frame(p: float, total_frames: int, direction: str) -> int:
    if total_frames <= 1:
        return 0
    phase = min(max(float(p), 0.0), 1.0)
    if direction == "down":
        phase = 1.0 - phase
    elif direction != "up":
        raise ValueError(f"unknown direction {direction!r}")
    return int(round(phase * (total_frames - 1)))


def _safe_inverse_raw(applied: np.ndarray, default: np.ndarray, scale: np.ndarray) -> np.ndarray:
    safe_scale = np.where(scale != 0.0, scale, 1.0)
    return np.where(scale != 0.0, (applied - default) / safe_scale, 0.0).astype(np.float32)


@dataclass
class GateConfig:
    up_playback_speed: float = 1.0
    match_reference_duration: bool = True
    slew_rate: float = 0.25
    endpoint_mix: float = 0.10
    endpoint_sharpness: int = 2
    zero_twist_in_interior: bool = True
    interior_eps: float = 1e-6
    slew_profile: str = "linear"
    ease_floor: float = 0.4
    settle_steps: int = 0
    settle_speed: float = 0.06
    settle_angular_speed: float = 0.2
    settle_tilt_deg: float = 20.0
    settle_stable_s: float = 0.3
    settle_min_s: float = 0.6
    settle_timeout_s: float = 5.0
    handoff_blend_steps: int = 15

    def validate(self) -> None:
        if not math.isfinite(self.up_playback_speed) or not 0 < self.up_playback_speed <= 1:
            raise ValueError("up_playback_speed must be in (0, 1]")
        if self.slew_rate <= 0.0:
            raise ValueError("slew_rate must be positive")
        if not 0.0 < self.endpoint_mix <= 1.0:
            raise ValueError("endpoint_mix must be in (0, 1]")
        if self.endpoint_sharpness < 1:
            raise ValueError("endpoint_sharpness must be >= 1")
        if self.slew_profile not in ("linear", "ease"):
            raise ValueError("slew_profile must be 'linear' or 'ease'")


@dataclass
class PostureBrake:
    minimum_s: float = 0.6
    stable_s: float = 0.3
    timeout_s: float = 5.0
    elapsed: float = 0.0
    stable_elapsed: float = 0.0

    def reset(self) -> None:
        self.elapsed = 0.0
        self.stable_elapsed = 0.0

    def step(self, dt: float, stable: bool) -> str:
        self.elapsed += dt
        self.stable_elapsed = self.stable_elapsed + dt if stable else 0.0
        if self.elapsed + 1e-9 >= self.minimum_s and self.stable_elapsed + 1e-9 >= self.stable_s:
            return "ready"
        return "timeout" if self.elapsed + 1e-9 >= self.timeout_s else "braking"


class PostureSlew:
    def __init__(self, start: float, slew_rate: float) -> None:
        self.target = float(start)
        self.state = float(start)
        self.slew_rate = float(slew_rate)
        self.profile = "linear"
        self.floor = 1.0

    def request(self, posture: str) -> None:
        if posture == "biped":
            self.target = P_BIPED
        elif posture == "quad":
            self.target = P_QUAD
        else:
            raise ValueError(f"unknown posture {posture!r}")

    def reset(self, start: float) -> None:
        self.target = float(start)
        self.state = float(start)

    def step(self, dt: float) -> float:
        limit = self.slew_rate * dt
        if self.profile == "ease":
            mid = endpoint_weight(self.state, 2)
            limit *= self.floor + (1.0 - self.floor) * mid
        delta = max(-limit, min(limit, self.target - self.state))
        self.state = max(0.0, min(1.0, self.state + delta))
        return self.state

    @property
    def moving(self) -> bool:
        return abs(self.target - self.state) > 1e-6


class GatedController:
    """4-model continuous gating controller operating on pure numpy arrays."""

    def __init__(
        self,
        bundle: BundleMeta,
        config: GateConfig | None = None,
        start_posture: str = "biped",
        *,
        transitions_yaml: Path | None = None,
    ) -> None:
        self.bundle = bundle
        self.config = config or GateConfig()
        self.config.validate()
        self._start_posture = start_posture
        self.obs_builder = ObservationBuilder(bundle)
        self.sessions: dict[str, OnnxPolicySession] = {
            name: OnnxPolicySession(meta.onnx_path, expected_action_dim=meta.action_dim)
            for name, meta in bundle.controllers.items()
        }
        for name, sess in self.sessions.items():
            # Warm up CPU provider
            sess(np.zeros(sess.obs_dim, dtype=np.float32))
            if sess.obs_dim != bundle.controllers[name].obs_dim:
                raise RuntimeError(
                    f"{name}: ONNX obs_dim={sess.obs_dim} != meta={bundle.controllers[name].obs_dim}"
                )
        self._default = {n: m.default_joint_pos for n, m in bundle.controllers.items()}
        self._scale = {n: m.action_scale for n, m in bundle.controllers.items()}
        self._previous_raw = {n: np.zeros(m.action_dim, dtype=np.float32) for n, m in bundle.controllers.items()}
        self._slew = PostureSlew(P_BIPED if start_posture == "biped" else P_QUAD, self.config.slew_rate)
        self._slew.profile = self.config.slew_profile
        self._slew.floor = self.config.ease_floor
        self._direction: str | None = None
        self._brake = PostureBrake(
            minimum_s=max(self.config.settle_min_s, self.config.settle_steps * bundle.step_dt),
            stable_s=self.config.settle_stable_s,
            timeout_s=max(self.config.settle_timeout_s, self.config.settle_steps * bundle.step_dt),
        )
        self._brake_notice = ""
        self._brake_speed = 0.0
        self._brake_angular_speed = 0.0
        self._pending_request: str | None = None
        self._requested_posture: str | None = None
        self._cancel_requested = False
        self._last_note = ""
        self._last_applied: np.ndarray | None = None
        self._handoff_from: np.ndarray | None = None
        self._handoff_left = 0
        self._handoff_total = 0
        self.transitions_yaml_path = Path(transitions_yaml) if transitions_yaml is not None else None
        self._yaml_mtime_ns: int | None = None
        self._yaml_poll_elapsed = 0.0
        self.reload_transitions_yaml(force=True, announce=False)

    def reload_transitions_yaml(self, *, force: bool = False, announce: bool = True) -> bool:
        p = self.transitions_yaml_path
        if p is None or not p.is_file():
            return False
        try:
            mtime_ns = p.stat().st_mtime_ns
        except OSError:
            return False
        if not force and self._yaml_mtime_ns == mtime_ns:
            return False
        try:
            raw = yaml.safe_load(p.read_text(encoding="utf-8"))
        except Exception as exc:
            print(f"[pace_gate_yaml] reload failed (keeping previous): {exc}")
            self._yaml_mtime_ns = mtime_ns
            return False
        self._yaml_mtime_ns = mtime_ns
        if not isinstance(raw, dict):
            return False
        changed: list[str] = []
        gate = raw.get("gate")
        if isinstance(gate, dict):
            for key in (
                "up_playback_speed",
                "slew_rate",
                "endpoint_mix",
                "endpoint_sharpness",
                "handoff_blend_steps",
                "zero_twist_in_interior",
            ):
                if key in gate and getattr(self.config, key) != gate[key]:
                    setattr(self.config, key, gate[key])
                    changed.append(f"gate.{key}")
            self._slew.slew_rate = float(self.config.slew_rate)
        ps = raw.get("posture_settle")
        if isinstance(ps, dict):
            mapping = {
                "min_s": "settle_min_s",
                "stable_s": "settle_stable_s",
                "timeout_s": "settle_timeout_s",
                "max_lin_vel": "settle_speed",
                "max_ang_vel": "settle_angular_speed",
            }
            for yk, ck in mapping.items():
                if yk in ps and getattr(self.config, ck) != float(ps[yk]):
                    setattr(self.config, ck, float(ps[yk]))
                    changed.append(f"posture_settle.{yk}")
            self._brake.minimum_s = max(
                self.config.settle_min_s, self.config.settle_steps * self.bundle.step_dt
            )
            self._brake.stable_s = self.config.settle_stable_s
            self._brake.timeout_s = max(
                self.config.settle_timeout_s, self.config.settle_steps * self.bundle.step_dt
            )
        if announce and changed:
            print(f"[pace_gate_yaml] hot-reloaded: {', '.join(changed)}")
        return bool(changed)

    @property
    def active_mode(self) -> str:
        if self._direction is not None:
            return f"transition_{self._direction}"
        return "crawl" if self._slew.state < 0.5 else "biped"

    @property
    def suppress_attitude_trip(self) -> bool:
        return False

    @property
    def is_shutdown_damped(self) -> bool:
        return False

    def request_posture(self, posture: str) -> None:
        if posture not in ("biped", "quad"):
            raise ValueError(f"unknown posture {posture!r}")
        self._requested_posture = posture

    def request_cancel(self) -> None:
        self._cancel_requested = True

    def consume_posture(self) -> tuple[str | None, bool]:
        req, cancel = self._requested_posture, self._cancel_requested
        self._requested_posture = None
        self._cancel_requested = False
        return req, cancel

    def reset(self) -> None:
        self.obs_builder.reset()
        self._slew.reset(P_BIPED if self._start_posture == "biped" else P_QUAD)
        self._direction = None
        self._brake.reset()
        self._brake_notice = ""
        self._pending_request = None
        self._requested_posture = None
        self._cancel_requested = False
        self._last_note = ""
        self._last_applied = None
        self._handoff_from = None
        self._handoff_left = 0
        self._handoff_total = 0
        for raw in self._previous_raw.values():
            raw.fill(0.0)
        self._yaml_mtime_ns = None
        self._yaml_poll_elapsed = 0.0
        self.reload_transitions_yaml(force=True, announce=False)

    def store_previous_raw(self, applied: np.ndarray) -> None:
        for name, raw in self._previous_raw.items():
            raw[:] = _safe_inverse_raw(applied, self._default[name], self._scale[name])

    def _stopped_safely(self, state: RobotState) -> bool:
        if not (
            np.isfinite(state.root_lin_vel_w).all()
            and np.isfinite(state.root_ang_vel_w).all()
            and np.isfinite(state.root_quat_w).all()
        ):
            self._brake_speed = self._brake_angular_speed = float("nan")
            return False
        self._brake_speed = float(np.linalg.norm(state.root_lin_vel_w[:2]))
        self._brake_angular_speed = float(np.linalg.norm(state.root_ang_vel_w))
        q = state.root_quat_w
        upright = float(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))
        return (
            self._brake_speed <= self.config.settle_speed
            and self._brake_angular_speed <= self.config.settle_angular_speed
            and upright >= math.cos(math.radians(self.config.settle_tilt_deg))
            and abs(float(np.linalg.norm(q)) - 1.0) < 0.05
        )

    def _engage(self, direction: str, phase: float, state: RobotState) -> None:
        if self._direction == "down":
            self.obs_builder.motion_down.hold()
        elif self._direction == "up":
            self.obs_builder.motion_up.hold()
        player = self.obs_builder.motion_down if direction == "down" else self.obs_builder.motion_up
        frame = reference_frame(phase, player.total_frames, direction)
        player.start(state, frame)
        player.hold()
        self._direction = direction

    def _teacher_action(self, name: str, state: RobotState, command_b: np.ndarray) -> np.ndarray:
        obs = self.obs_builder.build(name, state, command_b, self._previous_raw[name])
        raw = self.sessions[name](obs)
        return (self._default[name] + raw * self._scale[name]).astype(np.float32)

    def step(self, state: RobotState, command_b: np.ndarray, safety=None) -> tuple[np.ndarray, bool]:
        """Returns (absolute_joint_target[23], zero_twist_requested)."""
        del safety
        dt = self.bundle.step_dt
        self._yaml_poll_elapsed += dt
        if self._yaml_poll_elapsed >= 0.5:
            self._yaml_poll_elapsed = 0.0
            self.reload_transitions_yaml()
        zero_twist = False
        requested, cancel = self.consume_posture()
        if cancel:
            was_braking = self._pending_request is not None
            self._pending_request = None
            self._brake.reset()
            self._brake_notice = "已取消姿态切换"
            self._slew.request("biped" if was_braking else self._start_posture)
        elif requested is not None:
            if (
                requested == "quad"
                and self._slew.state >= 1.0 - self.config.interior_eps
                and self._direction != "down"
            ):
                if self._pending_request is None:
                    self._brake.reset()
                    self._pending_request = requested
                    self._brake_notice = ""
            else:
                self._pending_request = None
                self._brake.reset()
                self._brake_notice = ""
                self._slew.request(requested)

        if self._pending_request is not None:
            zero_twist = True
            command_b = np.zeros(3, dtype=np.float32)
            res = self._brake.step(dt, self._stopped_safely(state))
            if res == "ready":
                self._slew.request(self._pending_request)
                self._pending_request = None
                self._brake_notice = "已停稳，开始趴下"
            elif res == "timeout":
                self._pending_request = None
                self._brake_notice = "刹停超时，已取消趴下；请先停稳后重试"

        if self.config.match_reference_duration and self._slew.moving:
            d = "up" if (self._slew.target - self._slew.state) > 0 else "down"
            player = self.obs_builder.motion_up if d == "up" else self.obs_builder.motion_down
            duration = (player.total_frames - 1) * dt
            speed = self.config.up_playback_speed if d == "up" else 1.0
            self._slew.slew_rate = speed / max(duration, dt)

        p = self._slew.step(dt)
        p_target = self._slew.target
        moving = abs(p_target - p) > self.config.interior_eps
        direction: str | None = ("up" if p_target > p else "down") if moving else None

        if direction is not None and direction != self._direction:
            self._handoff_from = None
            self._handoff_left = 0
            self._handoff_total = 0
            self._engage(direction, p, state)
        elif direction is None and self._direction is not None:
            if self._direction == "up":
                self.obs_builder.hold_state.reset()
            player = self.obs_builder.motion_down if self._direction == "down" else self.obs_builder.motion_up
            player.hold()
            self._direction = None
            if self.config.handoff_blend_steps > 0 and self._last_applied is not None:
                self._handoff_from = self._last_applied.copy()
                self._handoff_total = int(self.config.handoff_blend_steps)
                self._handoff_left = self._handoff_total

        if direction is not None:
            player = self.obs_builder.motion_down if direction == "down" else self.obs_builder.motion_up
            player.set_frame(reference_frame(p, player.total_frames, direction))
            if direction == "up":
                self.obs_builder.hold_state.reset()

        if self.config.zero_twist_in_interior and moving:
            zero_twist = True
            command_b = np.zeros(3, dtype=np.float32)

        a_crawl = self._teacher_action("crawl", state, command_b)
        a_biped = self._teacher_action("biped", state, command_b)
        a_end = (1.0 - p) * a_crawl + p * a_biped

        if self._direction is None:
            action = a_end
            if self._handoff_left > 0 and self._handoff_from is not None:
                step_idx = self._handoff_total - self._handoff_left + 1
                s = min(max(step_idx / max(self._handoff_total, 1), 0.0), 1.0)
                w = 0.5 * (1.0 - math.cos(math.pi * s))
                action = (1.0 - w) * self._handoff_from + w * action
                self._handoff_left -= 1
        else:
            a_dir = self._teacher_action(f"transition_{self._direction}", state, command_b)
            w = endpoint_weight(p, self.config.endpoint_sharpness) * self.config.endpoint_mix
            action = w * a_end + (1.0 - w) * a_dir

        action = np.asarray(action, dtype=np.float32)
        self._last_applied = action.copy()
        self.store_previous_raw(action)
        stage = "transition" if moving else "steady"
        note = f"{stage} p_state={p:.2f} -> p_target={p_target:.2f}"
        if self._pending_request is not None:
            note = (
                f"准备趴下 · 刹停 {self._brake_speed:.3f}/{self.config.settle_speed:.2f} m/s "
                f"· 稳定 {self._brake.stable_elapsed:.2f}/{self.config.settle_stable_s:.1f} s"
            )
        elif self._brake_notice:
            note += " · " + self._brake_notice
        if direction is not None:
            note += f" dir={direction}"
        self._last_note = note
        return action, zero_twist

    @property
    def posture_state(self) -> float:
        return self._slew.state

    @property
    def posture_target(self) -> float:
        return self._slew.target

    @property
    def direction(self) -> str | None:
        return self._direction

    def reference_gravity(self) -> np.ndarray:
        if self._direction == "up":
            q = self.obs_builder.motion_up.root_quat_at()
        elif self._direction == "down":
            q = self.obs_builder.motion_down.root_quat_at()
        else:
            frame = 0 if self._slew.state >= 0.5 else self.obs_builder.motion_down.total_frames - 1
            q = self.obs_builder.motion_down.root_quat_at(frame)
        from .math_utils import projected_gravity

        return projected_gravity(q)

    def status_line(self) -> str:
        return self._last_note or "idle"
