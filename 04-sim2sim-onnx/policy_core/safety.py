"""Pure numpy rule-based safety monitor & supervisor (shared by Stage 04 & Stage 05)."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .observations import RobotState


@dataclass(frozen=True)
class Rule:
    label: str
    warning: float
    trip: float
    hard: float
    duration: float
    unit: str
    enabled: bool = True


RULES: dict[str, Rule] = {
    "attitude": Rule("姿态偏差", 25.0, 45.0, 70.0, 0.12, "°"),
    "gyro": Rule("机身角速度", 4.0, 7.0, 12.0, 0.08, "rad/s"),
    "speed": Rule("关节速度", 12.0, 20.0, 30.0, 0.06, "rad/s"),
    "tracking": Rule("目标跟踪误差", 0.6, 1.0, 2.0, 0.30, "rad"),
    "effort": Rule("力矩占限值", 0.85, 0.98, 1.05, 0.50, "×"),
    "joint_limit": Rule("实测越界", 0.03, 0.10, 0.20, 0.04, "rad"),
    "target_clip": Rule("目标超机械范围", 0.10, 0.50, 0.75, 0.10, "rad", enabled=False),
}
BIPED_ATTITUDE_RULE = replace(RULES["attitude"], warning=12.0, trip=15.0)


class RuleMonitor:
    def __init__(self, dt: float, rules: dict[str, Rule] | None = None) -> None:
        self.dt = float(dt)
        self.rules: dict[str, Rule] = dict(RULES if rules is None else rules)
        self.elapsed = dict.fromkeys(self.rules, 0.0)
        self.values: dict[str, float] = {}
        self.peaks = dict.fromkeys(self.rules, 0.0)
        self.latched = False
        self.reason = ""
        self.rule_key = ""
        self.steps = 0
        self.events: deque[str] = deque(maxlen=64)

    def trip(self, reason: str, rule_key: str = "health") -> None:
        if not self.latched:
            self.latched = True
            self.reason = reason
            self.rule_key = rule_key
            self.events.append(f"TRIP[{rule_key}]: {reason}")

    def check(self, values: dict[str, float], *, enabled: bool = True) -> None:
        self.values.update(values)
        self.steps += 1
        for key, value in values.items():
            rule = self.rules.get(key)
            if rule is None:
                continue
            if not math.isfinite(value):
                if enabled and rule.enabled:
                    self.trip(f"{rule.label} 出现 NaN/Inf", key)
                continue
            self.peaks[key] = max(self.peaks.get(key, 0.0), value)
            if not enabled or not rule.enabled:
                self.elapsed[key] = 0.0
                continue
            if value >= rule.hard:
                self.trip(f"{rule.label} {value:.2f}{rule.unit} ≥ 严重阈值 {rule.hard:.2f}", key)
                return
            if value >= rule.trip:
                self.elapsed[key] = self.elapsed.get(key, 0.0) + self.dt
                if self.elapsed[key] + 1e-9 >= rule.duration:
                    self.trip(
                        f"{rule.label} {value:.2f}{rule.unit} 连续 {self.elapsed[key]:.2f}s ≥ {rule.trip:.2f}",
                        key,
                    )
                    return
            else:
                self.elapsed[key] = 0.0


class SafetyPolicy:
    """Final arbiter returning (target_q[23], kp_scale, kd_scale) with hot-reload YAML."""

    def __init__(
        self,
        orchestrator: Any,
        *,
        joint_names: tuple[str, ...],
        effort_limits: np.ndarray,
        dt: float,
        safety_yaml: Path | None = None,
        head_yaw_lock: bool = False,
    ) -> None:
        self.policy = orchestrator
        self.joint_names = joint_names
        self.head_yaw_lock: bool = bool(head_yaw_lock)
        self._head_yaw_idx: int | None = (
            joint_names.index("head_yaw_joint") if "head_yaw_joint" in joint_names else None
        )
        self.effort_limits = np.maximum(np.asarray(effort_limits, dtype=np.float32), 1e-3)
        self.dt = float(dt)
        self.monitor = RuleMonitor(self.dt)
        self.default_attitude_rule = RULES["attitude"]
        self.biped_attitude_rule = BIPED_ATTITUDE_RULE
        self.protection_damping_scale = 1.5
        self.imu_quat_norm_tol = 0.05
        self.enabled = True
        self._manual_stop = False
        self._damping = False
        self.previous: np.ndarray | None = None
        self.mode = "starting"
        self.stages = dict.fromkeys(("health", "imu", "motor", "output"), "pending")
        self.worst_joint: dict[str, str] = {}
        self.safety_yaml_path = Path(safety_yaml) if safety_yaml is not None else None
        self._yaml_mtime_ns: int | None = None
        self._yaml_poll_elapsed = 0.0
        self.reload_safety_yaml(force=True, announce=False)

    def set_enabled(self, enabled: bool) -> None:
        self.enabled = bool(enabled)
        self.monitor.elapsed = dict.fromkeys(self.monitor.rules, 0.0)

    def set_head_yaw_lock(self, enabled: bool) -> None:
        self.head_yaw_lock = bool(enabled)

    def request_manual_stop(self) -> None:
        self._manual_stop = True

    def restart(self) -> None:
        self.monitor = RuleMonitor(self.dt, rules=self.monitor.rules)
        self._manual_stop = False
        self._damping = False
        self.previous = None
        self.stages = dict.fromkeys(self.stages, "pending")
        self.worst_joint.clear()
        self.policy.reset()

    def release_latch_for_recovery(self) -> None:
        self.monitor.latched = False
        self.monitor.reason = ""
        self.monitor.rule_key = ""
        self.monitor.elapsed = dict.fromkeys(self.monitor.rules, 0.0)
        self._manual_stop = False
        self._damping = False
        self.previous = None
        self.stages = dict.fromkeys(self.stages, "pending")

    def reload_safety_yaml(self, *, force: bool = False, announce: bool = True) -> bool:
        if self.safety_yaml_path is None or not self.safety_yaml_path.is_file():
            return False
        try:
            mtime_ns = self.safety_yaml_path.stat().st_mtime_ns
        except OSError:
            return False
        if not force and self._yaml_mtime_ns == mtime_ns:
            return False
        try:
            raw = yaml.safe_load(self.safety_yaml_path.read_text(encoding="utf-8"))
        except Exception as exc:
            print(f"[safety_yaml] reload failed (keeping previous): {exc}")
            self._yaml_mtime_ns = mtime_ns
            return False
        self._yaml_mtime_ns = mtime_ns
        if not isinstance(raw, dict):
            return False
        changed: list[str] = []
        rules_cfg = raw.get("rules")
        if isinstance(rules_cfg, dict):
            for key, base_rule in list(self.monitor.rules.items()):
                entry = rules_cfg.get(key)
                if not isinstance(entry, dict):
                    continue
                new_rule = replace(
                    base_rule,
                    enabled=bool(entry.get("enabled", base_rule.enabled)),
                    warning=float(entry.get("warning", base_rule.warning)),
                    trip=float(entry.get("trip", base_rule.trip)),
                    hard=float(entry.get("hard", base_rule.hard)),
                    duration=float(entry.get("duration", base_rule.duration)),
                )
                if new_rule != base_rule:
                    self.monitor.rules[key] = new_rule
                    if key == "attitude":
                        self.default_attitude_rule = new_rule
                    changed.append(f"rules.{key}")
        ba = raw.get("biped_attitude")
        if isinstance(ba, dict):
            self.biped_attitude_rule = replace(
                self.default_attitude_rule,
                enabled=bool(ba.get("enabled", self.biped_attitude_rule.enabled)),
                warning=float(ba.get("warning", self.biped_attitude_rule.warning)),
                trip=float(ba.get("trip", self.biped_attitude_rule.trip)),
                hard=float(ba.get("hard", self.biped_attitude_rule.hard)),
                duration=float(ba.get("duration", self.biped_attitude_rule.duration)),
            )
        damp = raw.get("damping")
        if isinstance(damp, dict) and "protection_scale" in damp:
            self.protection_damping_scale = float(damp["protection_scale"])
        health = raw.get("health")
        if isinstance(health, dict) and "imu_quat_norm_tol" in health:
            self.imu_quat_norm_tol = float(health["imu_quat_norm_tol"])
        ar = raw.get("auto_recovery")
        if isinstance(ar, dict) and hasattr(self.policy, "apply_auto_recovery_yaml"):
            self.policy.apply_auto_recovery_yaml(ar)
        if announce and changed:
            print(f"[safety_yaml] hot-reloaded: {', '.join(changed)}")
        return bool(changed)

    def _select_attitude_rule(self) -> None:
        rule = self.biped_attitude_rule if self.mode == "biped" else self.default_attitude_rule
        if self.monitor.rules["attitude"] != rule:
            self.monitor.elapsed["attitude"] = 0.0
            self.monitor.rules["attitude"] = rule

    def step(
        self, state: RobotState, command_b: np.ndarray
    ) -> tuple[np.ndarray, float, float, bool]:
        """Returns (target_q[23], kp_scale, kd_scale, zero_twist)."""
        self._yaml_poll_elapsed += self.dt
        if self._yaml_poll_elapsed >= 0.5:
            self._yaml_poll_elapsed = 0.0
            self.reload_safety_yaml()

        m = self.monitor
        self.mode = self.policy.active_mode
        self._select_attitude_rule()

        if self._manual_stop:
            m.trip("人工请求阻尼", "manual")

        q = state.joint_pos
        dq = state.joint_vel
        g = state.projected_gravity_b
        ref_g = self.policy.reference_gravity()
        gyro = state.imu_ang_vel_b
        effort = state.joint_torque
        limits = state.joint_limits

        quat_ok = bool(
            np.isfinite(state.imu_quat_w).all()
            and abs(float(np.linalg.norm(state.imu_quat_w)) - 1.0) < self.imu_quat_norm_tol
        )
        finite_ok = all(bool(np.isfinite(x).all()) for x in (q, dq, g, ref_g, gyro, effort))
        if not quat_ok or not finite_ok:
            self.stages["health"] = "trip"
            if self.enabled:
                m.trip("IMU / 电机反馈含 NaN 或四元数异常", "health")
        else:
            self.stages["health"] = "pass"

        denom = max(float(np.linalg.norm(g) * np.linalg.norm(ref_g)), 1e-8)
        dot = float(np.clip(np.dot(g, ref_g) / denom, -1.0, 1.0))
        att_deg = math.degrees(math.acos(dot))
        limit_err = np.maximum(np.maximum(limits[:, 0] - q, q - limits[:, 1]), 0.0)
        track_err = np.abs(q - self.previous) if self.previous is not None else np.zeros_like(q)

        values = {
            "attitude": att_deg,
            "gyro": float(np.linalg.norm(gyro)),
            "speed": float(np.max(np.abs(dq))),
            "effort": float(np.max(np.abs(effort) / self.effort_limits)),
            "joint_limit": float(np.max(limit_err)),
            "tracking": float(np.max(track_err)),
        }
        self.worst_joint["speed"] = self.joint_names[int(np.argmax(np.abs(dq)))]
        self.worst_joint["tracking"] = self.joint_names[int(np.argmax(track_err))]
        self.worst_joint["joint_limit"] = self.joint_names[int(np.argmax(limit_err))]

        suppress = bool(getattr(self.policy, "suppress_attitude_trip", False))
        if suppress:
            m.check({k: values[k] for k in ("attitude", "gyro", "speed", "tracking", "effort")}, enabled=False)
            m.check({"joint_limit": values["joint_limit"]}, enabled=self.enabled and not m.latched)
        else:
            m.check(values, enabled=self.enabled and not m.latched)

        for stage, keys in (("imu", ("attitude", "gyro")), ("motor", ("speed", "tracking", "effort", "joint_limit"))):
            if any(not math.isfinite(values[k]) or values[k] >= m.rules[k].trip for k in keys):
                self.stages[stage] = "trip"
            elif any(values[k] >= m.rules[k].warning for k in keys):
                self.stages[stage] = "warning"
            else:
                self.stages[stage] = "pass"

        if m.latched:
            self._damping = True
            self.stages["output"] = "trip"
            return q.astype(np.float32), 0.0, float(self.protection_damping_scale), True

        target, zero_twist = self.policy.step(state, command_b, self)
        if bool(getattr(self.policy, "is_shutdown_damped", False)):
            self.stages["output"] = "pass"
            self.previous = q.astype(np.float32).copy()
            return q.astype(np.float32), 0.0, 1.0, True

        if not np.isfinite(target).all():
            m.trip("策略输出含 NaN/Inf", "output")
            self.stages["output"] = "trip"
            return q.astype(np.float32), 0.0, float(self.protection_damping_scale), True

        if self.head_yaw_lock and self._head_yaw_idx is not None:
            target = target.copy()
            target[self._head_yaw_idx] = 0.0
            if hasattr(self.policy, "_last_applied"):
                self.policy._last_applied = target.copy()
            if hasattr(self.policy, "store_previous_raw"):
                self.policy.store_previous_raw(target)

        clip_err = np.maximum(np.maximum(limits[:, 0] - target, target - limits[:, 1]), 0.0)
        m.check({"target_clip": float(np.max(clip_err))}, enabled=self.enabled and not m.latched)
        self.stages["output"] = "pass"
        self.previous = target.copy()
        return target.astype(np.float32), 1.0, 1.0, zero_twist

    def monitor_snapshot(self) -> dict[str, Any]:
        rows = []
        for key, rule in self.monitor.rules.items():
            val = self.monitor.values.get(key)
            rows.append(
                {
                    "key": key,
                    "label": rule.label,
                    "unit": rule.unit,
                    "value": None if val is None or not math.isfinite(val) else round(float(val), 3),
                    "warning": rule.warning,
                    "trip": rule.trip if rule.enabled else None,
                    "hard": rule.hard if rule.enabled else None,
                    "duration": rule.duration if rule.enabled else None,
                    "elapsed": round(float(self.monitor.elapsed.get(key, 0.0)), 3),
                    "joint": self.worst_joint.get(key, ""),
                }
            )
        return {
            "enabled": self.enabled,
            "latched": self.monitor.latched,
            "reason": self.monitor.reason,
            "stages": dict(self.stages),
            "rows": rows,
        }

    def status_line(self) -> str:
        return self.policy.status_line()

    def close(self) -> None:
        pass
