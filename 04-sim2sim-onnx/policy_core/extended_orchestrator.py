"""Pure-NumPy 9-model PACE V5 extended policy orchestrator (zero PyTorch dependency).

Wraps ``GatedController`` (4 base models: biped / crawl / transition_down / transition_up)
and optionally loads the 5 PACE V5 extended ONNX models when declared in ``policy_meta.yaml``:

  - ``motion_biped``  (88 -> 23): 6 biped performance skills (biped:01..06)
  - ``motion_crawl``  (88 -> 23): 6 crawl performance skills (crawl:01..06)
  - ``getup_getdown`` (84 -> 23): 2 power skills (power:getup, power:getdown)
  - ``getup``         (100 -> 23): smooth prone -> crawl posture recovery
  - ``recovery``      (100 -> 23): smooth fallen -> prone posture recovery

Designed specifically for safe Stage 05 real-robot deployment:
  1. No surprise autonomous idle motions — all performances, power on/off, and
     recovery actions are explicitly triggered by operator (Web UI or Gamepad).
  2. Strict posture isolation: ``biped:*`` only in steady biped, ``crawl:*`` only in steady crawl.
  3. Immediate velocity / posture / E-STOP preemption with cosine S-curve blending.
  4. Shutdown enters damped limp prone (``is_shutdown_damped=True`` -> ``kp_scale=0.0``)
     without tripping hardware E-STOP, ready for B-button startup back to CRAWL.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from .bundle import BundleMeta, ExtendedControllerMeta
from .gating import GatedController, P_BIPED, P_QUAD
from .math_utils import projected_gravity
from .observations import RobotState
from .onnx_runner import OnnxPolicySession


@dataclass(frozen=True)
class SkillInfo:
    group: str
    index: int
    code: str
    name: str
    label_zh: str
    clip_steps: int
    ends_prone: bool = False


BIPED_SKILLS: tuple[SkillInfo, ...] = (
    SkillInfo("biped", 0, "biped:01", "stand_idle", "站立待机", 449, False),
    SkillInfo("biped", 1, "biped:02", "stand_happy", "开心晃动", 349, False),
    SkillInfo("biped", 2, "biped:03", "stand_curious", "好奇歪头", 374, False),
    SkillInfo("biped", 3, "biped:04", "stand_look_around", "左右张望", 499, False),
    SkillInfo("biped", 4, "biped:05", "stand_sway", "轻快摇摆", 499, False),
    SkillInfo("biped", 5, "biped:06", "stand_wave", "挥手打招呼", 349, False),
)

CRAWL_SKILLS: tuple[SkillInfo, ...] = (
    SkillInfo("crawl", 0, "crawl:01", "crawl_idle", "四足待机", 449, False),
    SkillInfo("crawl", 1, "crawl:02", "crawl_rhythm", "四足律动", 499, False),
    SkillInfo("crawl", 2, "crawl:03", "crawl_stretch", "四足伸懒腰", 699, False),
    SkillInfo("crawl", 3, "crawl:04", "crawl_to_prone", "四足趴下", 299, True),
    SkillInfo("crawl", 4, "crawl:05", "prone_idle", "趴卧休息", 599, True),
    SkillInfo("crawl", 5, "crawl:06", "prone_to_crawl", "趴卧撑起", 249, False),
)

GETUP_GETDOWN_SKILLS: tuple[SkillInfo, ...] = (
    SkillInfo("getup_getdown", 0, "power:getup", "getup", "开机起身", 225, False),
    SkillInfo("getup_getdown", 1, "power:getdown", "getdown", "关机趴下", 424, True),
)

SKILLS_BY_GROUP: dict[str, tuple[SkillInfo, ...]] = {
    "biped": BIPED_SKILLS,
    "crawl": CRAWL_SKILLS,
    "getup_getdown": GETUP_GETDOWN_SKILLS,
}

SKILL_BY_CODE: dict[str, SkillInfo] = {
    sk.code: sk for group in SKILLS_BY_GROUP.values() for sk in group
}

SKILL_BY_NAME: dict[str, SkillInfo] = {
    sk.name: sk for group in ("biped", "crawl") for sk in SKILLS_BY_GROUP[group]
}


def resolve_skill(spec: str) -> SkillInfo | None:
    key = str(spec or "").strip().lower()
    if not key:
        return None
    if key in SKILL_BY_CODE:
        return SKILL_BY_CODE[key]
    if key in SKILL_BY_NAME:
        return SKILL_BY_NAME[key]
    return None


def _cosine_blend(blend_from: np.ndarray, target: np.ndarray, step: int, steps: int) -> np.ndarray:
    if steps <= 0:
        return target
    s = min(max(step, 0), steps) / steps
    w = 0.5 * (1.0 - math.cos(math.pi * s))
    return ((1.0 - w) * blend_from + w * target).astype(np.float32)


class DistilledMotionOnnxController:
    """Pure-NumPy distilled multi-skill controller (88->23 for 6 skills, 84->23 for 2 skills)."""

    def __init__(self, meta: ExtendedControllerMeta) -> None:
        self.meta = meta
        self.group = meta.group
        self.skills = SKILLS_BY_GROUP[self.group]
        self._session = OnnxPolicySession(meta.onnx_path, expected_action_dim=meta.action_dim)
        # Warm up CPU session
        self._session(np.zeros(self._session.obs_dim, dtype=np.float32))
        if self._session.obs_dim != meta.obs_dim:
            raise RuntimeError(
                f"{meta.name}: ONNX obs_dim={self._session.obs_dim} != meta={meta.obs_dim}"
            )
        self._skill_idx = 0
        self._step = 0
        self._last_abs_target = np.zeros(meta.action_dim, dtype=np.float32)

    @property
    def active_skill(self) -> SkillInfo:
        return self.skills[self._skill_idx]

    @property
    def finished(self) -> bool:
        return self._step >= self.active_skill.clip_steps

    @property
    def progress(self) -> float:
        return min(max(self._step / max(self.active_skill.clip_steps - 1, 1), 0.0), 1.0)

    def start(self, skill_idx: int, current_q: np.ndarray) -> SkillInfo:
        if not 0 <= skill_idx < len(self.skills):
            raise ValueError(f"无效技能编号 {skill_idx} (group={self.group})")
        self._skill_idx = int(skill_idx)
        self._step = 0
        self._last_abs_target = np.asarray(current_q, dtype=np.float32).copy()
        return self.active_skill

    def step(self, state: RobotState) -> np.ndarray:
        skill = self.active_skill
        p = min(max(self._step / max(skill.clip_steps - 1, 1), 0.0), 1.0)
        one_hot = np.zeros(len(self.skills), dtype=np.float32)
        one_hot[self._skill_idx] = 1.0
        two_pi = 2.0 * math.pi
        phase_enc = np.array(
            [
                p,
                math.sin(two_pi * p),
                math.cos(two_pi * p),
                math.sin(2.0 * two_pi * p),
                math.cos(2.0 * two_pi * p),
                math.sin(4.0 * two_pi * p),
                math.cos(4.0 * two_pi * p),
            ],
            dtype=np.float32,
        )
        obs = np.concatenate(
            [
                one_hot,
                phase_enc,
                np.asarray(state.projected_gravity_b, dtype=np.float32),
                np.asarray(state.imu_ang_vel_b, dtype=np.float32),
                np.asarray(state.joint_pos, dtype=np.float32),
                np.asarray(state.joint_vel, dtype=np.float32),
                self._last_abs_target,
            ]
        ).astype(np.float32)
        target = self._session(obs).astype(np.float32)
        if state.joint_limits is not None and len(state.joint_limits) == len(target):
            target = np.clip(target, state.joint_limits[:, 0], state.joint_limits[:, 1]).astype(np.float32)
        self._last_abs_target = target.copy()
        self._step += 1
        return target


class SmoothPostureOnnxController:
    """Pure-NumPy 100->23 smooth posture controller (recovery & getup) with EMA + slew filter."""

    def __init__(self, meta: ExtendedControllerMeta, default_joint_pos: np.ndarray) -> None:
        self.meta = meta
        self.name = meta.name
        self.duration_s = float(meta.duration_s or 3.5)
        self.time_constant_s = float(meta.time_constant_s or 0.14)
        self.max_vel_rad_s = float(meta.max_vel_rad_s or 2.0)
        self._default = np.asarray(default_joint_pos, dtype=np.float32).copy()
        self._session = OnnxPolicySession(meta.onnx_path, expected_action_dim=meta.action_dim)
        self._session(np.zeros(self._session.obs_dim, dtype=np.float32))
        if self._session.obs_dim != meta.obs_dim:
            raise RuntimeError(
                f"{meta.name}: ONNX obs_dim={self._session.obs_dim} != meta={meta.obs_dim}"
            )
        self._filtered = self._default.copy()
        self._last_raw = np.zeros_like(self._default)
        self._elapsed_s = 0.0

    @property
    def elapsed_s(self) -> float:
        return self._elapsed_s

    @property
    def progress(self) -> float:
        return min(max(self._elapsed_s / max(self.duration_s, 1e-6), 0.0), 1.0)

    @property
    def finished(self) -> bool:
        return self._elapsed_s + 1e-9 >= self.duration_s

    def start(self, current_q: np.ndarray) -> None:
        self._filtered = np.asarray(current_q, dtype=np.float32).copy()
        self._last_raw.fill(0.0)
        self._elapsed_s = 0.0

    def step(self, state: RobotState, dt: float) -> np.ndarray:
        phase = min(max(self._elapsed_s / max(self.duration_s, 1e-6), 0.0), 1.0)
        is_hold = 1.0 if phase >= 1.0 else 0.0
        q = np.asarray(state.joint_pos, dtype=np.float32)
        qd = np.asarray(state.joint_vel, dtype=np.float32)
        obs = np.concatenate(
            [
                np.array([phase, is_hold], dtype=np.float32),
                np.asarray(state.projected_gravity_b, dtype=np.float32),
                np.asarray(state.imu_ang_vel_b, dtype=np.float32),
                q - self._default,
                qd,
                self._filtered - self._default,
                self._last_raw,
            ]
        ).astype(np.float32)
        raw = self._session(obs).astype(np.float32)
        self._last_raw = raw

        limits = np.asarray(state.joint_limits, dtype=np.float32)
        lo = limits[:, 0] + 0.005
        hi = limits[:, 1] - 0.005
        desired = np.clip(raw + self._default, lo, hi)
        alpha = 1.0 - math.exp(-dt / max(self.time_constant_s, 1e-6))
        ema = self._filtered + alpha * (desired - self._filtered)
        max_delta = self.max_vel_rad_s * dt
        self._filtered = np.clip(ema, self._filtered - max_delta, self._filtered + max_delta)
        self._filtered = np.clip(self._filtered, lo, hi).astype(np.float32)
        self._elapsed_s += dt
        return self._filtered.copy()


class ExtendedPolicyOrchestrator:
    """Drop-in wrapper around ``GatedController`` adding V5 extended ONNX skills."""

    def __init__(
        self,
        base: GatedController,
        bundle: BundleMeta,
        *,
        motion_enter_blend_steps: int = 15,
        motion_exit_blend_steps: int = 15,
        motion_preempt_blend_steps: int = 12,
        power_blend_steps: int = 15,
        velocity_preempt_eps: float = 0.02,
    ) -> None:
        self.base = base
        self.bundle = bundle
        self._motion_enter_blend_steps = int(motion_enter_blend_steps)
        self._motion_exit_blend_steps = int(motion_exit_blend_steps)
        self._motion_preempt_blend_steps = int(motion_preempt_blend_steps)
        self._power_blend_steps = int(power_blend_steps)
        self._velocity_preempt_eps = float(velocity_preempt_eps)

        self._motion_biped: DistilledMotionOnnxController | None = None
        self._motion_crawl: DistilledMotionOnnxController | None = None
        self._getup_getdown: DistilledMotionOnnxController | None = None
        self._getup: SmoothPostureOnnxController | None = None
        self._recovery: SmoothPostureOnnxController | None = None

        self._load_extended_models()

        # Override modes:
        # None | "motion_biped" | "motion_crawl" | "getdown" | "shutdown"
        #      | "startup_getup" | "recovery" | "prone_settle" | "getup"
        self._override: str | None = None
        self._pending_shutdown: bool = False
        self._shutdown_settle_s: float = 0.0
        self._prone_settle_s: float = 0.0
        self._prone_hold_target: np.ndarray | None = None
        self._active_skill: SkillInfo | None = None
        self._blend_from: np.ndarray | None = None
        self._blend_step: int = 0
        self._blend_total: int = 0
        self._last_applied: np.ndarray | None = None
        self._last_q_meas: np.ndarray | None = None
        self._last_proj_g: np.ndarray = np.array([0.0, 0.0, -1.0], dtype=np.float32)
        self._event_note: str = ""

    def _load_extended_models(self) -> None:
        ext = self.bundle.extended_controllers
        if not ext:
            return
        for key, meta in ext.items():
            if not meta.onnx_path.is_file():
                continue
            if meta.kind == "distilled_motion":
                ctrl = DistilledMotionOnnxController(meta)
                if key == "motion_biped":
                    self._motion_biped = ctrl
                elif key == "motion_crawl":
                    self._motion_crawl = ctrl
                elif key == "getup_getdown":
                    self._getup_getdown = ctrl
            elif meta.kind == "smooth_posture":
                init_key = meta.default_init_state or ("prone" if key == "recovery" else "crawl")
                if init_key in self.bundle.init_states:
                    default_pos = self.bundle.init_joint_pos_vec(init_key)
                else:
                    default_pos = self.bundle.controllers["crawl"].default_joint_pos
                ctrl_sp = SmoothPostureOnnxController(meta, default_pos)
                if key == "getup":
                    self._getup = ctrl_sp
                elif key == "recovery":
                    self._recovery = ctrl_sp

    # ------------------------------------------------------------------
    # Delegation & properties expected by DeployRuntime & SafetyPolicy
    # ------------------------------------------------------------------
    @property
    def has_extended_models(self) -> bool:
        return any(
            c is not None
            for c in (
                self._motion_biped,
                self._motion_crawl,
                self._getup_getdown,
                self._getup,
                self._recovery,
            )
        )

    @property
    def available_models(self) -> dict[str, bool]:
        return {
            "motion_biped": self._motion_biped is not None,
            "motion_crawl": self._motion_crawl is not None,
            "getup_getdown": self._getup_getdown is not None,
            "getup": self._getup is not None,
            "recovery": self._recovery is not None,
        }

    @property
    def sessions(self):
        return self.base.sessions

    @property
    def obs_builder(self):
        return self.base.obs_builder

    def __getattr__(self, name: str) -> Any:
        return getattr(self.base, name)

    @property
    def _start_posture(self) -> str:
        return self.base._start_posture

    @_start_posture.setter
    def _start_posture(self, val: str) -> None:
        self.base._start_posture = val

    @property
    def posture_state(self) -> float:
        return self.base.posture_state

    @property
    def posture_target(self) -> float:
        return self.base.posture_target

    @property
    def direction(self) -> str | None:
        return self.base.direction

    @property
    def _pending_request(self) -> str | None:
        return self.base._pending_request

    @property
    def active_mode(self) -> str:
        if self._override == "startup_getup":
            return "getup"
        if self._override == "prone_settle":
            return "prone"
        if self._override is not None:
            return self._override
        return self.base.active_mode

    @property
    def is_motion_active(self) -> bool:
        return self._override in ("motion_biped", "motion_crawl")

    @property
    def is_power_or_recovery_busy(self) -> bool:
        return (
            self._override in ("getdown", "startup_getup", "getup", "recovery", "prone_settle")
            or self._pending_shutdown
        )

    @property
    def is_shutdown_damped(self) -> bool:
        return self._override == "shutdown"

    @property
    def suppress_attitude_trip(self) -> bool:
        if self._override in ("getdown", "shutdown", "startup_getup", "getup", "recovery", "prone_settle"):
            return True
        if self._override == "motion_crawl" and self._active_skill is not None:
            # crawl_to_prone / prone_idle / prone_to_crawl legitimately pitch into prone posture
            if self._active_skill.index in (3, 4, 5):
                return True
        return False

    def reload_transitions_yaml(self, *, force: bool = False, announce: bool = True) -> bool:
        return self.base.reload_transitions_yaml(force=force, announce=announce)

    def store_previous_raw(self, applied: np.ndarray) -> None:
        self.base.store_previous_raw(applied)

    def request_posture(self, posture: str) -> None:
        if self._override in ("getdown", "shutdown", "startup_getup", "getup", "recovery", "prone_settle") or self._pending_shutdown:
            raise RuntimeError("当前处于开关机或恢复阶段，禁止切换站立姿态")
        if self._override in ("motion_biped", "motion_crawl"):
            self._exit_override_to_base(blend_steps=self._motion_preempt_blend_steps, note="姿态切换中止表演动作")
        self.base.request_posture(posture)

    def request_cancel(self) -> None:
        if self._override in ("motion_biped", "motion_crawl"):
            self._exit_override_to_base(blend_steps=self._motion_preempt_blend_steps, note="已中止表演动作")
            return
        self._pending_shutdown = False
        self.base.request_cancel()

    def reset(self) -> None:
        self.base.reset()
        self._override = None
        self._pending_shutdown = False
        self._shutdown_settle_s = 0.0
        self._prone_settle_s = 0.0
        self._prone_hold_target = None
        self._active_skill = None
        self._blend_from = None
        self._blend_step = 0
        self._blend_total = 0
        self._last_applied = None
        self._event_note = ""

    # ------------------------------------------------------------------
    # Extended skill / power / recovery triggers
    # ------------------------------------------------------------------
    def _begin_blend(self, steps: int) -> None:
        if steps > 0 and self._last_applied is not None:
            self._blend_from = self._last_applied.copy()
            self._blend_total = int(steps)
            self._blend_step = 0
        else:
            self._blend_from = None
            self._blend_total = 0
            self._blend_step = 0

    def _apply_blend(self, target: np.ndarray) -> np.ndarray:
        if self._blend_from is not None and self._blend_total > 0:
            self._blend_step += 1
            out = _cosine_blend(self._blend_from, target, self._blend_step, self._blend_total)
            if self._blend_step >= self._blend_total:
                self._blend_from = None
                self._blend_total = 0
                self._blend_step = 0
            return out
        return target

    def _sync_base_to_posture(self, posture: str, applied: np.ndarray) -> None:
        p = P_BIPED if posture == "biped" else P_QUAD
        self.base._slew.reset(p)
        self.base._direction = None
        self.base._pending_request = None
        self.base._brake.reset()
        self.base.obs_builder.hold_state.reset()
        self.base._last_applied = applied.copy()
        self.base.store_previous_raw(applied)

    def _exit_override_to_base(self, *, blend_steps: int, note: str, target_posture: str | None = None) -> None:
        self._override = None
        self._active_skill = None
        if target_posture is not None and self._last_applied is not None:
            self._sync_base_to_posture(target_posture, self._last_applied)
        elif self._last_applied is not None:
            self.base.store_previous_raw(self._last_applied)
        self._begin_blend(blend_steps)
        self._event_note = note

    def _seed_q(self) -> np.ndarray:
        if self._last_applied is not None:
            return self._last_applied.copy()
        if self._last_q_meas is not None:
            return self._last_q_meas.copy()
        key = "crawl" if self.base.posture_state < 0.5 else "biped"
        return self.bundle.controllers[key].default_joint_pos.copy()

    def request_motion(self, skill_spec: str, *, source: str = "上位机") -> SkillInfo:
        skill = resolve_skill(skill_spec)
        if skill is None or skill.group not in ("biped", "crawl"):
            raise ValueError(f"未知表演动作: {skill_spec!r}")
        if self.is_power_or_recovery_busy or self._override == "shutdown":
            raise RuntimeError("当前处于开关机或恢复状态，禁止触发表演动作")
        if self.base.direction is not None or self.base._pending_request is not None:
            raise RuntimeError("姿态过渡进行中，请等待稳定完成后再触发表演动作")

        steady = self.active_mode
        if skill.group == "biped":
            if steady not in ("biped", "motion_biped"):
                raise RuntimeError(f"姿态隔离：当前为 {steady}，禁止触发双足表演动作 {skill.code}")
            if self._motion_biped is None:
                raise RuntimeError(f"当前模型包 ({self.bundle.bundle_id}) 未包含双足表演模型 motion_biped")
            ctrl = self._motion_biped
        else:
            if steady not in ("crawl", "motion_crawl"):
                raise RuntimeError(f"姿态隔离：当前为 {steady}，禁止触发四足表演动作 {skill.code}")
            if self._motion_crawl is None:
                raise RuntimeError(f"当前模型包 ({self.bundle.bundle_id}) 未包含四足表演模型 motion_crawl")
            ctrl = self._motion_crawl

        seed_q = self._seed_q()
        ctrl.start(skill.index, seed_q)
        self._override = f"motion_{skill.group}"
        self._active_skill = skill
        self._begin_blend(self._motion_enter_blend_steps)
        self._event_note = f"{source}触发 {skill.code} {skill.label_zh}"
        return skill

    def cancel_motion(self, *, source: str = "手动") -> bool:
        if self._override not in ("motion_biped", "motion_crawl"):
            return False
        self._exit_override_to_base(
            blend_steps=self._motion_preempt_blend_steps,
            note=f"{source}中止表演动作，恢复稳态",
        )
        return True

    def request_shutdown(self, *, allow_down: bool = False, source: str = "B键") -> str:
        del allow_down
        if self._getup_getdown is None:
            raise RuntimeError(f"当前模型包 ({self.bundle.bundle_id}) 未包含开关机模型 getup_getdown")
        if self._override == "shutdown":
            return "shutdown"
        if self._override == "getdown" or self._pending_shutdown:
            raise RuntimeError("关机趴下进行中，请等待完成")
        if self._override in ("startup_getup", "getup", "recovery", "prone_settle"):
            raise RuntimeError("开机或倒地恢复进行中，请等待完成后再关机")
        if self.base.direction is not None or self.base._pending_request is not None:
            raise RuntimeError("姿态过渡进行中，请等待稳定后再关机")

        if self._override == "motion_biped" or (self._override is None and self.base.active_mode != "crawl"):
            raise RuntimeError("关机动作仅允许在四足状态下触发，请先按 X 切回四足后再按 B 关机")

        if self._override == "motion_crawl":
            self._exit_override_to_base(blend_steps=0, note=f"{source}关机中止四足表演")

        # Steady crawl -> start getdown directly
        seed_q = self._seed_q()
        skill = self._getup_getdown.start(1, seed_q)
        self._override = "getdown"
        self._active_skill = skill
        self._begin_blend(self._power_blend_steps)
        self._event_note = f"{source}关机：执行缓慢趴下 (power:getdown)"
        return "getdown"

    def request_startup(
        self,
        *,
        allow_recovery: bool = False,
        source: str = "B键",
        seed_q: np.ndarray | None = None,
        force_from_prone: bool = False,
    ) -> str:
        if self._getup_getdown is None and self._getup is None:
            raise RuntimeError(f"当前模型包 ({self.bundle.bundle_id}) 未包含开机起身模型")
        if self._override in ("startup_getup", "getup", "recovery", "prone_settle"):
            raise RuntimeError("开机起身或倒地恢复进行中，请等待完成")
        if self._override == "getdown" or self._pending_shutdown:
            raise RuntimeError("关机趴下进行中，请等待完成后再开机")
        if not force_from_prone and self._override != "shutdown":
            raise RuntimeError("机器人已处于开机运行态（四足态按 B 可执行关机）")

        q_seed = np.asarray(seed_q, dtype=np.float32).copy() if seed_q is not None else self._seed_q()
        self._last_applied = q_seed.copy()
        # Check if robot is roughly belly-down prone (proj_g_x > 0.35 and proj_g_z < 0.25)
        is_prone = force_from_prone or bool(self._last_proj_g[0] > 0.35 and self._last_proj_g[2] < 0.25)
        if not is_prone and allow_recovery and self._recovery is not None and self._getup is not None:
            self._recovery.start(q_seed)
            self._override = "recovery"
            self._active_skill = None
            self._begin_blend(self._power_blend_steps)
            self._event_note = f"{source}开机：机身非趴卧，先执行倒地恢复再起身"
            return "recovery"

        # Prefer SmoothPostureOnnxController getup.onnx (100->23): trained with wide prone
        # pose randomization + built-in EMA & 2.0 rad/s slew limiter (smooth from ±90° arm_pitch
        # and from natural getdown shutdown pose, with <5° first-frame jump).
        if self._getup is not None:
            self._getup.start(q_seed)
            self._override = "getup"
            self._active_skill = None
            self._begin_blend(0 if force_from_prone else self._power_blend_steps)
            self._event_note = f"{source}开机：执行平滑起身至四足 (getup)"
            return "getup"

        assert self._getup_getdown is not None
        skill = self._getup_getdown.start(0, q_seed)
        self._override = "startup_getup"
        self._active_skill = skill
        self._begin_blend(0 if force_from_prone else self._power_blend_steps)
        self._event_note = f"{source}开机：执行趴卧起身至四足 (power:getup)"
        return "startup_getup"

    def request_power_toggle(
        self,
        *,
        allow_down: bool = True,
        allow_recovery: bool = False,
        source: str = "B键",
    ) -> str:
        if self._override == "shutdown":
            return self.request_startup(allow_recovery=allow_recovery, source=source)
        return self.request_shutdown(allow_down=allow_down, source=source)

    def request_recovery(self, *, source: str = "上位机") -> str:
        if self._recovery is None or self._getup is None:
            raise RuntimeError(f"当前模型包 ({self.bundle.bundle_id}) 未包含倒地恢复模型 (recovery/getup)")
        if self._override in ("recovery", "prone_settle", "getup", "startup_getup"):
            raise RuntimeError("倒地恢复或起身进行中，请等待完成")
        self._pending_shutdown = False
        seed_q = self._seed_q()
        self._recovery.start(seed_q)
        self._override = "recovery"
        self._active_skill = None
        self._begin_blend(self._power_blend_steps)
        self._event_note = f"{source}触发倒地恢复 (recovery → getup → crawl)"
        return "recovery"

    # ------------------------------------------------------------------
    # Main 50 Hz policy step
    # ------------------------------------------------------------------
    def step(self, state: RobotState, command_b: np.ndarray, safety: Any = None) -> tuple[np.ndarray, bool]:
        dt = self.bundle.step_dt
        self._last_q_meas = np.asarray(state.joint_pos, dtype=np.float32).copy()
        self._last_proj_g = np.asarray(state.projected_gravity_b, dtype=np.float32).copy()
        cmd = np.asarray(command_b, dtype=np.float32)

        # 1) SHUTDOWN damped idle: hold current q at Kp=0 (handled by SafetyPolicy via is_shutdown_damped)
        if self._override == "shutdown":
            q_now = self._last_q_meas.copy()
            self._last_applied = q_now
            self.base.store_previous_raw(q_now)
            return q_now, True

        # 2) Pending shutdown (transitioning biped -> crawl before running getdown)
        if self._pending_shutdown:
            zero_cmd = np.zeros(3, dtype=np.float32)
            action, _zt = self.base.step(state, zero_cmd, safety)
            action = self._apply_blend(action)
            self._last_applied = action.copy()
            if self.base.direction is None and self.base._pending_request is None and self.base.active_mode == "crawl":
                self._shutdown_settle_s += dt
                if self._shutdown_settle_s >= 0.30:
                    self._pending_shutdown = False
                    self._shutdown_settle_s = 0.0
                    assert self._getup_getdown is not None
                    skill = self._getup_getdown.start(1, action)
                    self._override = "getdown"
                    self._active_skill = skill
                    self._begin_blend(self._power_blend_steps)
                    self._event_note = "已切至四足，开始缓慢趴下关机 (power:getdown)"
            else:
                self._shutdown_settle_s = 0.0
            return action, True

        # 3) Distilled performance motions (motion_biped / motion_crawl)
        if self._override in ("motion_biped", "motion_crawl"):
            # Preempt immediately if operator commands non-zero velocity
            if float(np.max(np.abs(cmd))) > self._velocity_preempt_eps:
                self._exit_override_to_base(
                    blend_steps=self._motion_preempt_blend_steps,
                    note="收到速度指令，立即切回稳态行走",
                )
                action, zero_twist = self.base.step(state, cmd, safety)
                action = self._apply_blend(action)
                self._last_applied = action.copy()
                self.base.store_previous_raw(action)
                return action, zero_twist

            ctrl = self._motion_biped if self._override == "motion_biped" else self._motion_crawl
            assert ctrl is not None
            raw_target = ctrl.step(state)
            action = self._apply_blend(raw_target)
            self._last_applied = action.copy()
            self.base.store_previous_raw(action)
            if ctrl.finished:
                sk = ctrl.active_skill
                posture = "biped" if self._override == "motion_biped" else "crawl"
                self._exit_override_to_base(
                    blend_steps=self._motion_exit_blend_steps,
                    note=f"表演完成: {sk.code} {sk.label_zh}",
                    target_posture=posture,
                )
            return action, True

        # 4) Shutdown getdown (crawl -> prone -> SHUTDOWN Kp=0)
        if self._override == "getdown":
            assert self._getup_getdown is not None
            raw_target = self._getup_getdown.step(state)
            action = self._apply_blend(raw_target)
            self._last_applied = action.copy()
            self.base.store_previous_raw(action)
            if self._getup_getdown.finished:
                self._override = "shutdown"
                self._active_skill = None
                self._event_note = "已关机趴卧（Kp=0 柔和阻尼待机，按 B 键可开机起身）"
            return action, True

        # 5) Startup getup via distilled getup_getdown skill 0 (prone -> crawl)
        if self._override == "startup_getup":
            assert self._getup_getdown is not None
            raw_target = self._getup_getdown.step(state)
            action = self._apply_blend(raw_target)
            self._last_applied = action.copy()
            self.base.store_previous_raw(action)
            if self._getup_getdown.finished:
                self._exit_override_to_base(
                    blend_steps=self._power_blend_steps,
                    note="开机完成，已进入四足稳态 (CRAWL)",
                    target_posture="crawl",
                )
            return action, True

        # 6) Smooth recovery (fallen -> prone -> brief settle -> getup -> crawl)
        if self._override == "recovery":
            assert self._recovery is not None
            raw_target = self._recovery.step(state, dt)
            action = self._apply_blend(raw_target)
            self._last_applied = action.copy()
            self.base.store_previous_raw(action)
            if self._recovery.finished:
                self._override = "prone_settle"
                self._prone_settle_s = 0.0
                self._prone_hold_target = action.copy()
                self._event_note = "已翻正趴卧，稳定后开始起身 (getup)"
            return action, True

        if self._override == "prone_settle":
            action = (
                self._prone_hold_target.copy()
                if self._prone_hold_target is not None
                else self._last_q_meas.copy()
            )
            self._prone_settle_s += dt
            self._last_applied = action.copy()
            self.base.store_previous_raw(action)
            if self._prone_settle_s >= 0.40:
                assert self._getup is not None
                self._getup.start(action)
                self._override = "getup"
                self._begin_blend(self._power_blend_steps)
                self._event_note = "执行趴卧起身至四足 (getup)"
            return action, True

        if self._override == "getup":
            assert self._getup is not None
            raw_target = self._getup.step(state, dt)
            action = self._apply_blend(raw_target)
            self._last_applied = action.copy()
            self.base.store_previous_raw(action)
            if self._getup.finished:
                self._exit_override_to_base(
                    blend_steps=self._power_blend_steps,
                    note="倒地恢复完成，已进入四足稳态 (CRAWL)",
                    target_posture="crawl",
                )
            return action, True

        # 7) Default: 4-model base GatedController
        action, zero_twist = self.base.step(state, cmd, safety)
        action = self._apply_blend(action)
        self._last_applied = action.copy()
        self.base.store_previous_raw(action)
        return action, zero_twist

    def reference_gravity(self) -> np.ndarray:
        if self._override in ("getdown", "shutdown", "prone_settle", "recovery"):
            if "prone" in self.bundle.init_states:
                q_prone = np.asarray(self.bundle.init_states["prone"]["rot_wxyz"], dtype=np.float64)
                return projected_gravity(q_prone)
        if self._override in ("startup_getup", "getup", "motion_crawl"):
            q_crawl = np.asarray(self.bundle.init_states["crawl"]["rot_wxyz"], dtype=np.float64)
            return projected_gravity(q_crawl)
        if self._override == "motion_biped":
            return np.array([0.0, 0.0, -1.0], dtype=np.float64)
        return self.base.reference_gravity()

    def status_line(self) -> str:
        if self._override == "motion_biped" and self._motion_biped is not None:
            sk = self._motion_biped.active_skill
            return f"双足表演 {sk.code} {sk.label_zh} ({self._motion_biped.progress * 100:.0f}%)"
        if self._override == "motion_crawl" and self._motion_crawl is not None:
            sk = self._motion_crawl.active_skill
            return f"四足表演 {sk.code} {sk.label_zh} ({self._motion_crawl.progress * 100:.0f}%)"
        if self._override == "getdown" and self._getup_getdown is not None:
            return f"关机趴下 ({self._getup_getdown.progress * 100:.0f}%)"
        if self._override == "startup_getup" and self._getup_getdown is not None:
            return f"开机起身 ({self._getup_getdown.progress * 100:.0f}%)"
        if self._override == "recovery" and self._recovery is not None:
            return f"倒地恢复 ({self._recovery.progress * 100:.0f}%)"
        if self._override == "prone_settle":
            return "趴卧稳定中..."
        if self._override == "getup" and self._getup is not None:
            return f"平滑起身 ({self._getup.progress * 100:.0f}%)"
        if self._override == "shutdown":
            return "已关机待机 (Kp=0 · 按 B 键开机)"
        if self._pending_shutdown:
            return f"关机准备中 ({self.base.status_line()})"
        if self._event_note:
            return f"{self.base.status_line()} · {self._event_note}"
        return self.base.status_line()

    def status_dict(self) -> dict[str, Any]:
        progress = 0.0
        if self._override == "motion_biped" and self._motion_biped is not None:
            progress = self._motion_biped.progress
        elif self._override == "motion_crawl" and self._motion_crawl is not None:
            progress = self._motion_crawl.progress
        elif self._override in ("getdown", "startup_getup") and self._getup_getdown is not None:
            progress = self._getup_getdown.progress
        elif self._override == "recovery" and self._recovery is not None:
            progress = self._recovery.progress
        elif self._override == "getup" and self._getup is not None:
            progress = self._getup.progress
        return {
            "has_extended": self.has_extended_models,
            "available_models": self.available_models,
            "override": self._override,
            "active_mode": self.active_mode,
            "is_motion_active": self.is_motion_active,
            "is_shutdown_damped": self.is_shutdown_damped,
            "pending_shutdown": self._pending_shutdown,
            "active_skill_code": self._active_skill.code if self._active_skill else "",
            "active_skill_label": (
                f"{self._active_skill.code} {self._active_skill.label_zh}" if self._active_skill else ""
            ),
            "progress": round(float(progress), 3),
            "note": self._event_note,
        }


def skills_catalog_dict() -> dict[str, list[dict[str, Any]]]:
    return {
        group: [
            {
                "index": sk.index,
                "code": sk.code,
                "name": sk.name,
                "label_zh": sk.label_zh,
                "duration_s": round(sk.clip_steps / 50.0, 1),
                "ends_prone": sk.ends_prone,
            }
            for sk in skills
        ]
        for group, skills in (("biped", BIPED_SKILLS), ("crawl", CRAWL_SKILLS))
    }
