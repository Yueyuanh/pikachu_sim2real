"""Unified decoupled dual-frequency deployment runtime (`05-real-deploy`).

EXACT SAME runtime code drives:
  - L0 offline simulation (Digital Twin `deploy` mode or local MuJoCo)
  - L3 active verification (damping / single-axis micro-step / biped & crawl static standing)
  - L4 full real-robot ONNX deployment (4-model V3 gated controller + Gamepad + Blackbox + Twin mirror)

Threads:
  1. 50 Hz Policy Thread       : ObsAdapter -> policy_core.SafetyPolicy(GatedController)
  2. 200~500 Hz Control Thread : HardwareSnapshot -> Gamepad -> FSM -> SafetyArbiter -> TX -> Blackbox
  3. 100 Hz Watchdog Thread    : Independent heartbeat/disconnect/signal immediate disable guard
  4. 30 Hz Twin Mirror Thread  : Optional non-blocking mirror push to Digital Twin Viser 3D
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable

import numpy as np

from ._paths import bootstrap_paths

bootstrap_paths()

from dataclasses import replace
from policy_core.bundle import load_bundle  # noqa: E402
from policy_core.extended_orchestrator import (  # noqa: E402
    ExtendedPolicyOrchestrator,
    resolve_skill,
)
from policy_core.gamepad import (  # noqa: E402
    DEFAULT_GAMEPAD_CONFIG_PATH,
    GamepadCommandBackend,
    GamepadSnapshot,
    load_drive_mapping,
)
from policy_core.gating import GateConfig, GatedController  # noqa: E402
from policy_core.safety import SafetyPolicy  # noqa: E402

from fsm.safety_arbiter import SafetyArbiter  # noqa: E402
from fsm.state_machine import DeployState, DeployStateMachine  # noqa: E402
from fsm.watchdog import MultiChannelWatchdog  # noqa: E402
from telemetry.blackbox import BlackboxRecorder  # noqa: E402

from .field_validation import GamepadLinkMonitor
from .config import (  # noqa: E402
    DeployConfig,
    PostureVelocityLimits,
    VALID_DEPLOY_MODE_KEYS,
    clamp_posture_velocity_limits,
    default_gamepad_velocity_limits,
    get_deploy_mode_capabilities,
    load_deploy_config,
    save_gamepad_velocity_limits,
)
from .hardware_io import (  # noqa: E402
    HardwareSnapshot,
    LocalSimTransport,
    motor_state_confirmed,
    RealHardwareTransport,
    RobotHardwareInterface,
    TwinDeployTransport,
    push_twin_mirror_frame,
)
from .shadow_report import summarize_shadow
from .obs_adapter import ObsAdapter  # noqa: E402


class DeployRuntime:
    """Single source-of-truth deployment engine shared by L0 / L3 / L4, Web UI, and CLI."""

    def __init__(
        self,
        cfg: DeployConfig | None = None,
        *,
        transport: RobotHardwareInterface | None = None,
        target: str = "sim",
        twin_target: str | int = 8082,
        deploy_mode: str | None = None,
        servo_mode: str | None = None,
        torque_scale: float | None = None,
        enable_gamepad: bool = True,
        install_process_hooks: bool = True,
        mirror_twin: bool = False,
        head_backlash: bool = True,
        simulate_real_limits: bool = False,
        authorize_real: Callable[[str], None] | None = None,
    ) -> None:
        self.cfg = cfg or load_deploy_config()
        self.target = str(target)
        self.simulate_real_limits = simulate_real_limits and self.target != "real"
        self.twin_target = twin_target
        self.deploy_mode = str(deploy_mode or self.cfg.default_mode)
        self.servo_mode = str(servo_mode or self.cfg.default_servo_mode)
        init_scale = self.cfg.safety.initial_torque_scale if torque_scale is None else float(torque_scale)
        if self.target not in ("real", "sim", "twin") or init_scale != 1.0:
            raise ValueError("部署目标无效或策略缩放非 1.0，低刚度仅用于静态测试")
        self.torque_scale = init_scale
        self._authorize_real = authorize_real
        self.sim_suspended = False
        self._operator_ts = 0.0
        self._walk_until = 0.0
        self.micro_passed: set[str] = set()
        self._motors_may_be_enabled = False
        self._arming_started = 0.0
        self._arming_lock = threading.Lock()
        self._stop_count = 0
        self._stop_in_progress = 0
        self.disable_error = ""
        self.mirror_ok = False
        self.mirror_twin = bool(mirror_twin)
        self.enable_gamepad = bool(enable_gamepad)
        self.bypass_policy_guard = False
        self._last_soft_bypass_log_ts = 0.0
        self._last_servo_warn_ts = 0.0
        self._servo_disable_grace_until = 0.0

        if transport is not None:
            self.transport = transport
        elif self.target == "twin":
            self.transport = TwinDeployTransport(
                self.cfg, twin_target=self.twin_target, head_backlash=head_backlash
            )
        elif self.target == "real":
            self.transport = RealHardwareTransport(self.cfg)
        else:
            self.transport = LocalSimTransport(self.cfg, head_backlash=head_backlash)

        self.real_limits = self.transport.is_real_hardware or self.target == "real" or self.simulate_real_limits
        if self.servo_mode not in ("readonly", "hold_zero", "full") or self.deploy_mode not in VALID_DEPLOY_MODE_KEYS:
            raise ValueError("部署模式或舵机模式无效")

        # Load Stage 04 policy_core verbatim (100% parity with Sim2Sim + V5 extended 9-model orchestrator!)
        self.bundle = load_bundle(self.cfg.bundle_dir)
        self.obs_adapter = ObsAdapter(self.cfg)
        # Local/twin MuJoCo deploy rigs lock the two absent tail axes; real hardware controls all 3 servos.
        self._mask_tail = (not self.transport.is_real_hardware) and isinstance(
            self.transport, (LocalSimTransport, TwinDeployTransport)
        )
        base_gated = GatedController(
            self.bundle,
            GateConfig(
                up_playback_speed=1.0,
                slew_rate=0.25,
                endpoint_mix=0.10,
                endpoint_sharpness=2,
                zero_twist_in_interior=True,
                match_reference_duration=True,
                handoff_blend_steps=15,
            ),
            start_posture="biped",
            transitions_yaml=self.bundle.default_transitions_yaml,
        )
        self.gated = ExtendedPolicyOrchestrator(base_gated, self.bundle)
        self.safety_policy = SafetyPolicy(
            self.gated,
            joint_names=self.bundle.joint_names,
            effort_limits=self.cfg.effort_limits_policy,
            dt=self.bundle.step_dt,
            safety_yaml=self.bundle.default_safety_yaml,
            head_yaw_lock=(self.servo_mode == "hold_zero"),
        )

        self.fsm = DeployStateMachine(self.cfg)
        self.arbiter = SafetyArbiter(self.cfg)
        self.blackbox = BlackboxRecorder(
            self.cfg.recordings_dir,
            joint_names=self.bundle.joint_names,
            max_frames=self.cfg.ring_buffer_frames,
        )
        self.gamepad_velocity_limits: dict[str, PostureVelocityLimits] = (
            dict(self.cfg.gamepad_velocity_limits)
            if self.cfg.gamepad_velocity_limits
            else default_gamepad_velocity_limits(
                {k: tuple((float(a), float(b)) for a, b in v) for k, v in self.bundle.twist_ranges.items()},  # type: ignore[misc]
                biped_reverse_mps=self.cfg.biped_reverse_mps,
            )
        )
        if self.enable_gamepad:
            base_mapping, _ = load_drive_mapping(DEFAULT_GAMEPAD_CONFIG_PATH)
            # Explicit per-posture velocity ceilings (m/s, rad/s) + pure trapezoidal ramp (filter_alpha=1.0).
            init_ramp = self.gamepad_velocity_limits["biped"].ramp_seconds
            deploy_mapping = replace(
                base_mapping,
                fraction=1.0,
                turn_fraction=1.0,
                filter_alpha=1.0,
                ramp_seconds=init_ramp,
            )
            self.gamepad_backend = GamepadCommandBackend(
                mapping=deploy_mapping,
                config_path=DEFAULT_GAMEPAD_CONFIG_PATH,
            )
        else:
            self.gamepad_backend = None
        self.watchdog = MultiChannelWatchdog(
            self.cfg.safety,
            on_emergency_disable=self._handle_watchdog_estop,
            on_soft_trip=self._handle_watchdog_damping,
            is_armed_fn=lambda: self.fsm.state.is_armed or self._motors_may_be_enabled,
            arming_started_fn=lambda: self._arming_started,
            is_policy_active_fn=lambda: self.fsm.state == DeployState.RL_POLICY,
            install_process_hooks=install_process_hooks,
        )

        # Shared state guarded by lightweight lock
        self._lock = threading.RLock()
        self._policy_lock = threading.RLock()
        self._stop_evt = threading.Event()
        self._policy_thread: threading.Thread | None = None
        self._control_thread: threading.Thread | None = None
        self._mirror_thread: threading.Thread | None = None
        self._started = False

        self._latest_snapshot: HardwareSnapshot | None = None
        self._policy_target_q = self.cfg.default_biped_policy.copy()
        self._policy_kp_scale: float = 1.0
        self._policy_kd_scale: float = 1.0
        self._policy_step_index: int = 0
        self._policy_decimation: int = max(
            1, int(round(self.cfg.policy_dt / max(self.cfg.low_level_dt, 1e-6)))
        )
        self._policy_tick_counter: int = 0
        self._policy_hz_ticks: int = 0
        self._policy_hz_win_t: float = 0.0
        self._manual_cmd_vel = np.zeros(3, dtype=np.float32)
        self._active_cmd_vel = np.zeros(3, dtype=np.float32)
        self._gamepad_link = GamepadLinkMonitor(self.cfg.hardware_validation.get("gamepad_link"),
                                               self.cfg.safety.gamepad_timeout_ms)
        self._gamepad_link_ok = False
        self._last_gamepad_snap = GamepadSnapshot()
        self._last_gamepad_armed = False
        self._last_gamepad_active = False
        self._gp_prev_a: bool = False
        self._gp_a_pressed_at: float | None = None
        self._gp_a_armed_with_rb: bool = False
        self._gp_prev_y: bool = False
        self._gp_y_pressed_at: float | None = None
        self._gp_y_armed_with_rb: bool = False
        self._gp_prev_x: bool = False
        self._gp_x_ready: bool = False
        self._gp_prev_b: bool = False
        self._gp_b_ready: bool = False
        self._gp_prev_dpad: str | None = None
        self._gp_dpad_ready: bool = False
        self._gp_short_btn_max_s: float = 0.6
        self._last_q_target_sent = self.cfg.default_biped_policy.copy()
        self._last_command = np.zeros((len(self.cfg.policy_joints), 4), dtype=np.float32)
        self._last_estop_latency_ms: float | None = None
        self._control_hz_est: float = 0.0
        self._policy_hz_est: float = 0.0
        self._last_error: str = ""
        self._last_can_warn_ts: float = 0.0
        self._last_ctrl_exc_msg: str = ""
        self._last_ctrl_exc_log_ts: float = 0.0
        self._dm_policy_indices = [j.policy_idx for j in self.cfg.dm_joints]

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def open(self) -> HardwareSnapshot:
        if not self.transport.is_open:
            self.transport.open()
        snap = self.transport.read_snapshot()
        with self._lock:
            self._latest_snapshot = snap
            self._last_q_target_sent = snap.q_policy.copy()
        return snap

    def start_loops(self) -> None:
        if self._started:
            return
        self.open()
        self._stop_evt.clear()
        self._started = True
        now = time.monotonic()
        self.watchdog.kick_control(now)
        self.watchdog.kick_policy(now)
        self.watchdog.start()

        # Run 50 Hz RL policy synchronously inside the 200 Hz control loop every
        # `_policy_decimation` ticks (ONNX inference takes ~0.34 ms), eliminating
        # the ~10 ms asynchronous thread handoff lag.
        self._policy_thread = None
        self._policy_tick_counter = 0
        self._policy_hz_ticks = 0
        self._policy_hz_win_t = now
        self._control_thread = threading.Thread(
            target=self._control_loop, name="deploy-ctrl-ll", daemon=True
        )
        self._control_thread.start()
        if self.mirror_twin:
            self._ensure_mirror_thread()

    def _ensure_mirror_thread(self) -> None:
        if self._mirror_thread is not None and self._mirror_thread.is_alive():
            return
        self._mirror_thread = threading.Thread(
            target=self._mirror_loop, name="deploy-twin-mirror", daemon=True
        )
        self._mirror_thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self.transport.is_open:
            self.emergency_stop("运行目标断开")
        for thr in (self._control_thread, self._policy_thread, self._mirror_thread):
            if thr is not None:
                thr.join(timeout=1.5)
        self._control_thread = None
        self._policy_thread = None
        self._mirror_thread = None
        self._started = False
        self.watchdog.stop()
        try:
            self.blackbox.stop_and_flush(flush_reason="runtime_stop")
            if self.gamepad_backend is not None:
                self.gamepad_backend.close()
            self._gamepad_link.close()
        finally:
            self.transport.close()

    # ------------------------------------------------------------------
    # Safety callbacks (Defense #3)
    # ------------------------------------------------------------------
    def _handle_watchdog_estop(self, reason: str) -> None:
        self.emergency_stop(reason)

    def _handle_watchdog_damping(self, reason: str) -> None:
        if self.bypass_policy_guard:
            now = time.monotonic()
            if now - self._last_soft_bypass_log_ts >= 1.0:
                self._last_soft_bypass_log_ts = now
                self.blackbox.log_event("WARN", "watchdog", f"已忽略策略风控软保护: {reason}")
                self.blackbox.flush_software_log_async()
            return
        self.blackbox.log_event("WARN", "watchdog", f"soft_trip -> DAMPING_LATCHED: {reason}")
        with self._lock:
            self.fsm.trigger_damping_latched(reason)
        if self.cfg.auto_flush_on_estop:
            self.blackbox.request_flush(flush_reason="damping_latched")
        self.blackbox.flush_software_log_async()

    def emergency_stop(self, reason: str = "操作员触发紧急急停") -> float:
        """Immediate E-STOP: fires 3x 0xFD + servo torque OFF, measures latency in ms."""
        t0 = time.monotonic()
        with self._lock:
            self._stop_count += 1
            self._stop_in_progress += 1
            prev_state = self.fsm.state.value
            snap_cur = self._latest_snapshot
            self.fsm.trigger_estop(reason, now=t0)
            self._manual_cmd_vel[:] = 0.0
            self._active_cmd_vel[:] = 0.0
            self._gp_a_armed_with_rb = False
            self._gp_a_pressed_at = None
            self._gp_y_armed_with_rb = False
            self._gp_y_pressed_at = None
        extra: dict[str, Any] = {"prev_state": prev_state}
        if snap_cur is not None and snap_cur.dm_motors:
            top_ages = sorted(
                ((m.name, round(m.age_ms, 1), hex(m.err), round(m.t_mos, 1)) for m in snap_cur.dm_motors.values()),
                key=lambda x: x[1],
                reverse=True,
            )[:5]
            extra["dm_online"] = snap_cur.dm_online_count
            extra["top_dm_ages"] = top_ages
            extra["imu_age_ms"] = round(snap_cur.imu.age_ms, 1)
        self.blackbox.log_event("ERROR", "estop", reason, extra=extra)
        try:
            self.transport.emergency_disable_all(repeats=3)
            self.disable_error = ""
            self._motors_may_be_enabled = False
        except Exception as exc:
            self.disable_error = self._last_error = f"失能未确认，请立即使用物理急停！{exc}"
            self.blackbox.log_event("ERROR", "estop", self.disable_error, exc=exc)
        finally:
            with self._lock:
                self._stop_in_progress -= 1
        latency_ms = (time.monotonic() - t0) * 1000.0
        self._last_estop_latency_ms = None if self.disable_error else latency_ms
        self.blackbox.log_event("INFO", "estop", f"disable finished in {latency_ms:.2f} ms")
        if self.cfg.auto_flush_on_estop:
            try:
                self.blackbox.request_flush(flush_reason=f"estop: {reason[:40]}")
            except Exception as exc:
                self._last_error = self.disable_error or f"急停日志失败: {exc}"
                self.blackbox.log_event("ERROR", "blackbox", self._last_error, exc=exc)
        self.blackbox.flush_software_log_async()
        return latency_ms

    def clear_estop(self) -> None:
        """Release latched E-STOP back to read-only IDLE (does NOT enable motors)."""
        with self._lock:
            if self.fsm.state != DeployState.E_STOP or self._stop_in_progress or self.disable_error or self._arming_started:
                raise RuntimeError(self.disable_error or "仅在急停完成后可解除锁存")
            if self.transport.is_real_hardware:
                self.validate_feedback(self._latest_snapshot, require_disabled=True)
            if isinstance(self.transport, RealHardwareTransport):
                self.transport.release_inhibit()
            self.fsm.clear_estop_to_idle()
            self.arbiter.clear_trip()
            self.arbiter.reset_history()
            self.safety_policy.release_latch_for_recovery()
            self.watchdog.reset_latches()
            self._last_error = ""

    # ------------------------------------------------------------------
    # Operator controls (used by Web UI & CLI identically on sim/twin/real)
    # ------------------------------------------------------------------
    @property
    def latest_snapshot(self) -> HardwareSnapshot | None:
        return self._latest_snapshot

    def operator_heartbeat(self) -> None:
        self._operator_ts = time.monotonic()

    def validate_feedback(self, snap: HardwareSnapshot | None, *, require_disabled: bool = False) -> None:
        saf = self.cfg.safety
        if snap is None:
            raise RuntimeError("未收到传感器反馈")
        elapsed = (time.monotonic() - snap.timestamp_s) * 1000
        if (not 0 <= elapsed <= saf.can_timeout_ms or snap.dm_online_count != len(self.cfg.dm_joints)
                or not snap.dm_max_age_ms + elapsed <= saf.can_timeout_ms):
            worst = max(snap.dm_motors.values(), key=lambda m: m.age_ms, default=None)
            detail = f"online={snap.dm_online_count}/{len(self.cfg.dm_joints)}"
            if worst is not None:
                detail += f", worst={worst.name} age={worst.age_ms:.1f}ms, snap={elapsed:.1f}ms"
            raise RuntimeError(f"电机反馈缺失或过期 ({detail})")
        fault = self.arbiter.check_hardware_health(snap)
        if not require_disabled:
            fault = fault or self.arbiter.check_measured_limits(snap)
        if fault:
            raise RuntimeError(fault)
        if require_disabled and any(
            m.enabled or not motor_state_confirmed(m.err, self.cfg.by_name[m.name].tx_id, False)
            for m in snap.dm_motors.values()
        ):
            raise RuntimeError("电机尚未全部确认失能")
        # Servo bus warnings (115200 UART age / calibration / status) are logged as WARN only
        # so a transient UART hiccup never drops all 20 DM legs with a hard E-STOP.
        servo_issues = []
        if snap.servo_online_count != len(self.cfg.servo_joints):
            servo_issues.append(f"online={snap.servo_online_count}/{len(self.cfg.servo_joints)}")
        for s in snap.servos.values():
            if not s.online:
                servo_issues.append(f"{s.name}:离线")
            elif s.status:
                servo_issues.append(f"{s.name}:status=0x{s.status:02X}")
            elif not s.age_ms + elapsed <= saf.servo_timeout_ms:
                servo_issues.append(f"{s.name}:age={s.age_ms + elapsed:.1f}ms>{saf.servo_timeout_ms:.0f}ms")
        if servo_issues:
            now_warn = time.monotonic()
            if now_warn - self._last_servo_warn_ts >= 1.0:
                self._last_servo_warn_ts = now_warn
                self.blackbox.log_event("WARN", "servo", f"舵机告警（仅记录不急停）: {', '.join(servo_issues[:3])}")
        imu = snap.imu
        q = imu.quat_wxyz
        if (not imu.online or not imu.age_ms + elapsed <= saf.imu_timeout_ms
                or not abs(np.linalg.norm(q) - 1) <= saf.imu_quat_norm_tol
                or not all(np.isfinite(a).all() for a in (snap.q_policy, snap.dq_policy, imu.gyro_rad_s, imu.acc_m_s2))):
            raise RuntimeError("IMU 或关节数据无效、过期")
        if not self.bypass_policy_guard and not self.gated.suppress_attitude_trip:
            # Crawl & transition peaks on real hardware reach ~111° pitch; allow up to 125° outside biped-only.
            tilt_limit_deg = saf.max_tilt_deg if self.deploy_mode == "biped-only" else max(saf.max_tilt_deg, 125.0)
            if 1 - 2 * (q[1]**2 + q[2]**2) < math.cos(math.radians(tilt_limit_deg)):
                raise RuntimeError("机身倾角超限")

    def _guard_motion(self, action: str) -> int:
        generation = self._stop_count
        if self.fsm.state in (DeployState.E_STOP, DeployState.DAMPING_LATCHED) or self._stop_evt.is_set():
            raise RuntimeError("保护已锁存，请先排查原因并解除急停")
        if self.transport.is_real_hardware:
            if not self._started or self._authorize_real is None:
                raise RuntimeError("实机运动仅允许在现场工作台逐级确认")
            self._authorize_real(action)
            if action == "damping" and self.fsm.state != DeployState.IDLE:
                raise RuntimeError("实机请从 IDLE 进入纯阻尼，退出当前动作请使用急停")
            if self.torque_scale != 1.0:
                raise RuntimeError("策略仅允许原始增益")
            if time.monotonic() - self._operator_ts > 1:
                raise RuntimeError("现场页面心跳超时")
            self.validate_feedback(self._latest_snapshot, require_disabled=not self.fsm.state.is_armed)
            limits_error = self.arbiter.check_measured_limits(self._latest_snapshot)
            if limits_error:
                raise RuntimeError(limits_error)
            if action == "rl_policy":
                if not self._deadman_held() or not self.blackbox.healthy:
                    raise RuntimeError("请先开启健康日志，确认手柄链路实测配置并按住 RB")
                if self.fsm.stand_progress < 1 or self.fsm.pose_max_err_rad > self.fsm.pose_tol_rad:
                    raise RuntimeError(f"静态姿态尚未到位，最大误差 {math.degrees(self.fsm.pose_max_err_rad):.2f}°，要求 ≤ {math.degrees(self.fsm.pose_tol_rad):.1f}°")
        return generation

    def _deadman_held(self, *, allow_rt: bool = False) -> bool:
        gp = self._last_gamepad_snap
        return ((not self.transport.is_real_hardware or self._gamepad_link_ok)
                and gp.connected and len(gp.buttons) > 9 and gp.buttons[7]
                and not gp.buttons[8] and (allow_rt or not gp.buttons[9]))

    def _check_generation(self, generation: int) -> None:
        if generation != self._stop_count or self._stop_evt.is_set() or self.fsm.state in (
            DeployState.DAMPING_LATCHED, DeployState.E_STOP
        ):
            raise RuntimeError("急停已取消本次动作")

    def _enable(self, generation: int, names: list[str] | None = None, *, enable_servos: bool = False) -> None:
        if not self._arming_lock.acquire(blocking=False):
            raise RuntimeError("已有使能请求进行中")
        try:
            self._check_generation(generation)
            if not self.fsm.state.is_armed or names is not None or self.fsm.micro_step is not None:
                if isinstance(self.transport, RealHardwareTransport):
                    self.transport.prepare_enable(names)
                    self._check_generation(generation)
                self._arming_started = time.monotonic()
                self._motors_may_be_enabled = True
                self.transport.enable_motors(names)
            want_servo_torque = bool(enable_servos and self.servo_mode == "full" and names is None)
            if want_servo_torque:
                self._servo_disable_grace_until = time.monotonic() + 0.5
                self.transport.set_servo_torque(None, True)
            elif not self.transport.is_real_hardware:
                self.transport.set_servo_torque(None, False)
            self._check_generation(generation)
        except Exception:
            self.emergency_stop("使能中断或反馈异常")
            raise
        finally:
            self._arming_started = 0.0
            self._arming_lock.release()

    def set_servo_mode(self, mode: str) -> str:
        if mode not in ("readonly", "hold_zero", "full"):
            raise ValueError(f"Unsupported servo_mode: {mode!r}")
        if self.fsm.state.is_armed:
            raise RuntimeError("请先失能再切换舵机模式")
        with self._policy_lock:
            self.servo_mode = mode
            self.safety_policy.set_head_yaw_lock(mode == "hold_zero")
        if mode != "full":
            self.transport.set_servo_torque(None, False)
        return self.servo_mode

    def set_deploy_mode(self, mode: str) -> str:
        if mode not in VALID_DEPLOY_MODE_KEYS:
            raise ValueError(f"Unsupported deploy_mode: {mode!r}")
        if self.fsm.state.is_armed:
            raise RuntimeError("请先失能再切换部署模式")
        self.deploy_mode = mode
        return self.deploy_mode

    def set_manual_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        if self.transport.is_real_hardware:
            raise RuntimeError("实机首测参数已锁定，速度仅接受现场手柄")
        mode = self.gated.active_mode
        ranges = self.bundle.twist_ranges["crawl" if mode == "crawl" else "biped"]
        with self._lock:
            self._manual_cmd_vel[0] = float(np.clip(vx, ranges[0][0], ranges[0][1]))
            self._manual_cmd_vel[1] = float(np.clip(vy, ranges[1][0], ranges[1][1]))
            self._manual_cmd_vel[2] = float(np.clip(wz, ranges[2][0], ranges[2][1]))

    def walk_briefly(self, *, reverse: bool = False) -> None:
        with self._lock:
            if self.fsm.state != DeployState.RL_POLICY:
                raise RuntimeError("请先接入仿真策略")
            self.set_manual_cmd_vel(-0.2 if reverse else 0.2, 0.0, 0.0)
            self._walk_until = time.monotonic() + 1.0

    def set_mirror_twin(self, enabled: bool) -> bool:
        self.mirror_twin = bool(enabled)
        if self.mirror_twin and self._started:
            self._ensure_mirror_thread()
        return self.mirror_twin

    def set_bypass_policy_guard(self, enabled: bool) -> bool:
        flag = bool(enabled)
        with self._policy_lock, self._lock:
            self.bypass_policy_guard = flag
            self.safety_policy.set_enabled(not flag)
            if flag and self.safety_policy.monitor.latched:
                self.safety_policy.release_latch_for_recovery()
        self.blackbox.log_event(
            "WARN" if flag else "INFO",
            "safety",
            f"bypass_policy_guard={flag}（硬件红线始终生效：RB/LT 急停、err>=0x8、过温、CAN 断联、MIT 量程）",
        )
        self.blackbox.flush_software_log_async()
        return self.bypass_policy_guard

    def enter_damping(self) -> None:
        generation = self._guard_motion("damping")
        snap = self.open()
        if self.transport.is_real_hardware:
            self.validate_feedback(snap, require_disabled=True)
            limit_error = self.arbiter.check_measured_limits(snap)
            if limit_error:
                raise RuntimeError(limit_error)
        self._enable(generation)
        with self._lock:
            self._check_generation(generation)
            self.arbiter.clear_trip()
            self.arbiter.reset_history()
            self.watchdog.reset_latches()
            self.fsm.request_damping()
        self.blackbox.log_event("INFO", "fsm", "enter_damping")

    def enter_stand_up(
        self,
        *,
        pose_name: str = "biped",
        duration_s: float | None = None,
        auto_enter_rl: bool = False,
        pose_tol_deg: float = 5.0,
        static_test: bool = False,
        slow_pd_mode: bool = False,
    ) -> dict[str, Any]:
        generation = self._guard_motion("static_test" if static_test else "stand_up")
        if self.transport.is_real_hardware and pose_name in ("crawl", "crawl_clamped", "crawl_raw", "prone"):
            slow_pd_mode = True
        if static_test and auto_enter_rl:
            raise RuntimeError("吊装静态测试禁止自动接管")
        if self.transport.is_real_hardware:
            if auto_enter_rl:
                raise RuntimeError("实机禁止自动接管，请先缓慢进入静态姿态并确认后再手动切入 RL")
            if static_test and pose_name != "biped":
                raise RuntimeError("L3 吊装静态测试仅允许双足静态")
            if self.fsm.state not in (DeployState.DAMPING, DeployState.STAND_UP) or self.fsm.micro_step is not None:
                raise RuntimeError("请先进入纯阻尼")
            base_dur = (
                3.0 if (slow_pd_mode and pose_name == "prone")
                else (6.0 if slow_pd_mode else self.cfg.safety.stand_up_transition_s)
            )
            duration_s = max(base_dur, float(duration_s or 0.0))
            pose_tol_deg = 5.0
        elif slow_pd_mode:
            duration_s = max(3.0 if pose_name == "prone" else 6.0, float(duration_s or 0.0))
        overflows: list[dict[str, Any]] = []
        if pose_name == "biped":
            target = self.cfg.default_biped_policy.copy()
            sim_posture = "biped"
        elif pose_name in ("crawl", "crawl_clamped", "crawl_raw"):
            target, overflows = self.cfg.compute_crawl_pose()
            pose_name = "crawl"
            sim_posture = "crawl"
        elif pose_name == "prone":
            target, overflows = self.cfg.compute_prone_pose()
            pose_name = "prone"
            sim_posture = "prone"
        else:
            raise ValueError(f"Unknown pose_name: {pose_name!r}")

        if static_test:
            sim_posture += "_suspended"
        if not self.transport.is_real_hardware and not slow_pd_mode and (
            self.fsm.state in (DeployState.IDLE, DeployState.ZERO_CHECK, DeployState.E_STOP, DeployState.DAMPING_LATCHED)
            or self.fsm.pose_name != pose_name or static_test != self.sim_suspended
        ):
            snap = self.reset_simulation(sim_posture)
        elif slow_pd_mode and self._latest_snapshot is not None:
            # The control loop already samples CAN. Another open() would overwrite
            # the last transmitted target and contend with the active bus.
            snap = self._latest_snapshot
        else:
            snap = self.open()

        self._enable(generation, enable_servos=(self.servo_mode == "full"))
        with self._lock:
            self._check_generation(generation)
            start_q = snap.q_policy
            gains = None
            continuing = slow_pd_mode and self.fsm.state == DeployState.STAND_UP
            if slow_pd_mode:
                start_q = self._last_q_target_sent if continuing else self._latest_snapshot.q_policy
                gains = self._last_command[:, :2].copy()
                if self.fsm.state == DeployState.DAMPING:
                    gains[:, 0] = 0.0
                    gains[:, 1] = self.cfg.damping_kd_policy * (self.fsm.rt_damping_scale or 1.0)
                elif not continuing:
                    gains.fill(0.0)
            self.arbiter.clear_trip()
            if not continuing:
                self.arbiter.reset_history()
            self.watchdog.reset_latches()
            self.fsm.request_stand_up(
                start_q,
                target,
                initial_gains=gains,
                pose_name=pose_name,
                static_test=static_test,
                duration_s=duration_s,
                max_speed_deg_s=16.0 if pose_name == "prone" else 8.0,
                auto_enter_rl=auto_enter_rl,
                pose_tol_rad=math.radians(float(pose_tol_deg)),
            )
            eff_dur = self.fsm.stand_total_s
        self.blackbox.log_event(
            "INFO", "fsm",
            f"enter_stand_up pose={pose_name} dur={eff_dur:.1f}s slow_pd={slow_pd_mode} auto_rl={auto_enter_rl}",
        )
        return {
            "pose_name": pose_name,
            "duration_s": round(eff_dur, 1),
            "auto_enter_rl": bool(auto_enter_rl),
            "overflows": overflows,
        }

    def run_shadow_inference_eval(
        self,
        *,
        posture: str = "biped",
        duration_s: float = 2.0,
        sample_hz: float = 50.0,
    ) -> dict[str, Any]:
        """Run open-loop shadow ONNX inference on live hardware/sim snapshots WITHOUT sending RL commands.

        Safe to run in IDLE (disabled), DAMPING, or STAND_UP (holding static pose).
        Records the collected trace to an .npz file and returns a full per-joint & IMU audit report.
        """
        if posture not in ("biped", "crawl", "quad", "getup", "prone"):
            raise ValueError("请选择开机(Getup)、四足或双足姿态")
        if posture in ("getup", "prone"):
            posture_norm = "getup"
        elif posture in ("crawl", "quad"):
            posture_norm = "crawl"
        else:
            posture_norm = "biped"
        if posture_norm == "getup" and not (self.bundle.has_extended("getup_getdown") or self.bundle.has_extended("getup")):
            raise RuntimeError(f"当前模型包 ({self.bundle.bundle_id}) 未包含开机起身模型，请切换至 v0385_pace_v5_1_biped 或 v0385_pace_v5")
        initial_state = self.fsm.state
        if initial_state not in (DeployState.IDLE, DeployState.DAMPING, DeployState.STAND_UP) or self.fsm.micro_step:
            raise RuntimeError("仅在只读、纯阻尼或静态保持时可评估")
        if initial_state == DeployState.STAND_UP:
            expected_pose_match = (
                (posture_norm == "getup" and self.fsm.pose_name == "prone")
                or (posture_norm == "crawl" and self.fsm.pose_name.startswith("crawl"))
                or (posture_norm == "biped" and self.fsm.pose_name == "biped")
            )
            if self.fsm.stand_progress < 1 or not expected_pose_match:
                raise RuntimeError("请等待过渡完成，并选择与当前静态姿态一致的评估（平趴→Getup / 四足→四足 / 双足→双足）")
        if not math.isfinite(duration_s) or sample_hz != self.cfg.policy_freq_hz:
            raise ValueError("采样频率须与模型一致，时长须为有限值")
        start_posture = "quad" if posture_norm in ("crawl", "getup") else "biped"
        n_frames = max(10, min(500, int(round(float(duration_s) * float(sample_hz)))))
        dt = 1.0 / max(10.0, float(sample_hz))

        # Isolated policy copy so live runtime state is never mutated
        shadow_base = GatedController(
            self.bundle,
            GateConfig(match_reference_duration=True, handoff_blend_steps=15),
            start_posture=start_posture,
            transitions_yaml=self.bundle.default_transitions_yaml,
        )
        shadow_gated: Any = (
            ExtendedPolicyOrchestrator(shadow_base, self.bundle)
            if posture_norm == "getup"
            else shadow_base
        )
        shadow_safety = SafetyPolicy(
            shadow_gated,
            joint_names=self.bundle.joint_names,
            effort_limits=self.cfg.effort_limits_policy,
            dt=self.bundle.step_dt,
            safety_yaml=self.bundle.default_safety_yaml,
            head_yaw_lock=(self.servo_mode == "hold_zero"),
        )
        shadow_safety.restart()
        shadow_getup_armed = False

        q_real_arr: list[np.ndarray] = []
        dq_real_arr: list[np.ndarray] = []
        q_tgt_arr: list[np.ndarray] = []
        imu_q_arr: list[np.ndarray] = []
        imu_g_arr: list[np.ndarray] = []
        imu_a_arr: list[np.ndarray] = []
        t_arr: list[float] = []
        protected: list[bool] = []
        torque_arr: list[np.ndarray] = []
        stale_frames = 0
        previous_ts = None
        safety_reasons: list[str] = []
        imu_online_cnt = 0
        dm_online_cnt = 0

        t0 = time.monotonic()
        cmd_zero = np.zeros(3, dtype=np.float64)
        for i in range(n_frames):
            if self._stop_evt.is_set() or self.fsm.state != initial_state or self.fsm.micro_step:
                raise RuntimeError("状态变化，已中止影子采样")
            # The live control loop owns transport reads. Do not compete for its CAN lock.
            snap = self.latest_snapshot if self._started else self.transport.read_snapshot()
            if snap is None:
                raise RuntimeError("等待实时反馈")
            if self.transport.is_real_hardware:
                if ((self._started and not 0 <= (time.monotonic() - snap.timestamp_s) * 1000 <= self.cfg.safety.can_timeout_ms)
                        or (previous_ts is not None and snap.timestamp_s <= previous_ts)
                        or not 0 <= snap.dm_max_age_ms <= self.cfg.safety.can_timeout_ms
                        or not 0 <= snap.imu.age_ms <= self.cfg.safety.imu_timeout_ms
                        or any(not s.online or not s.calibrated or s.status
                               or (s.torque_enabled and (initial_state != DeployState.STAND_UP or self.servo_mode != "full"))
                               or not 0 <= s.age_ms <= self.cfg.safety.servo_timeout_ms
                               for s in snap.servos.values())
                        or snap.servo_online_count != len(self.cfg.servo_joints)):
                    stale_frames += 1
                previous_ts = snap.timestamp_s
            if not all(np.isfinite(v).all() for v in (snap.q_policy, snap.dq_policy, snap.tau_policy,
                    snap.imu.quat_wxyz, snap.imu.gyro_rad_s, snap.imu.acc_m_s2)) or not (
                    abs(np.linalg.norm(snap.imu.quat_wxyz) - 1) <= self.cfg.safety.imu_quat_norm_tol):
                raise RuntimeError(f"第 {i + 1} 帧传感器数值或四元数异常，已中止影子评估")
            if posture_norm == "getup" and not shadow_getup_armed:
                shadow_gated.request_startup(
                    allow_recovery=False,
                    source="影子评估",
                    seed_q=snap.q_policy,
                    force_from_prone=True,
                )
                shadow_getup_armed = True
            active_default = self._neutral_reference_pose(shadow_gated)
            rstate = self.obs_adapter.build_robot_state(
                snap,
                step_index=i,
                servo_mode=self.servo_mode,
                active_default_pos=active_default,
                mask_unmounted_tail=self._mask_tail,
            )
            neutral = list(rstate.neutral_joint_indices)
            if neutral and shadow_safety.previous is not None:
                shadow_safety.previous[neutral] = active_default[neutral]
            target_q, kp_s, _kd_s, _zt = shadow_safety.step(rstate, cmd_zero)
            if neutral:
                active_default = self._neutral_reference_pose(shadow_gated)
                target_q = target_q.copy()
                target_q[neutral] = active_default[neutral]
                if shadow_safety.previous is not None:
                    shadow_safety.previous[neutral] = active_default[neutral]
                shadow_gated.store_previous_raw(target_q)

            if not np.isfinite(target_q).all():
                raise RuntimeError(f"第 {i + 1} 帧目标含无效数值")
            protected.append(bool(shadow_safety.monitor.latched or kp_s == 0.0))
            if protected[-1] and (i == 0 or not protected[-2]):
                monitor = shadow_safety.monitor
                joint = shadow_safety.worst_joint.get(monitor.rule_key, "")
                safety_reasons.append(f"第 {i + 1} 帧 {joint} {monitor.reason or '阻尼保护'}")
            torque_arr.append(snap.tau_policy.copy())
            if snap.imu.online:
                imu_online_cnt += 1
            if snap.dm_online_count == len(self.cfg.dm_joints):
                dm_online_cnt += 1

            q_real_arr.append(snap.q_policy.astype(np.float32).copy())
            dq_real_arr.append(snap.dq_policy.astype(np.float32).copy())
            q_tgt_arr.append(np.asarray(target_q, dtype=np.float32).copy())
            imu_q_arr.append(np.asarray(snap.imu.quat_wxyz, dtype=np.float32).copy())
            imu_g_arr.append(np.asarray(snap.imu.gyro_rad_s, dtype=np.float32).copy())
            imu_a_arr.append(np.asarray(snap.imu.acc_m_s2, dtype=np.float32).copy())
            t_arr.append(time.monotonic() - t0)

            next_t = t0 + (i + 1) * dt
            rem = next_t - time.monotonic()
            if rem > 0.001 and not self._stop_evt.is_set():
                time.sleep(min(rem, dt))

        q_real_m = np.stack(q_real_arr, axis=0)
        q_tgt_m = np.stack(q_tgt_arr, axis=0)
        imu_q_m = np.stack(imu_q_arr, axis=0)
        if posture_norm == "getup" and "prone" in self.bundle.init_states:
            from policy_core.math_utils import projected_gravity

            expected = projected_gravity(np.asarray(self.bundle.init_states["prone"]["rot_wxyz"], dtype=np.float64))
        else:
            expected = shadow_gated.reference_gravity()

        # Save shadow replay trace to recordings directory
        rec_dir = self.cfg.recordings_dir
        rec_dir.mkdir(parents=True, exist_ok=True)
        stamp_str = time.strftime("%Y%m%d_%H%M%S")
        fname = f"shadow_{posture_norm}_{stamp_str}_{time.time_ns() % 1_000_000_000:09d}.npz"
        save_path = rec_dir / fname
        np.savez_compressed(
            save_path,
            t_s=np.asarray(t_arr, dtype=np.float64),
            q_policy=q_real_m,
            dq_policy=np.stack(dq_real_arr, axis=0),
            q_target_shadow=q_tgt_m,
            tau_policy=np.stack(torque_arr),
            joint_names=self.bundle.joint_names,
            protected=np.array(protected),
            expected_gravity=expected,
            servo_mode=self.servo_mode,
            source=snap.source,
            safety_reasons=np.asarray(safety_reasons, dtype=str),
            imu_quat_wxyz=imu_q_m,
            imu_gyro_b=np.stack(imu_g_arr, axis=0),
            imu_acc_b=np.stack(imu_a_arr, axis=0),
            posture=posture_norm,
        )

        return summarize_shadow(
            self.cfg, posture=posture_norm, q=q_real_m, targets=q_tgt_m, quat=imu_q_m,
            expected=expected, protected=np.array(protected), reasons=safety_reasons,
            imu_online=imu_online_cnt, dm_online=dm_online_cnt, duration=t_arr[-1],
            filename=fname, stale_frames=stale_frames,
        )

    def enter_rl_policy(self, *, require_static_pose: bool = True, posture: str | None = None) -> dict[str, Any]:
        generation = self._guard_motion("rl_policy")
        if self.sim_suspended:
            raise RuntimeError("请退出 L3 吊装测试后在地面演练策略")
        if (require_static_pose or self.transport.is_real_hardware) and self.fsm.state != DeployState.STAND_UP:
            raise RuntimeError("请先进入「平趴状态（开机准备）」「四足静态」或「双足静态」使电机给力就位，再切入 RL 模型！")
        req = str(posture).lower() if posture else None
        is_crawl_pose = self.fsm.pose_name.startswith("crawl")
        is_prone_pose = self.fsm.pose_name == "prone"
        is_getup_flow = req in ("getup", "prone") or (req is None and is_prone_pose)
        if req in ("getup", "prone") and not is_prone_pose:
            raise RuntimeError("请先进入「平趴状态（开机准备）」，再执行开机动作 Getup")
        if req in ("crawl", "quad") and not is_crawl_pose:
            raise RuntimeError("请先进入「四足静态」，再切入四足 RL 模型")
        if req == "biped" and (is_crawl_pose or is_prone_pose):
            raise RuntimeError("请先进入「双足静态」，再切入双足 RL 模型")
        caps = get_deploy_mode_capabilities(self.deploy_mode)
        if is_getup_flow:
            if not caps.allow_power:
                raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 未开启开关机功能；请切换至「4. +开关机」或更高模式")
            if not (self.bundle.has_extended("getup_getdown") or self.bundle.has_extended("getup")):
                raise RuntimeError(f"当前模型包 ({self.bundle.bundle_id}) 未包含开机起身模型，请切换至 v0385_pace_v5_1_biped 或 v0385_pace_v5")
        elif is_crawl_pose and not caps.allow_crawl:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 禁止在四足静态下切入 RL 模型")
        elif not is_crawl_pose and not caps.allow_biped:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 禁止在双足静态下切入 RL 模型；请先进入四足静态或升级部署模式")
        with self._lock:
            snap = self._latest_snapshot
        if snap is None:
            snap = self.open()
        start_posture = "quad" if (is_crawl_pose or is_getup_flow) else "biped"
        ref_pose = (
            self.cfg.default_prone_policy
            if is_getup_flow
            else (self.cfg.default_crawl_policy if start_posture == "quad" else self.cfg.default_biped_policy)
        )
        # Crawl and getup have a cold-start transient, so use the configured blend.
        # Preserve the tested quick handoff for biped balance.
        dm_err = float(np.max(np.abs(snap.q_policy[self._dm_policy_indices] - ref_pose[self._dm_policy_indices])))
        near_static = (not is_getup_flow) and not (self.real_limits and is_crawl_pose) and dm_err < 0.18
        with self._policy_lock, self._lock:
            self._check_generation(generation)
            self.gated._start_posture = start_posture
            self.safety_policy.restart()
            if is_getup_flow:
                self.gated.request_startup(
                    allow_recovery=False,
                    source="开机接管",
                    seed_q=snap.q_policy,
                    force_from_prone=True,
                )
            self.arbiter.clear_trip()
            self.arbiter.reset_history()
            self.watchdog.reset_latches()
            self._policy_step_index = 0
            self._policy_tick_counter = 0
            self._policy_target_q = snap.q_policy.copy()
            self._policy_kp_scale = 1.0
            self._policy_kd_scale = 1.0
            self.fsm.request_rl_policy(
                snap.q_policy,
                blend_in_s=(0.04 if near_static else self.cfg.safety.rl_blend_in_s),
            )
        # Immediately compute first fresh ONNX action so tick 0 has active balance
        try:
            self.step_policy_once()
        except Exception as exc:
            self.blackbox.log_event("ERROR", "rl_policy", f"首次推理失败: {exc}", exc=exc)
            self.emergency_stop("首次推理失败")
            raise
        self._last_error = ""
        reported_posture = "getup" if is_getup_flow else start_posture
        self.blackbox.log_event(
            "INFO", "fsm",
            f"enter_rl_policy posture={reported_posture} mode={self.deploy_mode} servo={self.servo_mode}",
            extra={"blend_in_s": round(self.fsm._rl_blend_dur_s, 3), "pose_max_err_deg": round(math.degrees(self.fsm.pose_max_err_rad), 2)},
        )
        return {"start_posture": reported_posture}

    def refresh_gamepad(self) -> dict[str, Any]:
        if self.gamepad_backend is None:
            return {"connected": False, "error": "手柄模块未启用"}
        self.gamepad_backend.refresh()
        gp = self.gamepad_backend.poll_command(
            enabled=True, blocked=True, limits=[(-0.5, 0.5)] * 3, dt=0.02
        )
        with self._lock:
            self._last_gamepad_snap = gp.snapshot
        return {"connected": gp.snapshot.connected, "name": gp.snapshot.name, "error": gp.snapshot.error}

    def update_gamepad_tuning(
        self,
        *,
        deadzone: float | None = None,
        filter_alpha: float | None = None,
        ramp_seconds: float | None = None,
    ) -> dict[str, Any]:
        if self.gamepad_backend is None:
            return {}
        m = self.gamepad_backend.update_tuning(
            deadzone=deadzone,
            filter_alpha=filter_alpha,
            ramp_seconds=ramp_seconds,
        )
        return {"deadzone": m.deadzone, "filter_alpha": m.filter_alpha, "ramp_seconds": m.ramp_seconds}

    def get_gamepad_velocity_limits_dict(self) -> dict[str, Any]:
        tr = self.cfg.twist_ranges or {
            k: tuple((float(a), float(b)) for a, b in v) for k, v in self.bundle.twist_ranges.items()
        }
        return {
            "biped": self.gamepad_velocity_limits["biped"].to_dict(),
            "crawl": self.gamepad_velocity_limits["crawl"].to_dict(),
            "model_max": {
                k: {
                    "vx_fwd": round(float(tr[k][0][1]), 3),
                    "vx_rev": round(abs(float(tr[k][0][0])), 3),
                    "vy_max": round(min(abs(float(tr[k][1][0])), float(tr[k][1][1])), 3),
                    "wz_max": round(min(abs(float(tr[k][2][0])), float(tr[k][2][1])), 3),
                }
                for k in ("biped", "crawl")
            },
            "profile": "trapezoid",
            "config_path": str(self.cfg.gamepad_velocity_path),
        }

    def update_gamepad_velocity_limits(
        self,
        payload: dict[str, Any],
        *,
        save: bool = False,
        reset_defaults: bool = False,
    ) -> dict[str, Any]:
        if self.transport.is_real_hardware and self.fsm.state == DeployState.RL_POLICY:
            raise RuntimeError("策略运行时禁止更改手柄速度上限")
        tr = self.cfg.twist_ranges or {
            k: tuple((float(a), float(b)) for a, b in v) for k, v in self.bundle.twist_ranges.items()
        }
        if reset_defaults:
            updated = default_gamepad_velocity_limits(tr, biped_reverse_mps=self.cfg.biped_reverse_mps)
        else:
            updated = dict(self.gamepad_velocity_limits)
            for posture in ("biped", "crawl"):
                if posture in payload and isinstance(payload[posture], dict):
                    updated[posture] = clamp_posture_velocity_limits(
                        posture, payload[posture], tr, updated[posture]
                    )
        saved_path: Any = None
        if save:
            updated, saved_path = save_gamepad_velocity_limits(
                updated,
                tr,
                path=self.cfg.gamepad_velocity_path,
                biped_reverse_mps=self.cfg.biped_reverse_mps,
            )
        with self._lock:
            self.gamepad_velocity_limits = updated
            self.cfg.gamepad_velocity_limits = dict(updated)
            if self.gamepad_backend is not None and hasattr(self.gamepad_backend, "update_tuning"):
                mode_key = "crawl" if self.gated.active_mode == "crawl" else "biped"
                self.gamepad_backend.update_tuning(ramp_seconds=updated[mode_key].ramp_seconds)
        out = self.get_gamepad_velocity_limits_dict()
        out["saved"] = bool(save)
        if saved_path is not None:
            out["saved_path"] = str(saved_path)
        return out

    def request_posture_switch(self, posture: str) -> None:
        if posture not in ("quad", "biped"):
            raise ValueError("未知切换姿态")
        if self.gated.direction is not None or self.gated._pending_request is not None:
            raise RuntimeError("姿态过渡进行中，请等待稳定完成后再切换")
        caps = get_deploy_mode_capabilities(self.deploy_mode)
        if posture == "quad" and not caps.allow_down:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 未开启双足→四足姿态转换")
        if posture == "biped" and not caps.allow_up:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 未开启四足→双足姿态转换")
        with self._policy_lock:
            self.gated.request_posture(posture)
        self.blackbox.log_event("INFO", "fsm", f"request_posture_switch -> {posture} (from {self.gated.active_mode})")

    def toggle_posture_switch(self) -> str:
        """Auto-toggle between biped and quad based on current steady posture."""
        if self.gated.direction is not None or self.gated._pending_request is not None:
            raise RuntimeError("姿态过渡进行中，请等待稳定完成后再切换")
        cur = self.gated.active_mode
        if cur in ("getdown", "getup", "recovery", "shutdown", "prone"):
            raise RuntimeError("当前处于开关机或恢复状态，禁止切换站立姿态")
        target = "biped" if cur in ("crawl", "motion_crawl") else "quad"
        self.request_posture_switch(target)
        return target

    def trigger_motion(self, skill_spec: str, *, source: str = "上位机") -> dict[str, Any]:
        """Trigger a V5 distilled performance motion (strictly gated by incremental deploy_mode & posture)."""
        if self.fsm.state != DeployState.RL_POLICY:
            raise RuntimeError("请先接入 RL 策略后再触发表演动作")
        if self.safety_policy.monitor.latched:
            raise RuntimeError("策略风控锁存中，禁止触发表演动作")
        skill = resolve_skill(skill_spec)
        if skill is None or skill.group not in ("biped", "crawl"):
            raise ValueError(f"未知表演动作: {skill_spec!r}")
        caps = get_deploy_mode_capabilities(self.deploy_mode)
        if skill.group == "biped" and not caps.allow_motion_biped:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 未开启双足表演动作；请切换至「5. +四足双足表演动作」或更高模式")
        if skill.group == "crawl" and not caps.allow_motion_crawl:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 未开启四足表演动作；请切换至「5. +四足双足表演动作」或更高模式")
        with self._policy_lock, self._lock:
            self._manual_cmd_vel[:] = 0.0
            self._active_cmd_vel[:] = 0.0
            started = self.gated.request_motion(skill.code, source=source)
        self._last_error = ""
        self.blackbox.log_event("INFO", "motion", f"{source}触发表演动作 {started.code} ({started.label_zh})")
        return {"code": started.code, "name": started.name, "label_zh": started.label_zh, "group": started.group}

    def stop_motion(self, *, source: str = "上位机") -> bool:
        with self._policy_lock:
            stopped = self.gated.cancel_motion(source=source)
        if stopped:
            self.blackbox.log_event("INFO", "motion", f"{source}中止表演动作")
        return stopped

    def trigger_power(self, command: str = "toggle", *, source: str = "B键") -> dict[str, Any]:
        """Trigger power-on (from prone STAND_UP or SHUTDOWN -> getup -> crawl) or crawl-only power-off."""
        caps = get_deploy_mode_capabilities(self.deploy_mode)
        if not caps.allow_power:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 未开启开关机功能；请切换至「4. +开关机」或更高模式")
        cmd_norm = str(command or "toggle").strip().lower()
        # Allow power-on (startup) directly from STAND_UP prone ready pose!
        if self.fsm.state == DeployState.STAND_UP:
            if cmd_norm in ("toggle", "startup"):
                if self.fsm.pose_name != "prone":
                    raise RuntimeError("当前未处于「平趴状态（开机准备）」，请先进入平趴静态到位后再执行开机")
                self.enter_rl_policy(require_static_pose=True, posture="getup")
                self.blackbox.log_event("INFO", "power", f"{source}平趴开机接管 -> startup_getup (完成后自动进入四足)")
                return {"command": "startup", "phase": "startup_getup"}
            raise RuntimeError("机器人尚未开机，无需关机")
        if self.fsm.state != DeployState.RL_POLICY:
            raise RuntimeError("请先进入「平趴状态（开机准备）」到位，或接入四足 RL 策略后再执行开关机")
        if self.safety_policy.monitor.latched:
            raise RuntimeError("策略风控锁存中，请先处理保护后再执行开关机")
        with self._policy_lock, self._lock:
            self._manual_cmd_vel[:] = 0.0
            self._active_cmd_vel[:] = 0.0
            if self.gamepad_backend is not None:
                self.gamepad_backend.reset()
            if cmd_norm == "shutdown":
                phase = self.gated.request_shutdown(allow_down=False, source=source)
            elif cmd_norm == "startup":
                phase = self.gated.request_startup(allow_recovery=caps.allow_recovery, source=source)
            elif cmd_norm == "toggle":
                phase = self.gated.request_power_toggle(
                    allow_down=False,
                    allow_recovery=caps.allow_recovery,
                    source=source,
                )
            else:
                raise ValueError(f"未知开关机指令: {command!r}")
        self._last_error = ""
        self.blackbox.log_event("INFO", "power", f"{source}开关机动作 ({cmd_norm}) -> {phase}")
        return {"command": cmd_norm, "phase": phase}

    def toggle_power(self, *, source: str = "B键") -> dict[str, Any]:
        return self.trigger_power("toggle", source=source)

    def trigger_recovery(self, *, source: str = "上位机") -> dict[str, Any]:
        """Trigger V5 fall recovery (recovery -> getup -> crawl), gated by incremental deploy_mode."""
        if self.fsm.state != DeployState.RL_POLICY:
            raise RuntimeError("请先接入 RL 策略后再执行倒地恢复")
        caps = get_deploy_mode_capabilities(self.deploy_mode)
        if not caps.allow_recovery:
            raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 未开启倒地恢复功能；请切换至「6. +倒地恢复」或「7. 全量」")
        with self._policy_lock, self._lock:
            self._manual_cmd_vel[:] = 0.0
            self._active_cmd_vel[:] = 0.0
            if self.gamepad_backend is not None:
                self.gamepad_backend.reset()
            if self.safety_policy.monitor.latched:
                self.safety_policy.release_latch_for_recovery()
            phase = self.gated.request_recovery(source=source)
        self._last_error = ""
        self.blackbox.log_event("INFO", "recovery", f"{source}触发倒地恢复 -> {phase}")
        return {"phase": phase}

    def start_micro_step(self, joint_name: str) -> dict[str, Any]:
        j = self.cfg.by_name.get(joint_name)
        if j is None or not j.is_dm_motor:
            raise ValueError(f"仅支持达妙电机执行 L3 单轴微动: {joint_name}")
        generation = self._guard_motion("micro_step")
        if self.fsm.state != DeployState.IDLE:
            raise RuntimeError("微动请从 IDLE 开始")
        snap = self.open()
        if self.transport.is_real_hardware:
            self.validate_feedback(snap, require_disabled=True)
        amp = math.radians(self.cfg.safety.micro_step_amp_deg)
        lo, hi = j.soft_limit_rad
        if not lo + amp <= snap.q_policy[j.policy_idx] <= hi - amp:
            raise RuntimeError("微动余量不足，请在无力矩时调整至安全范围")
        self.micro_passed.discard(joint_name)
        self._enable(generation, [joint_name])
        with self._lock:
            self._check_generation(generation)
            self.arbiter.clear_trip()
            self.arbiter.reset_history()
            self.watchdog.reset_latches()
            task = self.fsm.start_micro_step(joint_name, float(snap.q_policy[j.policy_idx]))
        return {"joint_name": task.joint_name, "amp_deg": math.degrees(task.amp_rad), "duration_s": task.duration_s}

    def reset_simulation(self, posture: str = "biped") -> HardwareSnapshot:
        if self.transport.is_real_hardware:
            raise RuntimeError("实机首测参数已锁定，速度仅接受现场手柄")
        generation = self._guard_motion("reset_sim")
        snap = self.transport.reset_sim(posture)
        with self._policy_lock, self._lock:
            self._check_generation(generation)
            self._latest_snapshot = snap
            self.sim_suspended = posture.endswith("_suspended")
            self._last_q_target_sent = snap.q_policy.copy()
            self._manual_cmd_vel[:] = 0.0
            self._active_cmd_vel[:] = 0.0
            self._policy_step_index = 0
            self.safety_policy.restart()
            self.arbiter.clear_trip()
            self.arbiter.reset_history()
            self.fsm.clear_estop_to_idle()
            self.watchdog.reset_latches()
        return snap

    # ------------------------------------------------------------------
    # Deterministic single-step (for headless tests & offline verification)
    # ------------------------------------------------------------------
    def step_policy_once(
        self,
        *,
        snap_override: HardwareSnapshot | None = None,
        cmd_override: np.ndarray | None = None,
    ) -> tuple[np.ndarray, float, float]:
        with self._policy_lock:
            return self._step_policy(snap_override=snap_override, cmd_override=cmd_override)

    def _neutral_reference_pose(self, gated_ctrl: Any) -> np.ndarray:
        mode = gated_ctrl.active_mode
        if mode == "transition_down":
            player = gated_ctrl.obs_builder.motion_down
            return player.joint_pos[player.frame]
        if mode == "transition_up":
            player = gated_ctrl.obs_builder.motion_up
            return player.joint_pos[player.frame]
        if mode in self.bundle.controllers:
            return self.bundle.controllers[mode].default_joint_pos
        if mode == "motion_biped":
            return self.bundle.controllers["biped"].default_joint_pos
        if mode in ("motion_crawl", "getup"):
            return self.bundle.controllers["crawl"].default_joint_pos
        if mode in ("getdown", "recovery", "prone", "shutdown") and "prone" in self.bundle.init_states:
            return self.bundle.init_joint_pos_vec("prone")
        return self.bundle.controllers["crawl"].default_joint_pos

    def _step_policy(
        self,
        *,
        snap_override: HardwareSnapshot | None = None,
        cmd_override: np.ndarray | None = None,
    ) -> tuple[np.ndarray, float, float]:
        with self._lock:
            snap = snap_override if snap_override is not None else self._latest_snapshot
            cmd = (
                np.asarray(cmd_override, dtype=np.float32).copy()
                if cmd_override is not None
                else self._active_cmd_vel.copy()
            )
            idx = self._policy_step_index
        if snap is None:
            snap = self.open()
        active_default = self._neutral_reference_pose(self.gated)
        rstate = self.obs_adapter.build_robot_state(
            snap,
            step_index=idx,
            servo_mode=self.servo_mode,
            active_default_pos=active_default,
            mask_unmounted_tail=self._mask_tail,
        )
        neutral = list(rstate.neutral_joint_indices)
        if neutral and self.safety_policy.previous is not None:
            self.safety_policy.previous[neutral] = active_default[neutral]
        target_q, kp_s, kd_s, zero_twist = self.safety_policy.step(rstate, cmd)
        if neutral:
            # Gating can change the active controller during this very inference.
            active_default = self._neutral_reference_pose(self.gated)
            target_q = target_q.copy()
            target_q[neutral] = active_default[neutral]
            if self.safety_policy.previous is not None:
                self.safety_policy.previous[neutral] = active_default[neutral]
            self.gated.store_previous_raw(target_q)
        with self._lock:
            self._policy_target_q = target_q.copy()
            self._policy_kp_scale = float(kp_s)
            self._policy_kd_scale = float(kd_s)
            self._policy_step_index += 1
            if zero_twist:
                self._active_cmd_vel[:] = 0.0
                self._manual_cmd_vel[:] = 0.0
        self.watchdog.kick_policy()
        return target_q, kp_s, kd_s

    def _trip(self, reason: str, snap: HardwareSnapshot) -> HardwareSnapshot:
        self.emergency_stop(reason)
        return snap

    def _poll_rb_short_button(
        self,
        snap: GamepadSnapshot,
        now: float,
        *,
        button_idx: int,
        prev_attr: str,
        pressed_at_attr: str,
        armed_attr: str,
    ) -> bool:
        """Return True on short button release while RB is continuously held (press RB first, then short-press button)."""
        if not snap.connected or len(snap.buttons) <= max(9, button_idx):
            setattr(self, prev_attr, False)
            setattr(self, pressed_at_attr, None)
            setattr(self, armed_attr, False)
            return False
        btn_now = bool(snap.buttons[button_idx])
        btn_prev = bool(getattr(self, prev_attr))
        rb_ok = bool(snap.buttons[7] and not snap.buttons[8] and not snap.buttons[9])
        triggered = False
        if btn_now and not btn_prev:
            setattr(self, armed_attr, rb_ok)
            setattr(self, pressed_at_attr, now if rb_ok else None)
        elif btn_now:
            if not rb_ok:
                setattr(self, armed_attr, False)
                setattr(self, pressed_at_attr, None)
        elif btn_prev:
            pressed_at = getattr(self, pressed_at_attr)
            if (
                getattr(self, armed_attr)
                and rb_ok
                and pressed_at is not None
                and 0.0 <= (now - pressed_at) <= self._gp_short_btn_max_s
            ):
                triggered = True
            setattr(self, armed_attr, False)
            setattr(self, pressed_at_attr, None)
        setattr(self, prev_attr, btn_now)
        return triggered

    def _poll_x_posture_toggle(self, snap: GamepadSnapshot) -> bool:
        """Return True on X (buttons[3]) rising edge after X has been observed released once."""
        if not snap.connected or len(snap.buttons) <= 9:
            self._gp_prev_x = False
            self._gp_x_ready = False
            return False
        x_now = bool(snap.buttons[3])
        if not self._gp_x_ready:
            if not x_now:
                self._gp_x_ready = True
            self._gp_prev_x = x_now
            return False
        triggered = bool(x_now and not self._gp_prev_x and not snap.buttons[8] and not snap.buttons[9])
        self._gp_prev_x = x_now
        return triggered

    def _poll_b_power_toggle(self, snap: GamepadSnapshot) -> bool:
        """Return True on B (buttons[1]) rising edge after B has been observed released once."""
        if not snap.connected or len(snap.buttons) <= 9:
            self._gp_prev_b = False
            self._gp_b_ready = False
            return False
        b_now = bool(snap.buttons[1])
        if not self._gp_b_ready:
            if not b_now:
                self._gp_b_ready = True
            self._gp_prev_b = b_now
            return False
        triggered = bool(b_now and not self._gp_prev_b and not snap.buttons[8] and not snap.buttons[9])
        self._gp_prev_b = b_now
        return triggered

    def _read_dpad_direction(self, snap: GamepadSnapshot) -> str | None:
        """Decode D-pad (hat axes, NOT analog joysticks) into 'up'|'down'|'left'|'right'|None."""
        if not snap.connected:
            return None
        b = self.cfg.gamepad_motion_bindings
        if max(b.dpad_x_axis, b.dpad_y_axis) >= len(snap.axes):
            return None
        x = float(snap.axes[b.dpad_x_axis])
        y = float(snap.axes[b.dpad_y_axis])
        th = float(b.dpad_threshold)
        if y < -th:
            return "up"
        if y > th:
            return "down"
        if x < -th:
            return "left"
        if x > th:
            return "right"
        return None

    def _poll_dpad_direction(self, snap: GamepadSnapshot) -> str | None:
        """Return D-pad direction once on rising edge from neutral (never fires while LT/RT held)."""
        if not snap.connected or len(snap.buttons) <= 9:
            self._gp_prev_dpad = None
            self._gp_dpad_ready = False
            return None
        cur = self._read_dpad_direction(snap)
        if not self._gp_dpad_ready:
            if cur is None:
                self._gp_dpad_ready = True
            self._gp_prev_dpad = cur
            return None
        triggered = (
            cur
            if (cur is not None and self._gp_prev_dpad is None and not snap.buttons[8] and not snap.buttons[9])
            else None
        )
        self._gp_prev_dpad = cur
        return triggered

    def _try_enter_rl_from_gamepad(self, posture: str) -> bool:
        pose_label = {"crawl": "四足", "biped": "双足", "getup": "开机(Getup→四足)"}.get(posture, posture)
        key_label = {"crawl": "A", "biped": "Y", "getup": "B"}.get(posture, "B")
        is_crawl_pose = self.fsm.pose_name.startswith("crawl")
        is_prone_pose = self.fsm.pose_name == "prone"
        if posture == "getup" and not is_prone_pose:
            self._last_error = "请先进入「平趴状态（开机准备）」，再按 B 键执行开机动作"
            return False
        if posture == "crawl" and not is_crawl_pose:
            self._last_error = "请先进入「四足静态」，再切入四足 RL 模型"
            return False
        if posture == "biped" and (is_crawl_pose or is_prone_pose):
            self._last_error = "请先进入「双足静态」，再切入双足 RL 模型"
            return False
        caps = get_deploy_mode_capabilities(self.deploy_mode)
        if posture == "getup" and not caps.allow_power:
            self._last_error = f"当前部署模式 ({self.deploy_mode}) 未开启开关机功能；请切换至「4. +开关机」或更高模式"
            return False
        if is_crawl_pose and not caps.allow_crawl:
            self._last_error = f"当前部署模式 ({self.deploy_mode}) 禁止在四足静态下切入 RL 模型"
            return False
        if not is_crawl_pose and not is_prone_pose and not caps.allow_biped:
            self._last_error = f"当前部署模式 ({self.deploy_mode}) 禁止在双足静态下切入 RL 模型"
            return False
        started_bb = False
        if self.cfg.auto_record_in_l4 and not self.blackbox.is_recording and not self.blackbox.is_saving:
            try:
                self.blackbox.start(
                    target=self.target,
                    mode=self.deploy_mode,
                    servo_mode=self.servo_mode,
                    tag="l4_auto",
                )
                started_bb = True
            except Exception as exc:
                self._last_error = f"自动开启日志失败: {exc}"
                self.blackbox.log_event("WARN", "gamepad", f"RB+短按{key_label} 自动开启日志失败: {exc}")
                return False
        try:
            self.enter_rl_policy(require_static_pose=True, posture=posture)
            self.blackbox.log_event("INFO", "gamepad", f"RB+短按{key_label} 已切入{pose_label} RL 模式")
            return True
        except Exception as exc:
            if started_bb:
                self.blackbox.request_flush(flush_reason="rl_handoff_aborted")
            self._last_error = str(exc)
            self.blackbox.log_event("WARN", "gamepad", f"RB+短按{key_label} 切入{pose_label} RL 被拒: {exc}")
            return False

    def step_control_once(
        self,
        *,
        substeps: int = 1,
        now: float | None = None,
        sync_policy: bool = False,
    ) -> HardwareSnapshot:
        ts = time.monotonic() if now is None else now
        just_entered_rl = False
        with self._lock:
            snap = self._latest_snapshot
            pol_q = self._policy_target_q.copy()
            kp_s = self._policy_kp_scale
            kd_s = self._policy_kd_scale
            fsm_state = self.fsm.state
            if self._walk_until and ts >= self._walk_until:
                self._manual_cmd_vel[:] = 0
                self._walk_until = 0.0
            cmd_vel = self._manual_cmd_vel.copy()

        if snap is None:
            snap = self.open()

        # Poll gamepad (if enabled)
        if self.gamepad_backend is not None:
            mode = self.gated.active_mode
            posture_key = "crawl" if mode in ("crawl", "motion_crawl", "getup", "getdown", "recovery", "prone", "shutdown") else "biped"
            with self._lock:
                posture_lim = self.gamepad_velocity_limits[posture_key]
            limits = posture_lim.to_twist_limits()
            gp_map = getattr(self.gamepad_backend, "mapping", None)
            if gp_map is not None and abs(gp_map.ramp_seconds - posture_lim.ramp_seconds) > 1e-6:
                self.gamepad_backend.update_tuning(ramp_seconds=posture_lim.ramp_seconds)
            transitioning = (
                (self.gated.direction is not None)
                or (self.gated._pending_request is not None)
                or self.gated.is_power_or_recovery_busy
                or self.gated.is_shutdown_damped
            )
            blocked = (fsm_state != DeployState.RL_POLICY) or self.safety_policy.monitor.latched or transitioning
            gp = self.gamepad_backend.poll_command(
                enabled=True,
                blocked=blocked,
                limits=limits,
                dt=self.cfg.low_level_dt,
                now=ts,
            )
            with self._lock:
                self._last_gamepad_snap = gp.snapshot
                self._last_gamepad_armed = gp.armed
                self._last_gamepad_active = gp.active
            self._gamepad_link_ok = (self._gamepad_link.poll(gp.snapshot, now=ts)
                                     if self.transport.is_real_hardware else gp.snapshot.connected)
            self.watchdog.update_gamepad(connected=self._gamepad_link_ok,
                                        require_gamepad=self.transport.is_real_hardware and fsm_state == DeployState.RL_POLICY,
                                        now=ts)
            rb_short_a = self._poll_rb_short_button(
                gp.snapshot, ts, button_idx=0,
                prev_attr="_gp_prev_a", pressed_at_attr="_gp_a_pressed_at", armed_attr="_gp_a_armed_with_rb",
            )
            rb_short_y = self._poll_rb_short_button(
                gp.snapshot, ts, button_idx=4,
                prev_attr="_gp_prev_y", pressed_at_attr="_gp_y_pressed_at", armed_attr="_gp_y_armed_with_rb",
            )
            x_toggle_posture = self._poll_x_posture_toggle(gp.snapshot)
            b_toggle_power = self._poll_b_power_toggle(gp.snapshot)
            dpad_dir = self._poll_dpad_direction(gp.snapshot)
            if gp.action == "stop":
                self.emergency_stop("遥控器 LT 紧急急停")
                return self._latest_snapshot or snap
            if gp.action == "shutdown" and fsm_state in (
                DeployState.DAMPING, DeployState.STAND_UP, DeployState.RL_POLICY
            ):
                if self.fsm.micro_step is not None:
                    return self._trip("遥控器 RT 中止单轴微动", snap)
                if (self.transport.is_real_hardware and fsm_state == DeployState.RL_POLICY
                        and (not self._deadman_held(allow_rt=True) or not self.blackbox.healthy)):
                    return self._trip("手柄 RB 松开、掉线或日志中断", snap)
                with self._lock:
                    if fsm_state == DeployState.RL_POLICY and self.safety_policy.monitor.latched:
                        self._handle_watchdog_damping("策略保护锁存")
                    else:
                        self.fsm.request_rt_damping(mode, ts)
                    self._active_cmd_vel[:] = 0.0
                    self._manual_cmd_vel[:] = 0.0
                    cmd_vel.fill(0)
                    fsm_state = self.fsm.state
                # Use non-blocking async servo disable on real hardware so UART ACK never delays
                # the very first CAN damping frame.
                if self.transport.is_real_hardware:
                    self._servo_disable_grace_until = time.monotonic() + 0.35
                    self.transport.request_servos_off_async()
                else:
                    self.transport.set_servo_torque(None, False)
            if b_toggle_power and fsm_state == DeployState.STAND_UP and self.fsm.pose_name == "prone":
                if self._try_enter_rl_from_gamepad("getup"):
                    just_entered_rl = True
                    with self._lock:
                        pol_q = self._policy_target_q.copy()
                        kp_s = self._policy_kp_scale
                        kd_s = self._policy_kd_scale
                        fsm_state = self.fsm.state
                        cmd_vel.fill(0)
            elif b_toggle_power and fsm_state == DeployState.RL_POLICY and not self.safety_policy.monitor.latched:
                try:
                    self.toggle_power(source="手柄B键")
                    cmd_vel.fill(0)
                except (RuntimeError, ValueError) as exc:
                    self._last_error = str(exc)
            elif x_toggle_posture and fsm_state == DeployState.RL_POLICY and not self.safety_policy.monitor.latched:
                try:
                    self.toggle_posture_switch()
                except RuntimeError as exc:
                    self._last_error = str(exc)
            elif dpad_dir is not None and fsm_state == DeployState.RL_POLICY and not self.safety_policy.monitor.latched:
                cur_mode = self.gated.active_mode
                if cur_mode in ("biped", "motion_biped", "crawl", "motion_crawl"):
                    posture_for_dpad = "crawl" if cur_mode in ("crawl", "motion_crawl") else "biped"
                    skill_code = self.cfg.gamepad_motion_bindings.skill_for(posture_for_dpad, dpad_dir)
                    if skill_code:
                        try:
                            self.trigger_motion(skill_code, source=f"手柄方向键({dpad_dir})")
                            cmd_vel.fill(0)
                        except (RuntimeError, ValueError) as exc:
                            self._last_error = str(exc)
            if (rb_short_a or rb_short_y) and fsm_state == DeployState.STAND_UP:
                req_posture = "biped" if rb_short_y else "crawl"
                if self._try_enter_rl_from_gamepad(req_posture):
                    just_entered_rl = True
                    with self._lock:
                        pol_q = self._policy_target_q.copy()
                        kp_s = self._policy_kp_scale
                        kd_s = self._policy_kd_scale
                        fsm_state = self.fsm.state
            if gp.velocity_cmd is not None and fsm_state == DeployState.RL_POLICY:
                cmd_vel = np.asarray(gp.velocity_cmd, dtype=np.float32)

        policy_due = False
        if sync_policy:
            if just_entered_rl:
                self._policy_tick_counter = 0
                self._record_policy_tick_hz(ts)
            else:
                self._policy_tick_counter += 1
                if self._policy_tick_counter >= self._policy_decimation:
                    self._policy_tick_counter = 0
                    policy_due = True
                    self._record_policy_tick_hz(ts)

        if policy_due and fsm_state == DeployState.RL_POLICY:
            snap = self.transport.poll_fresh_snapshot(snap)

        if self.transport.is_real_hardware and self.fsm.state.is_armed:
            if fsm_state == DeployState.RL_POLICY and self.safety_policy.monitor.latched:
                self._handle_watchdog_damping("策略保护锁存")
            if time.monotonic() - self._operator_ts > 1:
                return self._trip("现场工作台失联", snap)
            if self.fsm.state == DeployState.RL_POLICY and (not self._deadman_held() or not self.blackbox.healthy):
                return self._trip("手柄 RB 松开、掉线或日志中断", snap)
            try:
                self.validate_feedback(snap)
            except RuntimeError as exc:
                return self._trip(str(exc), snap)

        if self.real_limits and self.gated.active_mode == "biped":
            biped_rev = self.gamepad_velocity_limits["biped"].vx_rev
            cmd_vel[0] = max(cmd_vel[0], -biped_rev)

        if policy_due:
            if fsm_state == DeployState.RL_POLICY:
                try:
                    pol_q, kp_s, kd_s = self.step_policy_once(snap_override=snap, cmd_override=cmd_vel)
                    with self._lock:
                        cmd_vel = self._active_cmd_vel.copy()
                    if self.transport.is_real_hardware and self.safety_policy.monitor.latched:
                        self._handle_watchdog_damping("策略保护锁存")
                        with self._lock:
                            fsm_state = self.fsm.state
                except Exception as exc:
                    self._last_error = f"策略推理异常: {exc}"
                    self.blackbox.log_event("ERROR", "policy_loop", self._last_error, exc=exc)
                    self._handle_watchdog_damping(self._last_error)
                    with self._lock:
                        fsm_state = self.fsm.state
            else:
                self.watchdog.kick_policy(ts)

        with self._lock:
            self._active_cmd_vel = cmd_vel
            dm_cmds, servo_tgts, should_disable, disable_slew = self.fsm.compute_commands(
                snap.q_policy,
                pol_q,
                policy_kp_scale=kp_s,
                policy_kd_scale=kd_s,
                servo_mode=self.servo_mode,
                now=ts,
            )

        task = self.fsm.micro_step
        if task and task.done and self.fsm.state == DeployState.DAMPING:
            new_snap = self.transport.disable_all(repeats=3)
            self._motors_may_be_enabled = False
            with self._lock:
                if self.fsm.state == DeployState.DAMPING and task is self.fsm.micro_step:
                    self.fsm.finish_micro_step()
                    if isinstance(self.transport, RealHardwareTransport):
                        self.transport.release_inhibit()
                    if task.passed:
                        self.micro_passed.add(task.joint_name)
        elif should_disable:
            if fsm_state == DeployState.DAMPING_LATCHED:
                return self._trip("保护阻尼结束，已请求失能", snap)
            # NEVER step gravity in IDLE/ZERO_CHECK/E_STOP on sim/twin (prevents free-fall collapse before arming!)
            new_snap = self.transport.read_snapshot()
        else:
            # Use Stage 04 virtual PD targets in RL_POLICY (no soft-limit target clamping).
            policy = fsm_state == DeployState.RL_POLICY
            ok, trip_reason, safe_dm, safe_servo = self.arbiter.filter_commands(
                dm_cmds,
                servo_tgts,
                snapshot=snap,
                torque_scale=self.torque_scale,
                disable_slew_for_damping=disable_slew,
                rl_policy_mode=policy,
                ignore_tracking_err=self.bypass_policy_guard,
            )
            if not ok:
                self.emergency_stop(f"硬安全仲裁拦截: {trip_reason}")
                return self._latest_snapshot or snap
            if not self.fsm.state.is_armed or self.fsm.state != fsm_state:
                return self._latest_snapshot or snap
            if task:
                name = task.joint_name
                kp, kd, q, dq, tau = safe_dm[name]
                ms = snap.dm_motors[name]
                estimate = kp * (q - ms.q) + kd * (dq - ms.dq) + tau
                if max(abs(estimate), abs(ms.tau)) > task.max_torque_nm:
                    return self._trip(f"{name} 微动力矩超限", snap)
                safe_dm = {name: safe_dm[name]}
            eff_servo_mode = (
                "readonly"
                if fsm_state in (DeployState.DAMPING, DeployState.DAMPING_LATCHED)
                else self.servo_mode
            )
            if eff_servo_mode != "full":
                safe_servo = {}
            elif self._mask_tail:
                for name in ObsAdapter.UNMOUNTED_REAL_JOINTS:
                    safe_servo.pop(name, None)
            servo_runtime_ms = 80 if fsm_state == DeployState.STAND_UP else 25
            new_snap = self.transport.send_mit_batch(
                safe_dm,
                servo_targets=safe_servo,
                servo_mode=eff_servo_mode,
                servo_runtime_ms=servo_runtime_ms,
                torque_scale=self.torque_scale,
                substeps=substeps,
            )
            with self._lock:
                for j in self.cfg.dm_joints:
                    if j.name in safe_dm:
                        self._last_q_target_sent[j.policy_idx] = safe_dm[j.name][2]
                        self._last_command[j.policy_idx] = [safe_dm[j.name][i] for i in (0, 1, 3, 4)]
                for j in self.cfg.servo_joints:
                    if j.name in safe_servo:
                        self._last_q_target_sent[j.policy_idx] = safe_servo[j.name]

        if (self.transport.is_real_hardware and self.fsm.state == DeployState.IDLE
                and any(s.online and s.torque_enabled for s in new_snap.servos.values())):
            return self._trip("空闲时检测到舵机扭矩开启", new_snap)

        # Update watchdog feeds (use post-I/O wall time in live mode to avoid double-counting TX/RX duration)
        kick_ts = time.monotonic() if now is None else ts
        self.watchdog.kick_control(kick_ts)
        can_ok = new_snap.dm_online_count == len(self.cfg.dm_joints)
        worst_dm = max(new_snap.dm_motors.values(), key=lambda m: m.age_ms, default=None)
        worst_name = worst_dm.name if worst_dm is not None else ""
        can_ts = new_snap.timestamp_s if now is None else ts
        self.watchdog.update_can(
            ok=can_ok,
            max_age_ms=new_snap.dm_max_age_ms if can_ok else 999.0,
            worst_joint=worst_name,
            now=can_ts,
        )
        if self.fsm.state.is_armed and worst_dm is not None and worst_dm.age_ms > 25.0 and (kick_ts - self._last_can_warn_ts) >= 0.5:
            self._last_can_warn_ts = kick_ts
            self.blackbox.log_event(
                "WARN", "can",
                f"电机反馈延迟升高: {worst_dm.name} age={worst_dm.age_ms:.1f}ms (online={new_snap.dm_online_count}/{len(self.cfg.dm_joints)})",
                extra={"joint": worst_dm.name, "q_deg": round(math.degrees(worst_dm.q), 2), "tau": round(worst_dm.tau, 2), "err": hex(worst_dm.err)},
            )
        q_norm = float(np.linalg.norm(new_snap.imu.quat_wxyz))
        self.watchdog.update_imu(
            connected=new_snap.imu.online and new_snap.imu.age_ms <= self.cfg.safety.imu_timeout_ms,
            quat_wxyz=tuple(float(v) for v in new_snap.imu.quat_wxyz),
            quat_norm=q_norm,
            sample_ts=min(kick_ts, new_snap.timestamp_s - new_snap.imu.age_ms / 1000),
            now=kick_ts,
        )
        self.watchdog.update_servo(
            connected=new_snap.servo_online_count == len(self.cfg.servo_joints),
            required=False,
            now=kick_ts,
        )

        if not self.fsm.state.is_armed:
            self._last_command.fill(0)
            self._last_q_target_sent = new_snap.q_policy.copy()
        servo_is_passive = self.servo_mode != "full" or self.fsm.state not in (DeployState.STAND_UP, DeployState.RL_POLICY)
        # Passive servos have no commanded setpoint. Keep a zero residual and label them in telemetry.
        for j in self.cfg.servo_joints:
            if servo_is_passive or (self._mask_tail and j.name in ObsAdapter.UNMOUNTED_REAL_JOINTS):
                self._last_q_target_sent[j.policy_idx] = new_snap.q_policy[j.policy_idx]
        # Record blackbox frame
        self.blackbox.record_frame(
            t_s=new_snap.sim_time_s if not self.transport.is_real_hardware else new_snap.timestamp_s,
            fsm_state=self.fsm.state.value,
            active_policy=self.gated.active_mode if self.fsm.state == DeployState.RL_POLICY else "inactive",
            q_policy=new_snap.q_policy,
            dq_policy=new_snap.dq_policy,
            tau_policy=new_snap.tau_policy,
            q_target_policy=self._last_q_target_sent,
            imu_quat_wxyz=new_snap.imu.quat_wxyz,
            imu_gyro_b=new_snap.imu.gyro_rad_s,
            imu_acc_b=new_snap.imu.acc_m_s2,
            cmd_vel=cmd_vel,
            t_mos_policy=new_snap.t_mos_policy,
            t_rotor_policy=new_snap.t_rotor_policy,
            err_policy=new_snap.err_policy,
            estop_active=(self.fsm.state == DeployState.E_STOP),
            reason=self.fsm.reason,
            kp_policy=self._last_command[:, 0], kd_policy=self._last_command[:, 1],
            dq_target_policy=self._last_command[:, 2], tau_ff_policy=self._last_command[:, 3],
            data_age_ms=np.asarray([(new_snap.dm_motors if j.is_dm_motor else new_snap.servos)[j.name].age_ms
                                    for j in self.cfg.policy_joints]),
            imu_age_ms=new_snap.imu.age_ms,
            servo_ticks=tuple(new_snap.servos[j.name].raw_ticks for j in self.cfg.servo_joints),
            servo_torque=tuple(new_snap.servos[j.name].torque_enabled for j in self.cfg.servo_joints),
            servo_passive=servo_is_passive,
        )

        with self._lock:
            self._latest_snapshot = new_snap
            auto_handoff = (self.fsm.state == DeployState.STAND_UP and self.fsm.ready_for_auto_rl)

        if auto_handoff:
            try:
                self.enter_rl_policy(require_static_pose=True)
            except Exception as exc:
                self._last_error = str(exc)
        return new_snap

    # ------------------------------------------------------------------
    # Background loops
    # ------------------------------------------------------------------
    def _policy_loop(self) -> None:
        dt = self.cfg.policy_dt
        next_t = time.monotonic()
        ticks = 0
        win_t = next_t
        while not self._stop_evt.is_set():
            try:
                if self.fsm.state == DeployState.RL_POLICY:
                    self.step_policy_once()
                else:
                    self.watchdog.kick_policy()
            except Exception as exc:
                self._last_error = f"策略线程异常: {exc}"
                self.blackbox.log_event("ERROR", "policy_loop", self._last_error, exc=exc)
                self._handle_watchdog_damping(self._last_error)
            ticks += 1
            now = time.monotonic()
            if now - win_t >= 1.0:
                self._policy_hz_est = ticks / (now - win_t)
                ticks = 0
                win_t = now
            next_t += dt
            rem = next_t - now
            if rem > 0:
                self._stop_evt.wait(rem)
            else:
                next_t = now

    def _record_policy_tick_hz(self, now: float) -> None:
        if self._policy_hz_win_t <= 0.0:
            self._policy_hz_win_t = now
            self._policy_hz_ticks = 0
            return
        self._policy_hz_ticks += 1
        dt_win = now - self._policy_hz_win_t
        if dt_win >= 1.0:
            self._policy_hz_est = self._policy_hz_ticks / dt_win
            self._policy_hz_ticks = 0
            self._policy_hz_win_t = now

    def _control_loop(self) -> None:
        dt = self.cfg.low_level_dt
        next_t = time.monotonic()
        ticks = 0
        win_t = next_t
        while not self._stop_evt.is_set():
            try:
                self.step_control_once(substeps=1, sync_policy=True)
            except Exception as exc:
                self._last_error = f"底层控制异常: {exc}"
                if self.fsm.state != DeployState.E_STOP:
                    self.blackbox.log_event("ERROR", "control_loop", self._last_error, exc=exc)
                    self._last_ctrl_exc_msg = self._last_error
                    self._last_ctrl_exc_log_ts = time.monotonic()
                    self.emergency_stop(self._last_error)
                else:
                    now_err = time.monotonic()
                    if self._last_error != self._last_ctrl_exc_msg or (now_err - self._last_ctrl_exc_log_ts) >= 5.0:
                        self._last_ctrl_exc_msg = self._last_error
                        self._last_ctrl_exc_log_ts = now_err
                        self.blackbox.log_event("ERROR", "control_loop", self._last_error, exc=exc)
                        self.blackbox.flush_software_log_async()
                    self._stop_evt.wait(0.20)
            ticks += 1
            now = time.monotonic()
            if now - win_t >= 1.0:
                self._control_hz_est = ticks / (now - win_t)
                ticks = 0
                win_t = now
            next_t += dt
            rem = next_t - now
            if rem > 0:
                self._stop_evt.wait(rem)
            else:
                next_t = now

    def _mirror_loop(self) -> None:
        dt = 1.0 / max(self.cfg.mirror_twin_hz, 5.0)
        while not self._stop_evt.is_set():
            if self.mirror_twin and self.target != "twin":
                with self._lock:
                    snap = self._latest_snapshot
                    q_tgt = self._last_q_target_sent.copy()
                if snap is not None:
                    self.mirror_ok = push_twin_mirror_frame(
                        self.twin_target,
                        {
                            "label": f"{self.target}_{self.fsm.state.value}",
                            "base_pos_w": [0.0, 0.0, 0.45]
                            if snap.base_pos_w is None
                            else [float(v) for v in snap.base_pos_w],
                            "quat_wxyz": [float(v) for v in snap.imu.quat_wxyz],
                            "q_policy": [float(v) for v in snap.q_policy],
                            "dq_policy": [float(v) for v in snap.dq_policy],
                            "tau_policy": [float(v) for v in snap.tau_policy],
                            "q_target_policy": [float(v) for v in q_tgt],
                        },
                    )
            self._stop_evt.wait(dt)

    # ------------------------------------------------------------------
    # Telemetry snapshot for Web UI
    # ------------------------------------------------------------------
    def telemetry_dict(self) -> dict[str, Any]:
        with self._lock:
            snap = self._latest_snapshot
            q_tgt = self._last_q_target_sent.copy()
            cmd_vel = self._active_cmd_vel.copy()
            gp = self._last_gamepad_snap
            gp_armed = self._last_gamepad_armed
            gp_active = self._last_gamepad_active

        joints_rows: list[dict[str, Any]] = []
        if snap is not None:
            for j in self.cfg.joints:
                p = j.policy_idx
                q_rad = float(snap.q_policy[p])
                qd = float(snap.dq_policy[p])
                tau = float(snap.tau_policy[p])
                q_des_rad = float(q_tgt[p])
                ms = snap.dm_motors.get(j.name)
                ss = snap.servos.get(j.name)
                online = bool(ms.online if ms is not None else (ss.online if ss is not None else False))
                lo, hi = j.soft_limit_rad
                margin_deg = math.degrees(min(q_rad - lo, hi - q_rad))
                joints_rows.append(
                    {
                        "real_idx": j.real_idx,
                        "policy_idx": p,
                        "name": j.name,
                        "zh_name": j.zh_name,
                        "group": j.group,
                        "actuator": j.actuator,
                        "id_label": (
                            f"S{j.servo_id}" if j.is_servo else f"0x{j.tx_id:02X}"
                        ),
                        "is_servo": j.is_servo,
                        "passive": j.is_servo and (self.servo_mode != "full" or self.fsm.state not in (DeployState.STAND_UP, DeployState.RL_POLICY)),
                        "unmounted": self._mask_tail and j.name in ObsAdapter.UNMOUNTED_REAL_JOINTS,
                        "online": online,
                        "q_rad": round(q_rad, 4),
                        "q_deg": round(math.degrees(q_rad), 2),
                        "q_des_deg": round(math.degrees(q_des_rad), 2),
                        "err_deg": round(math.degrees(q_des_rad - q_rad), 2),
                        "dq": round(qd, 3),
                        "tau": round(tau, 3),
                        "effort_pct": round(abs(tau) / max(j.effort_limit_nm, 1e-3) * 100.0, 1),
                        "t_mos": round(float(snap.t_mos_policy[p]), 1),
                        "t_rotor": round(float(snap.t_rotor_policy[p]), 1),
                        "err_code": int(snap.err_policy[p]),
                        "soft_limit_deg": [round(math.degrees(lo), 1), round(math.degrees(hi), 1)],
                        "jnt_range_deg": [
                            round(math.degrees(j.jnt_range_rad[0]), 1),
                            round(math.degrees(j.jnt_range_rad[1]), 1),
                        ],
                        "margin_deg": round(margin_deg, 1),
                        "urdf_axis": list(j.urdf_axis),
                        "direction": j.direction,
                        "verified_direction": j.verified_direction,
                        "verified_zero": j.verified_zero,
                        "servo_ticks": ss.raw_ticks if ss is not None else None,
                        "servo_voltage": round(ss.voltage, 1) if ss is not None else None,
                        "servo_torque": bool(ss.torque_enabled) if ss is not None else None,
                        "calibrated": ss.calibrated if ss is not None else True,
                        "calibration_error": ss.error if ss is not None else "",
                    }
                )

        imu_dict: dict[str, Any] = {"online": False, "rpy_deg": [0.0, 0.0, 0.0], "quat_wxyz": [1.0, 0.0, 0.0, 0.0]}
        if snap is not None:
            q = snap.imu.quat_wxyz
            w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
            roll = math.degrees(math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
            pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))))
            yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
            from policy_core.math_utils import projected_gravity

            g_b = projected_gravity(q)
            tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))
            imu_dict = {
                "online": snap.imu.online,
                "rate_hz": round(snap.imu.rate_hz, 1),
                "age_ms": round(snap.imu.age_ms, 1),
                "quat_wxyz": [round(float(v), 4) for v in q],
                "quat_norm": round(float(np.linalg.norm(q)), 4),
                "rpy_deg": [round(roll, 2), round(pitch, 2), round(yaw, 2)],
                "tilt_deg": round(tilt_deg, 2),
                "gyro_b": [round(float(v), 3) for v in snap.imu.gyro_rad_s],
                "acc_b": [round(float(v), 3) for v in snap.imu.acc_m_s2],
                "projected_gravity_b": [round(float(v), 3) for v in g_b],
            }

        return {
            "target": self.target,
            "is_real_hardware": self.transport.is_real_hardware,
            "real_limits": self.real_limits,
            "deadman_held": self._deadman_held(),
            "servo_passive": self.servo_mode != "full" or self.fsm.state not in (DeployState.STAND_UP, DeployState.RL_POLICY),
            "reverse_mps": self.cfg.biped_reverse_mps if self.real_limits else None,
            "deploy_mode": self.deploy_mode,
            "deploy_capabilities": get_deploy_mode_capabilities(self.deploy_mode).to_dict(),
            "extended": self.gated.status_dict(),
            "servo_mode": self.servo_mode,
            "torque_scale": self.torque_scale,
            "static_kp_scale": self.fsm.static_kp_scale if self.fsm.state == DeployState.STAND_UP else None,
            "mirror_twin": self.mirror_twin,
            "mirror_ok": self.mirror_ok,
            "bypass_policy_guard": self.bypass_policy_guard,
            "disable_error": self.disable_error,
            "micro_passed": sorted(self.micro_passed),
            "active_policy": self.gated.active_mode if self.fsm.state == DeployState.RL_POLICY else "未接管",
            "policy_note": self.gated.status_line(),
            "control_hz": round(self._control_hz_est, 1),
            "policy_hz": round(self._policy_hz_est, 1),
            "last_estop_latency_ms": (
                None if self._last_estop_latency_ms is None else round(self._last_estop_latency_ms, 2)
            ),
            "last_error": self._last_error,
            "cmd_vel": [round(float(v), 3) for v in cmd_vel],
            "fsm": self.fsm.status_dict(),
            "safety_policy": self.safety_policy.monitor_snapshot(),
            "arbiter": self.arbiter.stats.to_dict(),
            "watchdog": self.watchdog.status_dict(),
            "blackbox": self.blackbox.status_dict(),
            "imu": imu_dict,
            "dm_online": snap.dm_online_count if snap is not None else 0,
            "servo_online": snap.servo_online_count if snap is not None else 0,
            "base_z_m": round(float(snap.base_pos_w[2]), 3) if (snap is not None and snap.base_pos_w is not None) else None,
            "contacts_count": snap.contacts_count if snap is not None else 0,
            "joints": joints_rows,
            "gamepad": {
                "connected": gp.connected,
                "name": gp.name,
                "battery_percent": gp.battery_percent,
                "axes": [round(float(a), 3) for a in gp.axes],
                "buttons": list(gp.buttons),
                "dpad": {
                    "active": self._read_dpad_direction(gp),
                    "up": self._read_dpad_direction(gp) == "up",
                    "down": self._read_dpad_direction(gp) == "down",
                    "left": self._read_dpad_direction(gp) == "left",
                    "right": self._read_dpad_direction(gp) == "right",
                },
                "motion_bindings": self.cfg.gamepad_motion_bindings.to_dict(),
                "armed": gp_armed,
                "active": gp_active,
                "link_healthy": self._gamepad_link_ok,
                "error": self._gamepad_link.error if self.transport.is_real_hardware else gp.error,
                "deadzone": round(getattr(getattr(self.gamepad_backend, "mapping", None), "deadzone", 0.12), 3),
                "filter_alpha": round(getattr(getattr(self.gamepad_backend, "mapping", None), "filter_alpha", 1.0), 3),
                "ramp_seconds": round(getattr(getattr(self.gamepad_backend, "mapping", None), "ramp_seconds", 0.80), 3),
                "velocity_limits": self.get_gamepad_velocity_limits_dict(),
            },
        }
