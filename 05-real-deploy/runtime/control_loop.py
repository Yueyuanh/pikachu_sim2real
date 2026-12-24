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

from policy_core.bundle import load_bundle  # noqa: E402
from policy_core.gamepad import DEFAULT_GAMEPAD_CONFIG_PATH, GamepadCommandBackend, GamepadSnapshot  # noqa: E402
from policy_core.gating import GateConfig, GatedController  # noqa: E402
from policy_core.safety import SafetyPolicy  # noqa: E402

from fsm.safety_arbiter import SafetyArbiter  # noqa: E402
from fsm.state_machine import DeployState, DeployStateMachine  # noqa: E402
from fsm.watchdog import MultiChannelWatchdog  # noqa: E402
from telemetry.blackbox import BlackboxRecorder  # noqa: E402

from .field_validation import GamepadLinkMonitor
from .config import DeployConfig, load_deploy_config  # noqa: E402
from .hardware_io import (  # noqa: E402
    HardwareSnapshot,
    LocalSimTransport,
    motor_state_matches,
    RealHardwareTransport,
    RobotHardwareInterface,
    TwinDeployTransport,
    push_twin_mirror_frame,
)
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
        VALID_DEPLOY_MODES = ("crawl-only", "biped-crawl", "allow-down", "allow-up", "full", "biped-only")
        if self.servo_mode not in ("readonly", "hold_zero", "full") or self.deploy_mode not in VALID_DEPLOY_MODES:
            raise ValueError("部署模式或舵机模式无效")

        # Load Stage 04 policy_core verbatim (100% parity with Sim2Sim!)
        self.bundle = load_bundle(self.cfg.bundle_dir)
        self.obs_adapter = ObsAdapter(self.cfg)
        self.gated = GatedController(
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
        self.gamepad_backend = (
            GamepadCommandBackend(config_path=DEFAULT_GAMEPAD_CONFIG_PATH)
            if self.enable_gamepad
            else None
        )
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
        self._manual_cmd_vel = np.zeros(3, dtype=np.float32)
        self._active_cmd_vel = np.zeros(3, dtype=np.float32)
        self._gamepad_link = GamepadLinkMonitor(self.cfg.hardware_validation.get("gamepad_link"),
                                               self.cfg.safety.gamepad_timeout_ms)
        self._gamepad_link_ok = False
        self._last_gamepad_snap = GamepadSnapshot()
        self._last_gamepad_armed = False
        self._last_gamepad_active = False
        self._last_q_target_sent = self.cfg.default_biped_policy.copy()
        self._last_command = np.zeros((len(self.cfg.policy_joints), 4), dtype=np.float32)
        self._last_estop_latency_ms: float | None = None
        self._control_hz_est: float = 0.0
        self._policy_hz_est: float = 0.0
        self._last_error: str = ""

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

        self._policy_thread = threading.Thread(
            target=self._policy_loop, name="deploy-policy-50hz", daemon=True
        )
        self._control_thread = threading.Thread(
            target=self._control_loop, name="deploy-ctrl-ll", daemon=True
        )
        self._policy_thread.start()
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
        with self._lock:
            self.fsm.trigger_damping_latched(reason)
        if self.cfg.auto_flush_on_estop:
            self.blackbox.request_flush(flush_reason="damping_latched")

    def emergency_stop(self, reason: str = "操作员触发紧急急停") -> float:
        """Immediate E-STOP: fires 3x 0xFD + servo torque OFF, measures latency in ms."""
        t0 = time.monotonic()
        with self._lock:
            self._stop_count += 1
            self._stop_in_progress += 1
            self.fsm.trigger_estop(reason, now=t0)
            self._manual_cmd_vel[:] = 0.0
            self._active_cmd_vel[:] = 0.0
        try:
            self.transport.emergency_disable_all(repeats=3)
            self.disable_error = ""
            self._motors_may_be_enabled = False
        except Exception as exc:
            self.disable_error = self._last_error = f"失能未确认，请立即使用物理急停！{exc}"
        finally:
            with self._lock:
                self._stop_in_progress -= 1
        latency_ms = (time.monotonic() - t0) * 1000.0
        self._last_estop_latency_ms = None if self.disable_error else latency_ms
        if self.cfg.auto_flush_on_estop:
            try:
                self.blackbox.request_flush(flush_reason=f"estop: {reason[:40]}")
            except Exception as exc:
                self._last_error = self.disable_error or f"急停日志失败: {exc}"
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
            raise RuntimeError("电机反馈缺失或过期")
        fault = self.arbiter.check_hardware_health(snap)
        if not require_disabled:
            fault = fault or self.arbiter.check_measured_limits(snap)
        if fault:
            raise RuntimeError(fault)
        if require_disabled and any(
            m.enabled or not motor_state_matches(m.err, self.cfg.by_name[m.name].tx_id, False)
            for m in snap.dm_motors.values()
        ):
            raise RuntimeError("电机尚未全部确认失能")
        if any(not s.online or not s.calibrated or s.torque_enabled or s.status or not s.age_ms + elapsed <= saf.servo_timeout_ms
               for s in snap.servos.values()) or snap.servo_online_count != len(self.cfg.servo_joints):
            raise RuntimeError("舵机异常、缺少零位标定、过期或尚未确认扭矩关闭")
        imu = snap.imu
        q = imu.quat_wxyz
        if (not imu.online or not imu.age_ms + elapsed <= saf.imu_timeout_ms
                or not abs(np.linalg.norm(q) - 1) <= saf.imu_quat_norm_tol
                or not all(np.isfinite(a).all() for a in (snap.q_policy, snap.dq_policy, imu.gyro_rad_s, imu.acc_m_s2))):
            raise RuntimeError("IMU 或关节数据无效、过期")
        if 1 - 2 * (q[1]**2 + q[2]**2) < math.cos(math.radians(saf.max_tilt_deg)):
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
            if not self.cfg.safety.enable_position_saturation:
                raise RuntimeError("实机必须开启软限位")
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
                    raise RuntimeError("请等待双足到位")
        return generation

    def _deadman_held(self) -> bool:
        gp = self._last_gamepad_snap
        return (not self.transport.is_real_hardware or self._gamepad_link_ok) and gp.connected and len(gp.buttons) > 9 and gp.buttons[7] and not (gp.buttons[8] or gp.buttons[9])

    def _check_generation(self, generation: int) -> None:
        if generation != self._stop_count or self._stop_evt.is_set() or self.fsm.state in (
            DeployState.DAMPING_LATCHED, DeployState.E_STOP
        ):
            raise RuntimeError("急停已取消本次动作")

    def _enable(self, generation: int, names: list[str] | None = None) -> None:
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
            if not self.transport.is_real_hardware:
                self.transport.set_servo_torque(None, self.servo_mode == "full" and names is None)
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
            try:
                self.transport.set_servo_torque(None, False)
            except Exception:
                pass
        return self.servo_mode

    def set_deploy_mode(self, mode: str) -> str:
        valid = ("crawl-only", "biped-crawl", "allow-down", "allow-up", "full", "biped-only")
        if mode not in valid:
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

    def enter_stand_up(
        self,
        *,
        pose_name: str = "biped",
        duration_s: float | None = None,
        allow_raw_crawl: bool = False,
        auto_enter_rl: bool = False,
        pose_tol_deg: float = 5.0,
        static_test: bool = False,
        slow_pd_mode: bool = False,
    ) -> dict[str, Any]:
        generation = self._guard_motion("static_test" if static_test else "stand_up")
        if self.simulate_real_limits and (pose_name != "biped" or allow_raw_crawl):
            raise RuntimeError("实机配置仿真锁定双足")
        if static_test and auto_enter_rl:
            raise RuntimeError("吊装静态测试禁止自动接管")
        if self.transport.is_real_hardware:
            if auto_enter_rl:
                raise RuntimeError("实机禁止自动接管，请先缓慢进入静态姿态并确认后再手动切入 RL")
            if static_test and pose_name != "biped":
                raise RuntimeError("L3 吊装静态测试仅允许双足静态")
            if pose_name == "crawl_raw" and self.deploy_mode == "biped-only":
                raise RuntimeError("当前处于 biped-only 安全模式，禁止下发未钳位四足起姿")
            if self.fsm.state not in (DeployState.DAMPING, DeployState.STAND_UP) or self.fsm.micro_step is not None:
                raise RuntimeError("请先进入纯阻尼")
            base_dur = 6.0 if slow_pd_mode else self.cfg.safety.stand_up_transition_s
            duration_s = max(base_dur, float(duration_s or 0.0))
            pose_tol_deg = 5.0
        elif slow_pd_mode:
            duration_s = max(6.0, float(duration_s or 0.0))
        overflows: list[dict[str, Any]] = []
        if pose_name == "biped":
            target = self.cfg.default_biped_policy.copy()
            sim_posture = "biped"
        elif pose_name in ("crawl", "crawl_clamped"):
            target, overflows = self.cfg.compute_crawl_pose(clamped=True)
            pose_name = "crawl_clamped"
            allow_raw_crawl = False
            sim_posture = "crawl"
        elif pose_name == "crawl_raw":
            if self.deploy_mode == "biped-only":
                raise RuntimeError("当前处于 biped-only 安全模式，禁止下发未钳位四足起姿 (BUG-055)")
            target, overflows = self.cfg.compute_crawl_pose(clamped=False)
            allow_raw_crawl = True
            sim_posture = "crawl"
        else:
            raise ValueError(f"Unknown pose_name: {pose_name!r}")

        if static_test:
            sim_posture += "_suspended"
        if not self.transport.is_real_hardware and (
            self.fsm.state in (DeployState.IDLE, DeployState.ZERO_CHECK, DeployState.E_STOP, DeployState.DAMPING_LATCHED)
            or self.fsm.pose_name != pose_name or static_test != self.sim_suspended
        ):
            snap = self.reset_simulation(sim_posture)
        else:
            snap = self.open()

        self._enable(generation)
        with self._lock:
            self._check_generation(generation)
            self.arbiter.clear_trip()
            self.arbiter.reset_history()
            self.watchdog.reset_latches()
            self.fsm.request_stand_up(
                snap.q_policy,
                target,
                pose_name=pose_name,
                static_test=static_test,
                duration_s=duration_s,
                max_speed_deg_s=8.0,
                allow_raw_crawl=allow_raw_crawl,
                auto_enter_rl=auto_enter_rl,
                pose_tol_rad=math.radians(float(pose_tol_deg)),
            )
            eff_dur = float(self.fsm._stand_duration_s)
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
        from policy_core.math_utils import quat_apply_inverse  # noqa: E402

        posture_norm = "crawl" if str(posture).lower().startswith("crawl") or str(posture).lower() == "quad" else "biped"
        start_posture = "quad" if posture_norm == "crawl" else "biped"
        n_frames = max(10, min(500, int(round(float(duration_s) * float(sample_hz)))))
        dt = 1.0 / max(10.0, float(sample_hz))

        # Isolated policy copy so live runtime state is never mutated
        shadow_gated = GatedController(
            self.bundle,
            GateConfig(match_reference_duration=True, handoff_blend_steps=15),
            start_posture=start_posture,
            transitions_yaml=self.bundle.default_transitions_yaml,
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

        q_real_arr: list[np.ndarray] = []
        dq_real_arr: list[np.ndarray] = []
        q_tgt_arr: list[np.ndarray] = []
        imu_q_arr: list[np.ndarray] = []
        imu_g_arr: list[np.ndarray] = []
        imu_a_arr: list[np.ndarray] = []
        t_arr: list[float] = []
        safety_trips = 0
        safety_reasons: list[str] = []
        all_finite = True
        imu_online_cnt = 0
        dm_online_cnt = 0

        t0 = time.monotonic()
        cmd_zero = np.zeros(3, dtype=np.float64)
        for i in range(n_frames):
            # Strictly read-only: NEVER enable motors; actively poll read_snapshot when IDLE
            if self.fsm.state == DeployState.IDLE:
                snap = self.transport.read_snapshot()
                with self._lock:
                    self._latest_snapshot = snap
            else:
                with self._lock:
                    snap = self._latest_snapshot
                if snap is None:
                    snap = self.transport.read_snapshot()
            active_ctrl = shadow_gated.active_mode
            active_default = self.bundle.controllers[active_ctrl].default_joint_pos
            rstate = self.obs_adapter.build_robot_state(
                snap,
                step_index=i,
                servo_mode=self.servo_mode,
                active_default_pos=active_default,
            )
            neutral = list(rstate.neutral_joint_indices)
            if neutral and shadow_safety.previous is not None:
                shadow_safety.previous[neutral] = active_default[neutral]
            target_q, kp_s, _kd_s, _zt = shadow_safety.step(rstate, cmd_zero)
            if neutral:
                active_default = self.bundle.controllers[shadow_gated.active_mode].default_joint_pos
                target_q = target_q.copy()
                target_q[neutral] = active_default[neutral]
                if shadow_safety.previous is not None:
                    shadow_safety.previous[neutral] = active_default[neutral]
                shadow_gated.store_previous_raw(target_q)

            if not (np.isfinite(target_q).all() and np.isfinite(snap.q_policy).all()):
                all_finite = False
            if shadow_safety.monitor.latched or kp_s == 0.0:
                safety_trips += 1
                reason = shadow_safety.monitor.reason or "safety_damped"
                if reason not in safety_reasons:
                    safety_reasons.append(reason)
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
        ref_pose = self.cfg.default_crawl_policy if posture_norm == "crawl" else self.cfg.default_biped_policy

        # Save shadow replay trace to recordings directory
        rec_dir = self.cfg.recordings_dir
        rec_dir.mkdir(parents=True, exist_ok=True)
        stamp_str = time.strftime("%Y%m%d_%H%M%S")
        fname = f"shadow_{posture_norm}_{stamp_str}.npz"
        save_path = rec_dir / fname
        np.savez_compressed(
            save_path,
            t_s=np.asarray(t_arr, dtype=np.float64),
            q_policy=q_real_m,
            dq_policy=np.stack(dq_real_arr, axis=0),
            q_target_shadow=q_tgt_m,
            imu_quat_wxyz=imu_q_m,
            imu_gyro_b=np.stack(imu_g_arr, axis=0),
            imu_acc_b=np.stack(imu_a_arr, axis=0),
            posture=posture_norm,
        )

        # IMU projected gravity check (expected [0, 0, -1] for biped, ~[-0.985, 0, -0.17] for crawl)
        q_mean = imu_q_m.mean(axis=0).astype(np.float64)
        q_norm = float(np.linalg.norm(q_mean))
        if q_norm > 1e-6:
            q_mean = q_mean / q_norm
        grav_b = quat_apply_inverse(q_mean, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        expected_grav = (
            np.array([-0.985, 0.0, -0.172], dtype=np.float64)
            if posture_norm == "crawl"
            else np.array([0.0, 0.0, -1.0], dtype=np.float64)
        )
        cos_align = float(np.clip(np.dot(grav_b, expected_grav) / (np.linalg.norm(grav_b) * np.linalg.norm(expected_grav) + 1e-9), -1.0, 1.0))
        imu_align_err_deg = math.degrees(math.acos(cos_align))

        # Per-joint deviation & jitter analysis across 20 DM joints
        per_joint: list[dict[str, Any]] = []
        soft_violations: list[str] = []
        dm_deltas: list[float] = []
        dm_jitters: list[float] = []
        for j in self.cfg.dm_joints:
            p = j.policy_idx
            qr_deg = float(np.degrees(q_real_m[:, p]).mean())
            qt_deg = float(np.degrees(q_tgt_m[:, p]).mean())
            ref_deg = float(math.degrees(float(ref_pose[p])))
            delta_deg = float(np.degrees(np.abs(q_tgt_m[:, p] - q_real_m[:, p])).max())
            jitter_deg = float(np.degrees(np.abs(np.diff(q_tgt_m[:, p]))).max()) if n_frames > 1 else 0.0
            lo_deg, hi_deg = math.degrees(j.soft_limit_rad[0]), math.degrees(j.soft_limit_rad[1])
            out_soft = (qt_deg < lo_deg - 1.0) or (qt_deg > hi_deg + 1.0)
            if out_soft:
                soft_violations.append(f"{j.name}({qt_deg:+.1f}°)")
            st = "ok"
            if delta_deg > 25.0 or jitter_deg > 12.0:
                st = "fail"
            elif delta_deg > 12.0 or jitter_deg > 5.0 or out_soft:
                st = "warn"
            dm_deltas.append(delta_deg)
            dm_jitters.append(jitter_deg)
            per_joint.append({
                "name": j.name,
                "zh_name": j.zh_name,
                "q_real_deg": round(qr_deg, 2),
                "q_ref_deg": round(ref_deg, 2),
                "q_target_deg": round(qt_deg, 2),
                "delta_deg": round(delta_deg, 2),
                "jitter_deg": round(jitter_deg, 2),
                "status": st,
            })
        per_joint.sort(key=lambda x: x["delta_deg"], reverse=True)

        max_delta = max(dm_deltas) if dm_deltas else 0.0
        mean_delta = float(np.mean(dm_deltas)) if dm_deltas else 0.0
        max_jitter = max(dm_jitters) if dm_jitters else 0.0

        # Overall verdict
        issues: list[str] = []
        if not all_finite:
            issues.append("推理输出含 NaN/Inf")
        if safety_trips > 0:
            issues.append(f"安全监视器触发 {safety_trips} 次 ({', '.join(safety_reasons)})")
        if imu_align_err_deg > 25.0:
            issues.append(f"IMU 重力方向与 {posture_norm} 预期偏差 {imu_align_err_deg:.1f}°（请核对机身姿态或 IMU 坐标系）")
        if max_delta > 25.0:
            top = per_joint[0]
            issues.append(f"最大动作偏差 {max_delta:.1f}° ({top['zh_name']}/{top['name']}，疑似零点/方向偏差或未就位)")
        if max_jitter > 12.0:
            issues.append(f"相邻帧抖动过大 ({max_jitter:.1f}°)")

        if not all_finite or safety_trips > 0 or imu_align_err_deg > 35.0 or max_delta > 30.0:
            verdict = "FAIL"
        elif issues or max_delta > 12.0 or imu_align_err_deg > 15.0 or soft_violations:
            verdict = "WARN"
        else:
            verdict = "PASS"

        headline = (
            f"通过：{posture_norm} 开环影子推理稳定，全机最大偏差 {max_delta:.1f}°，抖动 {max_jitter:.1f}°，IMU 偏差 {imu_align_err_deg:.1f}°，无风控触发"
            if verdict == "PASS"
            else "；".join(issues) if issues
            else f"需关注：最大偏差 {max_delta:.1f}°，IMU 偏差 {imu_align_err_deg:.1f}°"
        )
        checks = [
            {
                "name": "数值有限性",
                "status": "pass" if all_finite else "fail",
                "detail": "全部有限" if all_finite else "存在 NaN/Inf",
            },
            {
                "name": "安全监视器预演",
                "status": "pass" if safety_trips == 0 else "fail",
                "detail": "0 次触发" if safety_trips == 0 else f"触发 {safety_trips} 次: {', '.join(safety_reasons)}",
            },
            {
                "name": f"IMU 重力方向对齐 ({posture_norm})",
                "status": "fail" if imu_align_err_deg > 35.0 else ("warn" if imu_align_err_deg > 15.0 else "pass"),
                "detail": (
                    f"实测 grav_b={[round(float(v), 2) for v in grav_b]} vs 预期 {[round(float(v), 2) for v in expected_grav]} "
                    f"(偏差 {imu_align_err_deg:.1f}°)"
                    + (" · 请确认机器人已处于对应初始姿态" if imu_align_err_deg > 25.0 else "")
                ),
            },
            {
                "name": "关节目标最大偏差",
                "status": "fail" if max_delta > 30.0 else ("warn" if max_delta > 12.0 else "pass"),
                "detail": f"最大 {max_delta:.1f}° / 平均 {mean_delta:.1f}° / 最大抖动 {max_jitter:.1f}°",
            },
        ]
        return {
            "verdict": verdict,
            "headline": headline,
            "checks": checks,
            "posture": posture_norm,
            "num_frames": n_frames,
            "duration_s": round(t_arr[-1] if t_arr else 0.0, 2),
            "file": fname,
            "all_finite": all_finite,
            "safety_trips": safety_trips,
            "safety_reasons": safety_reasons,
            "imu_online_pct": round(100.0 * imu_online_cnt / n_frames, 1),
            "dm_online_pct": round(100.0 * dm_online_cnt / n_frames, 1),
            "grav_b": [round(float(v), 3) for v in grav_b],
            "imu_align_err_deg": round(imu_align_err_deg, 1),
            "max_abs_delta_deg": round(max_delta, 2),
            "mean_abs_delta_deg": round(mean_delta, 2),
            "max_jitter_deg": round(max_jitter, 2),
            "soft_limit_violations": soft_violations,
            "per_joint": per_joint,
        }

    def enter_rl_policy(self, *, require_static_pose: bool = True) -> dict[str, Any]:
        generation = self._guard_motion("rl_policy")
        if self.sim_suspended:
            raise RuntimeError("请退出 L3 吊装测试后在地面演练策略")
        if (require_static_pose or self.transport.is_real_hardware) and self.fsm.state != DeployState.STAND_UP:
            raise RuntimeError("请先点击「双足静态」或「四足静态」使电机给力就位，再切入 RL 模型！")
        if self.fsm.pose_name.startswith("crawl") and self.deploy_mode == "biped-only":
            raise RuntimeError("当前部署模式为 biped-only，禁止在四足静态下切入 RL 模型")
        if not self.fsm.pose_name.startswith("crawl") and self.deploy_mode == "crawl-only":
            raise RuntimeError("当前部署模式为「只有四足」，禁止在双足静态下切入 RL 模型；请先进入四足静态或切换部署模式")
        with self._lock:
            snap = self._latest_snapshot
        if snap is None:
            snap = self.open()
        start_posture = "quad" if self.fsm.pose_name.startswith("crawl") else "biped"
        ref_pose = self.cfg.default_crawl_policy if start_posture == "quad" else self.cfg.default_biped_policy
        near_static = float(np.max(np.abs(snap.q_policy - ref_pose))) < 0.18
        with self._policy_lock, self._lock:
            self._check_generation(generation)
            self.gated._start_posture = start_posture
            self.safety_policy.restart()
            self.arbiter.clear_trip()
            self.arbiter.reset_history()
            self.watchdog.reset_latches()
            self._policy_step_index = 0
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
        except Exception:
            self.emergency_stop("首次推理失败")
            raise
        return {"start_posture": start_posture}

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

    def update_gamepad_tuning(self, *, deadzone: float | None = None, filter_alpha: float | None = None) -> dict[str, Any]:
        if self.gamepad_backend is None:
            return {}
        m = self.gamepad_backend.update_tuning(deadzone=deadzone, filter_alpha=filter_alpha)
        return {"deadzone": m.deadzone, "filter_alpha": m.filter_alpha}

    def request_posture_switch(self, posture: str) -> None:
        if posture == "quad":
            if self.deploy_mode in ("biped-only", "biped-crawl", "allow-up"):
                raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 禁止趴下过渡")
        elif posture == "biped":
            if self.deploy_mode in ("crawl-only", "biped-crawl", "allow-down"):
                raise RuntimeError(f"当前部署模式 ({self.deploy_mode}) 禁止起立过渡")
        self.gated.request_posture(posture)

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
    def step_policy_once(self) -> tuple[np.ndarray, float, float]:
        with self._policy_lock:
            return self._step_policy()

    def _step_policy(self) -> tuple[np.ndarray, float, float]:
        with self._lock:
            snap = self._latest_snapshot
            cmd = self._active_cmd_vel.copy()
            idx = self._policy_step_index
        if snap is None:
            snap = self.open()
        active_ctrl = self.gated.active_mode
        active_default = self.bundle.controllers[active_ctrl].default_joint_pos
        rstate = self.obs_adapter.build_robot_state(
            snap,
            step_index=idx,
            servo_mode=self.servo_mode,
            active_default_pos=active_default,
        )
        neutral = list(rstate.neutral_joint_indices)
        if neutral and self.safety_policy.previous is not None:
            self.safety_policy.previous[neutral] = active_default[neutral]
        target_q, kp_s, kd_s, zero_twist = self.safety_policy.step(rstate, cmd)
        if neutral:
            # Gating can change the active controller during this very inference.
            active_default = self.bundle.controllers[self.gated.active_mode].default_joint_pos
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

    def step_control_once(self, *, substeps: int = 1, now: float | None = None) -> HardwareSnapshot:
        ts = time.monotonic() if now is None else now
        with self._lock:
            snap = self._latest_snapshot
            pol_q = self._policy_target_q.copy()
            kp_s = self._policy_kp_scale
            kd_s = self._policy_kd_scale
            fsm_state = self.fsm.state
            allow_raw = self.fsm.allow_raw_crawl
            if self._walk_until and ts >= self._walk_until:
                self._manual_cmd_vel[:] = 0
                self._walk_until = 0.0
            cmd_vel = self._manual_cmd_vel.copy()

        if snap is None:
            snap = self.open()

        # Poll gamepad (if enabled)
        if self.gamepad_backend is not None:
            mode = self.gated.active_mode
            limits = self.bundle.twist_ranges["crawl" if mode == "crawl" else "biped"]
            blocked = (fsm_state != DeployState.RL_POLICY) or self.safety_policy.monitor.latched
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
            if gp.action == "stop":
                self.emergency_stop("遥控器 LT 紧急急停")
                return self._latest_snapshot or snap
            if gp.action == "shutdown" and fsm_state.is_armed:
                self.emergency_stop("遥控器 RT 关机失能")
                return self._latest_snapshot or snap
            if gp.action == "posture" and fsm_state == DeployState.RL_POLICY and not blocked:
                tgt = "biped" if mode == "crawl" else "quad"
                if not self.real_limits or tgt == "biped":
                    self.gated.request_posture(tgt)
            if gp.action == "startup" and fsm_state == DeployState.STAND_UP and not self.transport.is_real_hardware:
                try:
                    self.enter_rl_policy(require_static_pose=True)
                except Exception as exc:
                    self._last_error = str(exc)
            if (gp.action == "reset" and not self.transport.is_real_hardware
                    and fsm_state not in (DeployState.E_STOP, DeployState.DAMPING_LATCHED)):
                self.reset_simulation("biped_suspended" if self.sim_suspended else "biped")
                return self._latest_snapshot or snap
            if gp.velocity_cmd is not None:
                cmd_vel = np.asarray(gp.velocity_cmd, dtype=np.float32)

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
            cmd_vel[0] = max(cmd_vel[0], -self.cfg.biped_reverse_mps)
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
            # Only interactive simulations use Stage 04 virtual PD targets.
            policy = fsm_state == DeployState.RL_POLICY
            ok, trip_reason, safe_dm, safe_servo = self.arbiter.filter_commands(
                dm_cmds,
                servo_tgts,
                snapshot=snap,
                torque_scale=self.torque_scale,
                allow_raw_crawl=allow_raw,
                disable_slew_for_damping=disable_slew,
                rl_policy_mode=policy and not self.real_limits,
                biped_reference_rad=(self.safety_policy.monitor.rules["tracking"].trip
                                     if policy and self.real_limits and self.gated.active_mode == "biped" else None),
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
            new_snap = self.transport.send_mit_batch(
                safe_dm,
                servo_targets=safe_servo,
                servo_mode="readonly" if self.simulate_real_limits and not self.transport.is_real_hardware else self.servo_mode,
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

        # Update watchdog feeds
        self.watchdog.kick_control(ts)
        can_ok = new_snap.dm_online_count == len(self.cfg.dm_joints)
        self.watchdog.update_can(ok=can_ok, max_age_ms=new_snap.dm_max_age_ms if can_ok else 999.0, now=ts)
        q_norm = float(np.linalg.norm(new_snap.imu.quat_wxyz))
        self.watchdog.update_imu(
            connected=new_snap.imu.online and new_snap.imu.age_ms <= self.cfg.safety.imu_timeout_ms,
            quat_wxyz=tuple(float(v) for v in new_snap.imu.quat_wxyz),
            quat_norm=q_norm,
            sample_ts=min(ts, new_snap.timestamp_s - new_snap.imu.age_ms / 1000),
            now=ts,
        )
        self.watchdog.update_servo(
            connected=new_snap.servo_online_count == len(self.cfg.servo_joints),
            required=(self.servo_mode == "full"),
            now=ts,
        )

        # Record blackbox frame
        self.blackbox.record_frame(
            t_s=new_snap.sim_time_s if not self.transport.is_real_hardware else new_snap.timestamp_s,
            fsm_state=self.fsm.state.value,
            active_policy=self.gated.active_mode,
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

    def _control_loop(self) -> None:
        dt = self.cfg.low_level_dt
        next_t = time.monotonic()
        ticks = 0
        win_t = next_t
        while not self._stop_evt.is_set():
            try:
                self.step_control_once(substeps=1, now=time.monotonic())
            except Exception as exc:
                self._last_error = f"底层控制异常: {exc}"
                if self.fsm.state != DeployState.E_STOP:
                    self.emergency_stop(self._last_error)
                else:
                    self._stop_evt.wait(0.05)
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
            "reverse_mps": self.cfg.biped_reverse_mps if self.real_limits else None,
            "deploy_mode": self.deploy_mode,
            "servo_mode": self.servo_mode,
            "torque_scale": self.torque_scale,
            "static_kp_scale": self.fsm.static_kp_scale if self.fsm.state == DeployState.STAND_UP else None,
            "mirror_twin": self.mirror_twin,
            "mirror_ok": self.mirror_ok,
            "disable_error": self.disable_error,
            "micro_passed": sorted(self.micro_passed),
            "active_policy": self.gated.active_mode,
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
                "armed": gp_armed,
                "active": gp_active,
                "link_healthy": self._gamepad_link_ok,
                "error": self._gamepad_link.error if self.transport.is_real_hardware else gp.error,
                "deadzone": round(self.gamepad_backend.mapping.deadzone, 3) if self.gamepad_backend else 0.12,
                "filter_alpha": round(self.gamepad_backend.mapping.filter_alpha, 3) if self.gamepad_backend else 0.30,
            },
        }
