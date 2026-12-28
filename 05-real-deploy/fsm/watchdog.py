"""Defense #3: Independent multi-channel watchdog & OS signal/exit immediate motor disable.

Software actions (physical stopping requires firmware and independent power cutoff):
  - When gamepad signal drops (`disable_on_gamepad_loss=True`), CAN drops, control loop hangs,
    or process receives SIGINT/SIGTERM/SIGHUP / exits / hits an uncaught exception:
    immediately invokes `on_emergency_disable(reason)` (3x 0xFD + servo torque OFF + E_STOP).
  - When policy thread stalls (> 60 ms) or IMU times out (> 50 ms) while active:
    invokes `on_soft_trip(reason)` (-> DAMPING_LATCHED soft landing -> 0xFD).
"""

from __future__ import annotations

import atexit
import math
from dataclasses import dataclass, field
import signal
import threading
import time
from typing import Callable

from runtime.config import SafetyThresholds


@dataclass
class ChannelHealth:
    name: str
    last_ts: float = 0.0
    age_ms: float = 0.0
    timeout_ms: float = 100.0
    status: str = "idle"      # idle | ok | warn | trip
    detail: str = ""
    consecutive_drops: int = 0

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "age_ms": round(self.age_ms, 1),
            "timeout_ms": round(self.timeout_ms, 1),
            "status": self.status,
            "detail": self.detail,
            "consecutive_drops": self.consecutive_drops,
        }


class MultiChannelWatchdog:
    """Independent 100 Hz monitor thread + OS signal & atexit safety net."""

    def __init__(
        self,
        thresholds: SafetyThresholds,
        *,
        on_emergency_disable: Callable[[str], None],
        on_soft_trip: Callable[[str], None],
        is_armed_fn: Callable[[], bool],
        is_policy_active_fn: Callable[[], bool],
        install_process_hooks: bool = True,
        arming_started_fn: Callable[[], float] = lambda: 0.0,
    ) -> None:
        self._arming_started = arming_started_fn
        self.thresholds = thresholds
        self._on_estop = on_emergency_disable
        self._on_soft_trip = on_soft_trip
        self._is_armed = is_armed_fn
        self._is_policy_active = is_policy_active_fn
        self._install_process_hooks = install_process_hooks

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._hooks_installed = False
        self._prev_sig_handlers: dict[int, object] = {}
        self._prev_excepthook = None
        self._disabled_once = False

        # Heartbeat state
        self._control_ts: float = 0.0
        self._policy_ts: float = 0.0
        self._can_ts: float = 0.0
        self._can_drops: int = 0
        self._can_worst_joint: str = ""
        self._imu_ts: float = 0.0
        self._imu_valid = False
        self._imu_norm_err: float = 0.0
        self._servo_ts: float = 0.0
        self._servo_required: bool = False
        self._gamepad_ts: float = 0.0
        self._gamepad_was_connected: bool = False
        self._gamepad_connected: bool = False
        self._require_gamepad: bool = False
        self._last_trip_reason: str = ""
        self._last_trip_kind: str = ""
        self._estop_latched: bool = False

        self.channels: dict[str, ChannelHealth] = {
            "control": ChannelHealth("control", timeout_ms=thresholds.control_heartbeat_timeout_ms),
            "policy": ChannelHealth("policy", timeout_ms=thresholds.policy_heartbeat_timeout_ms),
            "can": ChannelHealth("can", timeout_ms=thresholds.can_timeout_ms),
            "imu": ChannelHealth("imu", timeout_ms=thresholds.imu_timeout_ms),
            "servo": ChannelHealth("servo", timeout_ms=thresholds.servo_timeout_ms),
            "gamepad": ChannelHealth("gamepad", timeout_ms=thresholds.gamepad_timeout_ms),
        }

    # --- Heartbeat feeds ---
    def kick_control(self, now: float | None = None) -> None:
        ts = time.monotonic() if now is None else now
        with self._lock:
            self._control_ts = ts

    def kick_policy(self, now: float | None = None) -> None:
        ts = time.monotonic() if now is None else now
        with self._lock:
            self._policy_ts = ts

    def update_can(
        self,
        *,
        ok: bool,
        max_age_ms: float = 0.0,
        worst_joint: str = "",
        now: float | None = None,
    ) -> None:
        ts = time.monotonic() if now is None else now
        with self._lock:
            if worst_joint:
                self._can_worst_joint = str(worst_joint)
            if ok:
                self._can_ts = ts - max(0.0, max_age_ms) / 1000.0
                self._can_drops = 0
            else:
                self._can_drops += 1

    def update_imu(
        self,
        *,
        connected: bool,
        quat_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
        quat_norm: float = 1.0,
        sample_ts: float | None = None,
        now: float | None = None,
    ) -> None:
        ts = time.monotonic() if now is None else now
        with self._lock:
            stamp = ts if sample_ts is None else sample_ts
            self._imu_valid = bool(connected and math.isfinite(quat_norm)
                                   and all(math.isfinite(v) for v in quat_wxyz)
                                   and math.isfinite(stamp) and 0 < stamp <= ts)
            if self._imu_valid:
                self._imu_ts = max(self._imu_ts, stamp)
                self._imu_norm_err = abs(float(quat_norm) - 1.0)

    def update_servo(self, *, connected: bool, required: bool = False, now: float | None = None) -> None:
        ts = time.monotonic() if now is None else now
        with self._lock:
            self._servo_required = bool(required)
            if connected:
                self._servo_ts = ts

    def update_gamepad(
        self,
        *,
        connected: bool,
        require_gamepad: bool = False,
        now: float | None = None,
    ) -> None:
        ts = time.monotonic() if now is None else now
        disconnect_trip = False
        with self._lock:
            self._require_gamepad = bool(require_gamepad)
            if connected:
                self._gamepad_ts = ts
                self._gamepad_was_connected = True
                self._gamepad_connected = True
            else:
                if self._gamepad_was_connected and self._gamepad_connected:
                    disconnect_trip = True
                self._gamepad_connected = False
        if disconnect_trip and self.thresholds.disable_on_gamepad_loss and self._is_armed():
            self._fire_estop("遥控器/手柄信号突然断开，已第一时间关闭电机使能")

    def reset_latches(self, now: float | None = None) -> None:
        with self._lock:
            self._disabled_once = False
            self._estop_latched = False
            self._last_trip_reason = ""
            self._last_trip_kind = ""
            self._can_drops = 0

    def _fire_estop(self, reason: str) -> None:
        with self._lock:
            if self._estop_latched:
                return
            self._estop_latched = True
            self._last_trip_reason = reason
            self._last_trip_kind = "estop"
        self._on_estop(reason)

    def _fire_soft_trip(self, reason: str) -> None:
        with self._lock:
            if not self._last_trip_reason:
                self._last_trip_reason = reason
                self._last_trip_kind = "damping"
        self._on_soft_trip(reason)

    def check_once(self, now: float | None = None) -> tuple[str | None, str]:
        """Run one deterministic watchdog sweep. Returns `(trip_kind, reason)` or `(None, '')`."""
        ts = time.monotonic() if now is None else now
        armed = bool(self._is_armed())
        pol_active = bool(self._is_policy_active())
        th = self.thresholds

        with self._lock:
            arming = self._arming_started()
            if arming and (ts - arming) * 1000 > th.enable_timeout_ms:
                return "estop", "电机使能握手超时"
            if armed and (self._control_ts <= 0 or self._can_ts <= 0):
                return "estop", "使能期间缺少控制/CAN 心跳"
            if pol_active and (not self._imu_valid or self._imu_ts <= 0):
                return "damping", "IMU 原始帧无效或未收到有效数据"
            if armed and self._require_gamepad and not self._gamepad_connected:
                return "estop", "遥控器链路未确认"
            # 1. Control loop heartbeat
            if self._control_ts > 0.0:
                age = max(0.0, (ts - self._control_ts) * 1000.0)
                ch = self.channels["control"]
                ch.last_ts, ch.age_ms = self._control_ts, age
                if armed and age > th.control_heartbeat_timeout_ms:
                    ch.status, ch.detail = "trip", f"底层主环超时 {age:.0f}ms"
                    trip = ("estop", f"底层控制主环卡死 ({age:.0f} ms > {th.control_heartbeat_timeout_ms:.0f} ms)")
                    self._last_trip_kind, self._last_trip_reason = trip
                    return trip
                ch.status, ch.detail = ("ok", "正常") if age <= th.control_heartbeat_timeout_ms else ("warn", f"{age:.0f}ms")
            else:
                self.channels["control"].status = "idle"

            # 2. CAN bus age & consecutive drops
            if self._can_ts > 0.0 or self._can_drops > 0:
                age = max(0.0, (ts - self._can_ts) * 1000.0) if self._can_ts > 0 else 9999.0
                ch = self.channels["can"]
                ch.last_ts, ch.age_ms, ch.consecutive_drops = self._can_ts, age, self._can_drops
                if armed and (age > th.can_timeout_ms or self._can_drops > th.can_max_consecutive_drops):
                    ch.status = "trip"
                    who = f"worst={self._can_worst_joint}, " if self._can_worst_joint else ""
                    ch.detail = f"{who}age={age:.0f}ms drops={self._can_drops}"
                    trip = ("estop", f"CAN 总线超时/丢帧 ({who}age={age:.0f}ms, drops={self._can_drops})")
                    self._last_trip_kind, self._last_trip_reason = trip
                    return trip
                ch.status = "ok" if age <= th.can_timeout_ms and self._can_drops == 0 else "warn"
                ch.detail = f"{self._can_worst_joint + ' ' if self._can_worst_joint and age > 20 else ''}age={age:.0f}ms"
            else:
                self.channels["can"].status = "idle"

            # 3. Gamepad heartbeat (immediate disable on signal loss while armed)
            gp = self.channels["gamepad"]
            gp_engaged = self._gamepad_connected or self._gamepad_was_connected or self._require_gamepad
            if gp_engaged and self._gamepad_ts > 0.0:
                age = max(0.0, (ts - self._gamepad_ts) * 1000.0)
                gp.last_ts, gp.age_ms = self._gamepad_ts, age
                if armed and th.disable_on_gamepad_loss and (
                    (self._gamepad_was_connected and not self._gamepad_connected)
                    or (self._gamepad_was_connected and age > th.gamepad_timeout_ms)
                    or (self._require_gamepad and age > th.gamepad_timeout_ms)
                ):
                    gp.status, gp.detail = "trip", f"断连/超时 {age:.0f}ms"
                    trip = ("estop", f"遥控器信号丢失/超时 ({age:.0f} ms > {th.gamepad_timeout_ms:.0f} ms)")
                    self._last_trip_kind, self._last_trip_reason = trip
                    return trip
                gp.status = "ok" if self._gamepad_connected and age <= th.gamepad_timeout_ms else "warn"
                gp.detail = "在线" if self._gamepad_connected else "未连接"
            else:
                gp.status = "idle"
                gp.detail = "未接入"

            # 4. Policy loop heartbeat
            pol = self.channels["policy"]
            if self._policy_ts > 0.0:
                age = max(0.0, (ts - self._policy_ts) * 1000.0)
                pol.last_ts, pol.age_ms = self._policy_ts, age
                if pol_active and age > th.policy_heartbeat_timeout_ms:
                    pol.status, pol.detail = "trip", f"策略心跳超时 {age:.0f}ms"
                    trip = ("damping", f"策略线程心跳超时 ({age:.0f} ms > {th.policy_heartbeat_timeout_ms:.0f} ms)")
                    self._last_trip_kind, self._last_trip_reason = trip
                    return trip
                pol.status, pol.detail = ("ok", "正常") if age <= th.policy_heartbeat_timeout_ms else ("warn", f"{age:.0f}ms")
            else:
                pol.status = "idle"

            # 5. IMU timeout / quat norm / freeze
            imu = self.channels["imu"]
            if self._imu_ts > 0.0:
                age = max(0.0, (ts - self._imu_ts) * 1000.0)
                imu.last_ts, imu.age_ms = self._imu_ts, age
                if pol_active and age > th.imu_timeout_ms:
                    imu.status, imu.detail = "trip", f"IMU 超时 {age:.0f}ms"
                    trip = ("damping", f"IMU 通信超时 ({age:.0f} ms > {th.imu_timeout_ms:.0f} ms)")
                    self._last_trip_kind, self._last_trip_reason = trip
                    return trip
                if pol_active and self._imu_norm_err > th.imu_quat_norm_tol:
                    imu.status, imu.detail = "trip", f"四元数模长异常 err={self._imu_norm_err:.3f}"
                    trip = ("damping", f"IMU 四元数模长异常 (err={self._imu_norm_err:.3f})")
                    self._last_trip_kind, self._last_trip_reason = trip
                    return trip
                imu.status, imu.detail = ("ok", "正常") if age <= th.imu_timeout_ms else ("warn", f"{age:.0f}ms")
            else:
                imu.status = "idle"

            # 6. Servo timeout (warn in readonly/hold_zero, soft-trip in full mode)
            sv = self.channels["servo"]
            if self._servo_ts > 0.0:
                age = max(0.0, (ts - self._servo_ts) * 1000.0)
                sv.last_ts, sv.age_ms = self._servo_ts, age
                if pol_active and self._servo_required and age > th.servo_timeout_ms:
                    sv.status, sv.detail = "trip", f"舵机超时 {age:.0f}ms"
                    trip = ("damping", f"DSPower 舵机超时 ({age:.0f} ms)")
                    self._last_trip_kind, self._last_trip_reason = trip
                    return trip
                sv.status, sv.detail = ("ok", "正常") if age <= th.servo_timeout_ms else ("warn", f"{age:.0f}ms")
            else:
                sv.status = "idle"

        return None, ""

    def _run_loop(self) -> None:
        while not self._stop_evt.is_set():
            kind, reason = self.check_once()
            if kind == "estop":
                if not self._estop_latched:
                    self._estop_latched = True
                    self._on_estop(reason)
            elif kind == "damping":
                self._on_soft_trip(reason)
            self._stop_evt.wait(0.01)

    def _emergency_exit_hook(self, reason: str) -> None:
        with self._lock:
            if self._disabled_once:
                return
            self._disabled_once = True
        try:
            self._on_estop(reason)
        except Exception:
            pass

    def install_hooks(self) -> None:
        if self._hooks_installed:
            return
        self._hooks_installed = True
        atexit.register(self._emergency_exit_hook, "进程退出 (atexit)，自动关闭电机使能")
        if threading.current_thread() is threading.main_thread():
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                try:
                    self._prev_sig_handlers[sig] = signal.getsignal(sig)

                    def _handler(signum, frame, _sig=sig):
                        self._emergency_exit_hook(f"收到系统信号 signal={signum}，立即关闭电机使能")
                        prev = self._prev_sig_handlers.get(_sig)
                        if callable(prev):
                            prev(signum, frame)
                        elif prev == signal.SIG_DFL:
                            signal.signal(_sig, signal.SIG_DFL)
                            signal.raise_signal(_sig)

                    signal.signal(sig, _handler)
                except (ValueError, OSError):
                    pass
        self._prev_excepthook = threading.excepthook

        def _thread_exc(args):
            self._emergency_exit_hook(f"后台线程未捕获异常 ({args.exc_type.__name__})，立即关闭电机使能")
            if self._prev_excepthook is not None:
                self._prev_excepthook(args)

        threading.excepthook = _thread_exc

    def uninstall_hooks(self) -> None:
        if not self._hooks_installed:
            return
        self._hooks_installed = False
        try:
            atexit.unregister(self._emergency_exit_hook)
        except Exception:
            pass
        if threading.current_thread() is threading.main_thread():
            for sig, prev in self._prev_sig_handlers.items():
                try:
                    signal.signal(sig, prev)
                except Exception:
                    pass
        self._prev_sig_handlers.clear()
        if self._prev_excepthook is not None:
            threading.excepthook = self._prev_excepthook
            self._prev_excepthook = None

    def start(self) -> None:
        if self._install_process_hooks:
            self.install_hooks()
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_loop, name="deploy-watchdog", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._install_process_hooks:
            self.uninstall_hooks()

    def status_dict(self) -> dict:
        with self._lock:
            return {
                "last_trip_kind": self._last_trip_kind,
                "last_trip_reason": self._last_trip_reason,
                "channels": {k: v.to_dict() for k, v in self.channels.items()},
                "disable_on_gamepad_loss": self.thresholds.disable_on_gamepad_loss,
            }
