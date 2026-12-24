"""Unified real-hardware-equivalent transport layer for Stage 05 (`05-real-deploy`).

All three transports implement the exact same `RobotHardwareInterface` so the exact same
`DeployRuntime` (ObsAdapter -> policy_core -> FSM -> SafetyArbiter -> Watchdog -> Blackbox)
runs identically on:
  1. `TwinDeployTransport`  : Digital Twin (`:8082` Viser / `:8083` Bridge `/api/deploy/*`)
  2. `LocalSimTransport`    : In-process `DeploySimRig` (headless CI / offline fallback)
  3. `RealHardwareTransport`: Physical 2× USB2CANFD_D (20 DM) + DSPower TTL (3 Servos) + HI13 IMU

Hardware safety redline:
  - Opening `RealHardwareTransport` NEVER enables any motor or servo torque!
  - `emergency_disable_all(repeats=3)` immediately broadcasts 3x 0xFD to all 20 DM motors
    and writes torque=0 (0x28=0) to all 3 DSPower servos.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import http.client
import json
import math
import threading
import time
from typing import Any, Mapping, Sequence
from urllib.parse import urlparse

import numpy as np

from ._paths import REPO_ROOT, bootstrap_paths

bootstrap_paths()

from .field_validation import firmware_timeout_error
from .config import DeployConfig, JointDeploySpec  # noqa: E402

BRIDGE_DISCOVERY_PATH = REPO_ROOT / "digital_twin" / "logs" / ".twin_bridge.json"


@dataclass(frozen=True)
class MitCommand:
    kp: float
    kd: float
    q_des: float
    dq_des: float = 0.0
    tau_ff: float = 0.0

    def as_list(self) -> list[float]:
        return [float(self.kp), float(self.kd), float(self.q_des), float(self.dq_des), float(self.tau_ff)]


def motor_state_matches(err: int, tx_id: int, enabled: bool) -> bool:
    """BUG-017: some firmware ORs the full slave ID into the status byte.

    Even upper nibbles preserve bit zero. An odd upper nibble matching the
    status is ambiguous and must never certify a disable acknowledgement.
    """
    hi = tx_id >> 4
    if err >= 8:
        return False
    if enabled:
        return err == 1 or (not hi & 1 and err == (hi | 1))
    return err == 0 or (not hi & 1 and err == hi)


@dataclass
class DmMotorState:
    name: str
    q: float = 0.0
    dq: float = 0.0
    tau: float = 0.0
    t_mos: float = 0.0
    t_rotor: float = 0.0
    err: int = 0
    online: bool = False
    enabled: bool = False
    age_ms: float = 9999.0


@dataclass
class ServoState:
    name: str
    servo_id: int
    q: float = 0.0
    dq: float = 0.0
    raw_ticks: int = 2048
    voltage: float = 0.0
    temp: float = 0.0
    status: int = 0
    torque_enabled: bool = False
    online: bool = False
    age_ms: float = 9999.0
    calibrated: bool = True
    error: str = ""


@dataclass
class ImuState:
    quat_wxyz: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64))
    gyro_rad_s: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    acc_m_s2: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 9.81], dtype=np.float64))
    rate_hz: float = 0.0
    online: bool = False
    age_ms: float = 9999.0


@dataclass
class HardwareSnapshot:
    timestamp_s: float
    sim_time_s: float
    q_policy: np.ndarray
    dq_policy: np.ndarray
    tau_policy: np.ndarray
    t_mos_policy: np.ndarray
    t_rotor_policy: np.ndarray
    err_policy: np.ndarray
    online_policy: np.ndarray
    dm_motors: dict[str, DmMotorState]
    servos: dict[str, ServoState]
    imu: ImuState
    base_pos_w: np.ndarray | None = None
    contacts_count: int = 0
    source: str = "sim"

    @property
    def dm_online_count(self) -> int:
        return sum(1 for m in self.dm_motors.values() if m.online)

    @property
    def dm_max_age_ms(self) -> float:
        if not self.dm_motors:
            return 9999.0
        return max(m.age_ms for m in self.dm_motors.values())

    @property
    def servo_online_count(self) -> int:
        return sum(1 for s in self.servos.values() if s.online)


def _pack_snapshot_from_dict(
    cfg: DeployConfig,
    raw: dict[str, Any],
    *,
    source: str,
) -> HardwareSnapshot:
    n = len(cfg.policy_joints)
    q_pol = np.zeros(n, dtype=np.float32)
    dq_pol = np.zeros(n, dtype=np.float32)
    tau_pol = np.zeros(n, dtype=np.float32)
    t_mos = np.zeros(n, dtype=np.float32)
    t_rot = np.zeros(n, dtype=np.float32)
    err = np.zeros(n, dtype=np.int32)
    online = np.zeros(n, dtype=bool)

    dm_raw = raw.get("dm_motors", {}) or {}
    dm_map: dict[str, DmMotorState] = {}
    for j in cfg.dm_joints:
        e = dm_raw.get(j.name, {})
        ms = DmMotorState(
            name=j.name,
            q=float(e.get("q", 0.0)),
            dq=float(e.get("dq", 0.0)),
            tau=float(e.get("tau", 0.0)),
            t_mos=float(e.get("t_mos", 0.0)),
            t_rotor=float(e.get("t_rotor", 0.0)),
            err=int(e.get("err", 0)),
            online=bool(e.get("online", False)),
            enabled=bool(e.get("enabled", False)),
            age_ms=float(e.get("age_ms", 0.0 if e.get("online", False) else 9999.0)),
        )
        dm_map[j.name] = ms
        p = j.policy_idx
        q_pol[p] = ms.q
        dq_pol[p] = ms.dq
        tau_pol[p] = ms.tau
        t_mos[p] = ms.t_mos
        t_rot[p] = ms.t_rotor
        err[p] = ms.err
        online[p] = ms.online

    sv_raw = raw.get("servos", {}) or {}
    sv_map: dict[str, ServoState] = {}
    for j in cfg.servo_joints:
        e = sv_raw.get(j.name, {})
        ss = ServoState(
            name=j.name,
            servo_id=int(e.get("id", j.servo_id or 0)),
            q=float(e.get("q", 0.0)),
            dq=float(e.get("dq", 0.0)),
            raw_ticks=int(e.get("raw_ticks", 2048)),
            voltage=float(e.get("voltage", 0.0)),
            temp=float(e.get("temp", 0.0)),
            status=int(e.get("status", 0)),
            torque_enabled=bool(e.get("torque_enabled", False)),
            online=bool(e.get("online", False)),
            age_ms=float(e.get("age_ms", 0.0 if e.get("online", False) else 9999.0)),
        )
        sv_map[j.name] = ss
        p = j.policy_idx
        q_pol[p] = ss.q
        dq_pol[p] = ss.dq
        tau_pol[p] = 0.0
        t_mos[p] = ss.temp
        err[p] = ss.status
        online[p] = ss.online

    imu_raw = raw.get("imu", {}) or {}
    imu = ImuState(
        quat_wxyz=np.asarray(imu_raw.get("quat_wxyz", [1.0, 0.0, 0.0, 0.0]), dtype=np.float64),
        gyro_rad_s=np.asarray(imu_raw.get("gyro_rad_s", [0.0, 0.0, 0.0]), dtype=np.float64),
        acc_m_s2=np.asarray(imu_raw.get("acc_m_s2", [0.0, 0.0, 9.81]), dtype=np.float64),
        rate_hz=float(imu_raw.get("rate_hz", 0.0)),
        online=bool(imu_raw.get("online", False)),
        age_ms=float(imu_raw.get("age_ms", 0.0 if imu_raw.get("online", False) else 9999.0)),
    )
    bp = raw.get("base_pos_w")
    return HardwareSnapshot(
        timestamp_s=float(raw.get("timestamp_s", time.monotonic())),
        sim_time_s=float(raw.get("sim_time_s", 0.0)),
        q_policy=q_pol,
        dq_policy=dq_pol,
        tau_policy=tau_pol,
        t_mos_policy=t_mos,
        t_rotor_policy=t_rot,
        err_policy=err,
        online_policy=online,
        dm_motors=dm_map,
        servos=sv_map,
        imu=imu,
        base_pos_w=np.asarray(bp, dtype=np.float64) if bp is not None else None,
        contacts_count=int(raw.get("contacts_count", 0)),
        source=source,
    )


def _validate_mit_batch(cfg: DeployConfig, commands: Mapping[str, MitCommand | Sequence[float]]) -> None:
    """Strictly validate MIT limits (separating DM3507 vs DM4310/P) before transmitting."""
    for name, raw_cmd in commands.items():
        j = cfg.by_name.get(name)
        if j is None or not j.is_dm_motor or j.mit_limits is None:
            continue
        if isinstance(raw_cmd, MitCommand):
            kp, kd, q, dq, tau = raw_cmd.kp, raw_cmd.kd, raw_cmd.q_des, raw_cmd.dq_des, raw_cmd.tau_ff
        else:
            kp, kd, q, dq, tau = (float(v) for v in raw_cmd)
        if not all(math.isfinite(v) for v in (kp, kd, q, dq, tau)):
            raise ValueError(f"Non-finite MIT command for {name}")
        lim = j.mit_limits
        if not (lim.kp_min <= kp <= lim.kp_max and lim.kd_min <= kd <= lim.kd_max):
            raise ValueError(f"MIT gain out of range for {name}: kp={kp}, kd={kd}")
        qm = j.motor_zero_rad + j.direction * q
        dqm = j.direction * dq
        taum = j.direction * tau
        if abs(qm) > lim.p_max or abs(dqm) > lim.v_max or abs(taum) > lim.t_max:
            raise ValueError(
                f"MIT limit violation on {name} ({j.actuator}): qm={qm:.3f}/{lim.p_max}, "
                f"dqm={dqm:.3f}/{lim.v_max}, taum={taum:.3f}/{lim.t_max}"
            )


class RobotHardwareInterface:
    """Common contract shared by Twin deploy simulation, local MuJoCo sim, and real hardware."""

    backend_name: str = "base"
    is_real_hardware: bool = False

    def __init__(self, cfg: DeployConfig) -> None:
        self.cfg = cfg
        self._is_open = False

    @property
    def is_open(self) -> bool:
        return self._is_open

    def open(self) -> None:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError

    def read_snapshot(self) -> HardwareSnapshot:
        raise NotImplementedError

    def enable_motors(self, joint_names: Sequence[str] | None = None) -> list[str]:
        raise NotImplementedError

    def disable_all(self, repeats: int = 3) -> HardwareSnapshot:
        raise NotImplementedError

    def emergency_disable_all(self, repeats: int = 3) -> None:
        """Fast lock-safe emergency disable (3x 0xFD + servo torque OFF)."""
        self.disable_all(repeats=repeats)

    def clear_faults(self, joint_names: Sequence[str] | None = None) -> None:
        pass

    def send_mit_batch(
        self,
        commands: Mapping[str, MitCommand | Sequence[float]],
        *,
        servo_targets: Mapping[str, float] | None = None,
        servo_mode: str = "hold_zero",
        torque_scale: float = 1.0,
        substeps: int = 1,
        wait_ms: float = 0.0,
    ) -> HardwareSnapshot:
        raise NotImplementedError

    def send_servo_targets(self, targets_rad: Mapping[str, float], *, mode: str = "hold_zero") -> None:
        pass

    def set_servo_torque(self, servo_ids: Sequence[int] | None, enabled: bool) -> dict[int, bool]:
        return {}

    def read_motor_registers(self, joint_name: str) -> dict[str, Any]:
        return {}

    def set_imu_mount_rpy_deg(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> None:
        pass

    def zero_imu_yaw(self) -> None:
        pass

    def reset_sim(self, posture: str = "biped") -> HardwareSnapshot:
        raise NotImplementedError("reset_sim() is only available on simulation transports")


# ---------------------------------------------------------------------------
# 1. Local In-Process MuJoCo Transport
# ---------------------------------------------------------------------------


class LocalSimTransport(RobotHardwareInterface):
    backend_name = "local_sim"
    is_real_hardware = False

    def __init__(
        self,
        cfg: DeployConfig,
        *,
        start_posture: str = "biped",
        head_backlash: bool = True,
        head_backlash_deg: float = 1.0,
    ) -> None:
        super().__init__(cfg)
        self.start_posture = start_posture
        self.head_backlash = head_backlash
        self.head_backlash_deg = head_backlash_deg
        self._rig = None
        self._imu_mount_rpy = [0.0, 0.0, 0.0]

    def open(self) -> None:
        from digital_twin.core.deploy_sim_rig import DeploySimRig

        if self._rig is None:
            self._rig = DeploySimRig(
                bundle_dir=self.cfg.bundle_dir,
                start_posture=self.start_posture,
                head_backlash=self.head_backlash,
                head_backlash_deg=self.head_backlash_deg,
            )
        self._is_open = True

    def close(self) -> None:
        if self._rig is not None:
            try:
                self._rig.disable_all(repeats=3)
            except Exception:
                pass
        self._is_open = False

    def _ensure_rig(self):
        if self._rig is None:
            self.open()
        return self._rig

    def read_snapshot(self) -> HardwareSnapshot:
        rig = self._ensure_rig()
        return _pack_snapshot_from_dict(self.cfg, rig.get_hardware_state(), source=self.backend_name)

    def enable_motors(self, joint_names: Sequence[str] | None = None) -> list[str]:
        return self._ensure_rig().enable_motors(joint_names)

    def disable_all(self, repeats: int = 3) -> HardwareSnapshot:
        raw = self._ensure_rig().disable_all(repeats=repeats)
        return _pack_snapshot_from_dict(self.cfg, raw, source=self.backend_name)

    def send_mit_batch(
        self,
        commands: Mapping[str, MitCommand | Sequence[float]],
        *,
        servo_targets: Mapping[str, float] | None = None,
        servo_mode: str = "hold_zero",
        torque_scale: float = 1.0,
        substeps: int = 1,
        wait_ms: float = 0.0,
    ) -> HardwareSnapshot:
        del wait_ms
        _validate_mit_batch(self.cfg, commands)
        dm_payload = {
            k: (v.as_list() if isinstance(v, MitCommand) else [float(x) for x in v])
            for k, v in commands.items()
        }
        raw = self._ensure_rig().step_mit(
            dm_payload,
            servo_targets,
            substeps=substeps,
            servo_mode=servo_mode,
            torque_scale=torque_scale,
        )
        return _pack_snapshot_from_dict(self.cfg, raw, source=self.backend_name)

    def send_servo_targets(self, targets_rad: Mapping[str, float], *, mode: str = "hold_zero") -> None:
        rig = self._ensure_rig()
        rig.set_servo_mode(mode)
        rig.last_servo_targets.update({k: float(v) for k, v in targets_rad.items()})

    def set_servo_torque(self, servo_ids: Sequence[int] | None, enabled: bool) -> dict[int, bool]:
        return self._ensure_rig().set_servo_torque(servo_ids, enabled)

    def read_motor_registers(self, joint_name: str) -> dict[str, Any]:
        return self._ensure_rig().read_registers(joint_name)

    def set_imu_mount_rpy_deg(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> None:
        self._imu_mount_rpy = [float(roll_deg), float(pitch_deg), float(yaw_deg)]

    def reset_sim(self, posture: str = "biped") -> HardwareSnapshot:
        raw = self._ensure_rig().reset(posture)
        return _pack_snapshot_from_dict(self.cfg, raw, source=self.backend_name)


# ---------------------------------------------------------------------------
# 2. Digital Twin Deploy Bridge Transport (HTTP/1.1 Keep-Alive -> :8083)
# ---------------------------------------------------------------------------


def resolve_deploy_bridge(twin_target: str | int = 8082, host: str = "127.0.0.1") -> tuple[str, int, int]:
    """Resolve `(bridge_host, bridge_port, viser_port)` for Digital Twin deploy endpoints."""
    t_str = str(twin_target).strip()
    p_host = host
    p_port = 8082
    if "://" in t_str:
        u = urlparse(t_str)
        p_host = u.hostname or host
        p_port = int(u.port or 8082)
    elif ":" in t_str:
        h_part, pt = t_str.rsplit(":", 1)
        p_host = h_part or host
        p_port = int(pt)
    else:
        p_port = int(t_str)

    def _probe(h: str, pt: int) -> dict[str, Any] | None:
        conn = None
        try:
            conn = http.client.HTTPConnection(h, int(pt), timeout=0.6)
            conn.request("GET", "/api/deploy/status")
            resp = conn.getresponse()
            body = resp.read()
            if resp.status == 200:
                doc = json.loads(body.decode("utf-8"))
                if isinstance(doc, dict) and doc.get("ok") is True and "bridge_port" in doc:
                    return doc
        except Exception:
            return None
        finally:
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass
        return None

    st = _probe(p_host, p_port)
    if st is not None:
        return p_host, p_port, int(st.get("viser_port", p_port - 1))

    if BRIDGE_DISCOVERY_PATH.is_file():
        try:
            meta = json.loads(BRIDGE_DISCOVERY_PATH.read_text(encoding="utf-8"))
            b_host = str(meta.get("host", p_host))
            b_port = int(meta.get("bridge_port", p_port + 1))
            v_port = int(meta.get("viser_port", p_port))
            if b_host == p_host and v_port == p_port and _probe(b_host, b_port) is not None:
                return b_host, b_port, v_port
        except Exception:
            pass

    cand = p_port + 1
    candidate = _probe(p_host, cand)
    if candidate and candidate.get("viser_port") == p_port:
        return p_host, cand, p_port


    return p_host, cand, p_port


class TwinDeployTransport(RobotHardwareInterface):
    backend_name = "twin_deploy"
    is_real_hardware = False

    def __init__(
        self,
        cfg: DeployConfig,
        *,
        twin_target: str | int = 8082,
        host: str = "127.0.0.1",
        start_posture: str = "biped",
        head_backlash: bool = True,
        timeout: float = 3.0,
    ) -> None:
        super().__init__(cfg)
        self.twin_target = twin_target
        self.host = host
        self.start_posture = start_posture
        self.head_backlash = head_backlash
        self.timeout = float(timeout)
        self.bridge_host = host
        self.bridge_port = 8083
        self.viser_port = 8082
        self._conn: http.client.HTTPConnection | None = None
        self._io_lock = threading.Lock()
        self._last_snapshot: HardwareSnapshot | None = None

    def _req(self, method: str, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        with self._io_lock:
            for attempt in range(2):
                try:
                    if self._conn is None:
                        self._conn = http.client.HTTPConnection(
                            self.bridge_host, self.bridge_port, timeout=self.timeout
                        )
                    body = (
                        json.dumps(payload or {}, ensure_ascii=False).encode("utf-8")
                        if method == "POST"
                        else None
                    )
                    headers = {"Connection": "keep-alive"}
                    if body is not None:
                        headers["Content-Type"] = "application/json"
                    self._conn.request(method, path, body=body, headers=headers)
                    resp = self._conn.getresponse()
                    raw = resp.read().decode("utf-8")
                    doc = json.loads(raw) if raw else {}
                    if resp.status >= 400:
                        raise RuntimeError(doc.get("error") or f"Twin deploy HTTP {resp.status}")
                    return doc
                except (OSError, http.client.HTTPException):
                    if self._conn is not None:
                        try:
                            self._conn.close()
                        except Exception:
                            pass
                        self._conn = None
                    if method != "GET" or attempt == 1:
                        raise
            raise RuntimeError("Twin deploy bridge unreachable")

    def open(self) -> None:
        self.bridge_host, self.bridge_port, self.viser_port = resolve_deploy_bridge(
            self.twin_target, self.host
        )
        doc = self._req(
            "POST",
            "/api/deploy/open",
            {
                "posture": self.start_posture,
                "bundle_dir": str(self.cfg.bundle_dir),
                "head_backlash": self.head_backlash,
                "label": "l0_real_deploy",
            },
        )
        self._last_snapshot = _pack_snapshot_from_dict(self.cfg, doc["state"], source=self.backend_name)
        self._is_open = True

    def close(self) -> None:
        try:
            if self._is_open:
                self._req("POST", "/api/deploy/close")
        except Exception:
            pass
        with self._io_lock:
            if self._conn is not None:
                try:
                    self._conn.close()
                except Exception:
                    pass
                self._conn = None
        self._is_open = False

    def read_snapshot(self) -> HardwareSnapshot:
        if self._last_snapshot is not None:
            return self._last_snapshot
        doc = self._req("POST", "/api/deploy/step", {"substeps": 1})
        if doc.get("state"):
            self._last_snapshot = _pack_snapshot_from_dict(self.cfg, doc["state"], source=self.backend_name)
            return self._last_snapshot
        raise RuntimeError("Digital Twin returned empty deploy state")

    def enable_motors(self, joint_names: Sequence[str] | None = None) -> list[str]:
        doc = self._req("POST", "/api/deploy/enable", {"joint_names": list(joint_names) if joint_names else None})
        return list(doc.get("enabled", []))

    def disable_all(self, repeats: int = 3) -> HardwareSnapshot:
        doc = self._req("POST", "/api/deploy/disable_all", {"repeats": int(repeats)})
        if doc.get("state"):
            self._last_snapshot = _pack_snapshot_from_dict(self.cfg, doc["state"], source=self.backend_name)
            return self._last_snapshot
        return self.read_snapshot()

    def send_mit_batch(
        self,
        commands: Mapping[str, MitCommand | Sequence[float]],
        *,
        servo_targets: Mapping[str, float] | None = None,
        servo_mode: str = "hold_zero",
        torque_scale: float = 1.0,
        substeps: int = 1,
        wait_ms: float = 0.0,
    ) -> HardwareSnapshot:
        del wait_ms
        _validate_mit_batch(self.cfg, commands)
        dm_payload = {
            k: (v.as_list() if isinstance(v, MitCommand) else [float(x) for x in v])
            for k, v in commands.items()
        }
        doc = self._req(
            "POST",
            "/api/deploy/step",
            {
                "dm_commands": dm_payload,
                "servo_targets": dict(servo_targets or {}),
                "servo_mode": servo_mode,
                "torque_scale": float(torque_scale),
                "substeps": int(substeps),
            },
        )
        if doc.get("state"):
            self._last_snapshot = _pack_snapshot_from_dict(self.cfg, doc["state"], source=self.backend_name)
        if not doc.get("ok", True):
            raise RuntimeError(doc.get("error") or "Twin deploy E-STOP active")
        if not doc.get("state"):
            raise RuntimeError("孪生步进未返回新状态")
        return self._last_snapshot

    def set_servo_torque(self, servo_ids: Sequence[int] | None, enabled: bool) -> dict[int, bool]:
        doc = self._req(
            "POST",
            "/api/deploy/set_servo_torque",
            {"servo_ids": list(servo_ids) if servo_ids else None, "enabled": bool(enabled)},
        )
        return {int(k): bool(v) for k, v in (doc.get("servo_torque") or {}).items()}

    def read_motor_registers(self, joint_name: str) -> dict[str, Any]:
        doc = self._req("POST", "/api/deploy/read_registers", {"joint_name": joint_name})
        return dict(doc.get("registers", {}))

    def reset_sim(self, posture: str = "biped") -> HardwareSnapshot:
        doc = self._req("POST", "/api/deploy/reset", {"posture": posture})
        self._last_snapshot = _pack_snapshot_from_dict(self.cfg, doc["state"], source=self.backend_name)
        return self._last_snapshot


def push_twin_mirror_frame(
    twin_target: str | int,
    payload: dict[str, Any],
    *,
    host: str = "127.0.0.1",
    timeout: float = 0.2,
) -> bool:
    """Non-critical best-effort telemetry mirror push into Digital Twin 3D view."""
    try:
        b_host, b_port, _ = resolve_deploy_bridge(twin_target, host)
        conn = http.client.HTTPConnection(b_host, b_port, timeout=timeout)
        try:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            conn.request("POST", "/api/deploy/mirror_push", body=body, headers={"Content-Type": "application/json"})
            resp = conn.getresponse()
            resp.read()
            return resp.status == 200
        finally:
            conn.close()
    except Exception:
        return False


# ---------------------------------------------------------------------------
# 3. Real Hardware Transport (2x USB2CANFD_D + DSPower TTL + HiPNUC HI13)
# ---------------------------------------------------------------------------


class RealHardwareTransport(RobotHardwareInterface):
    """Physical Pikachu V038 transport. NEVER enables torque automatically on open()."""

    backend_name = "real_hardware"
    is_real_hardware = True

    def __init__(self, cfg: DeployConfig, *, enable_servos: bool = True, enable_imu: bool = True) -> None:
        super().__init__(cfg)
        self.enable_servos = enable_servos
        self.enable_imu = enable_imu
        self._can_lock = threading.Lock()
        self._disable_lock = threading.Lock()
        self._disable_workers: list[threading.Thread] = []
        self._enable_active = threading.Event()
        self._enable_validation = None
        self._tx_inhibit = threading.Event()
        self._tx_inhibit.set()
        self._servo_io = threading.Lock()
        self._servo_rx: dict[str, float] = {}
        self._controllers: dict[str, Any] = {}
        self._motors: dict[str, Any] = {}
        self._joint_ctrl: dict[str, Any] = {}
        self._enabled_motors: set[str] = set()
        self._imu_driver: Any = None

        # Dedicated DSPower telemetry thread
        self._servo_lock = threading.Lock()
        self._servo_port: Any = None
        self._servo_stop = threading.Event()
        self._servo_thread: threading.Thread | None = None
        self._servo_states: dict[str, ServoState] = {
            j.name: ServoState(name=j.name, servo_id=int(j.servo_id or 0), calibrated=False) for j in cfg.servo_joints
        }

    def open(self) -> None:
        if self._is_open:
            return
        from DM_CAN import DM_Motor_Type, Motor
        from dmcan_fd import DMCanFDAdapter, DMCanFDController

        type_map = {
            "DM4310": DM_Motor_Type.DM4310,
            "DM4310P": DM_Motor_Type.DM4310P,
            "DM3507": DM_Motor_Type.DM3507,
        }
        bus_groups: dict[str, list[JointDeploySpec]] = {}
        for j in self.cfg.dm_joints:
            bus_groups.setdefault(j.bus, []).append(j)

        with self._can_lock:
            for bus_name, jlist in bus_groups.items():
                bcfg = self.cfg.buses[bus_name]
                channels = sorted({int(j.channel or 0) for j in jlist})
                adapter = DMCanFDAdapter(
                    channels=channels,
                    serial=str(bcfg.get("serial", "")).strip(),
                    canfd=bool(bcfg.get("canfd", False)),
                    brs=bool(bcfg.get("brs", False)),
                    nominal_bitrate=int(bcfg.get("can_bitrate", 1_000_000)),
                    data_bitrate=int(bcfg.get("data_bitrate", 5_000_000)),
                    enable_termination=bool(bcfg.get("enable_termination", True)),
                    low_latency=bool(bcfg.get("low_latency", True)),
                )
                adapter.open()
                adapter.motion_inhibit = self._tx_inhibit
                ctrl = DMCanFDController(adapter)
                ctrl.max_feedback_age_s = self.cfg.safety.can_timeout_ms / 1000
                self._controllers[bus_name] = ctrl
                for j in jlist:
                    mtype = type_map[j.actuator]
                    motor = Motor(mtype, int(j.tx_id or 0), int(j.rx_id or 0))
                    if j.mit_limits is not None:
                        ctrl.change_limit_param(mtype, j.mit_limits.p_max, j.mit_limits.v_max, j.mit_limits.t_max)
                    ctrl.addMotor(motor, channel=int(j.channel or 0))
                    self._motors[j.name] = motor
                    self._joint_ctrl[j.name] = ctrl
                    # Strictly read-only disable on open!
                    ctrl.send_special(motor, 0xFD)

        if self.enable_imu:
            try:
                from digital_twin.core.imu_driver import HipnucSerialImuDriver

                ic = self.cfg.imu_cfg
                self._imu_driver = HipnucSerialImuDriver(
                    port=str(ic.get("port", "/dev/usb_imu")),
                    baudrate=int(ic.get("baudrate", 115200)),
                    mount_rpy_deg=ic.get("mount_rpy_deg", [0.0, 0.0, 0.0]),
                )
                self._imu_driver.start()
            except Exception:
                self._imu_driver = None

        if self.enable_servos:
            self._open_servo_thread()

        self.release_inhibit()
        self._is_open = True

    def _open_servo_thread(self) -> None:
        try:
            import serial
            from importlib import import_module

            ds = import_module("01-motors.dspower.ds_bus")
            port = serial.Serial(
                ds.BUS["port"], ds.BUS["baudrate"], timeout=0.02, write_timeout=0.05, exclusive=True
            )
            self._servo_port = ds.Bus(port)
            self._force_servos_off()
            self._servo_stop.clear()
            self._servo_thread = threading.Thread(
                target=self._servo_worker, name="deploy-dspower", daemon=True
            )
            self._servo_thread.start()
        except Exception:
            if self._servo_port is not None:
                self._servo_port.port.close()
            self._servo_port = None
            raise

    def _servo_worker(self) -> None:
        # BUG-077: real servos remain torque-off until calibration is validated.
        period = 1.0 / self.cfg.servo_freq_hz
        bus = self._servo_port
        while not self._servo_stop.is_set():
            t0 = time.monotonic()
            # Poll telemetry for each servo
            for j in self.cfg.servo_joints:
                sid = int(j.servo_id or 0)
                try:
                    with self._servo_io:
                        status, pos_b = bus.query(sid, 0x38, 2)
                        v_status, v_b = bus.query(sid, 0x3E, 1)
                        t_status, t_b = bus.query(sid, 0x3F, 1)
                        tq_status, tq_b = bus.query(sid, 0x28, 1)
                    status |= v_status | t_status | tq_status
                    now = time.monotonic()
                    ticks = int.from_bytes(pos_b, "big", signed=False)
                    calibration_error = ""
                    try:
                        q_rad = self.servo_angle_rad(j.name, ticks)
                    except ValueError as exc:
                        # Keep raw telemetry available for torque-free calibration.
                        q_rad = 0.0
                        calibration_error = str(exc)
                    with self._servo_lock:
                        prev = self._servo_states[j.name]
                        dt = max(1e-3, now - self._servo_rx.get(j.name, t0))
                        self._servo_rx[j.name] = now
                        dq = (q_rad - prev.q) / dt if prev.online else 0.0
                        self._servo_states[j.name] = ServoState(
                            name=j.name,
                            servo_id=sid,
                            q=q_rad,
                            dq=dq,
                            raw_ticks=ticks,
                            voltage=v_b[0] / 10.0,
                            temp=float(t_b[0]),
                            status=int(status),
                            torque_enabled=bool(tq_b[0]),
                            online=True,
                            age_ms=0.0,
                            calibrated=not calibration_error,
                            error=calibration_error,
                        )
                except Exception:
                    with self._servo_lock:
                        prev = self._servo_states[j.name]
                        prev.online = False
                        prev.age_ms = min(9999.0, prev.age_ms + period * 1000.0)
            rem = period - (time.monotonic() - t0)
            if rem > 0:
                self._servo_stop.wait(rem)

    def servo_angle_rad(self, name: str, ticks: int) -> float:
        j = self.cfg.by_name[name]
        cal = self.cfg.dspower_cal.get(name, {})
        anchor = cal.get("anchor_ticks")
        offset = cal.get("offset_deg")
        if (cal.get("id") != j.servo_id or not isinstance(anchor, (int, float))
                or not 0 <= anchor <= 4095 or offset is None
                or not math.isfinite(float(offset)) or not 0 <= ticks <= 4095):
            raise ValueError(f"{name} 缺少有效舵机零位标定")
        return math.radians(float(offset) + j.direction * (ticks - anchor) * 360 / j.counts_per_turn)

    def _force_servos_off(self) -> None:
        bus = self._servo_port
        if bus is None:
            return
        from importlib import import_module

        ds = import_module("01-motors.dspower.ds_bus")
        failed = []
        if not self._servo_io.acquire(timeout=0.002):
            raise RuntimeError("舵机总线忙，关扭矩未确认")
        try:
            for j in self.cfg.servo_joints:
                try:
                    bus.send(ds.packet(j.servo_id, 3, 0x28, 0))
                    status, torque = bus.query(j.servo_id, 0x28, 1)
                    if status or len(torque) != 1 or torque[0] != 0:
                        raise RuntimeError("舵机扭矩关闭回读异常")
                except Exception:
                    failed.append(j.name)
        finally:
            self._servo_io.release()
        if failed:
            raise RuntimeError(f"舵机关扭矩发送失败 {failed}")

    def close(self) -> None:
        try:
            self.emergency_disable_all(repeats=3)
        except Exception:
            pass
        if self._enable_active.is_set() or any(t.is_alive() for t in self._disable_workers):
            raise RuntimeError("底层设备仍阻塞，保持失能锁存；使用物理急停后重启进程")
        self._servo_stop.set()
        if self._servo_thread is not None:
            self._servo_thread.join(timeout=1.0)
            self._servo_thread = None
        if self._servo_port is not None:
            try:
                self._servo_port.port.close()
            except Exception:
                pass
            self._servo_port = None
        if self._imu_driver is not None:
            try:
                self._imu_driver.stop()
            except Exception:
                pass
            self._imu_driver = None
        if not self._can_lock.acquire(timeout=self.cfg.safety.disable_timeout_ms / 1000):
            raise RuntimeError("CAN 操作未结束，保持失能锁存；使用物理急停后重启进程")
        try:
            for ctrl in self._controllers.values():
                try:
                    ctrl.close()
                except Exception:
                    pass
            self._controllers.clear()
            self._motors.clear()
            self._joint_ctrl.clear()
        finally:
            self._can_lock.release()
        self._is_open = False

    def _collect_snapshot(self) -> HardwareSnapshot:
        now = time.monotonic()
        n = len(self.cfg.policy_joints)
        q_pol = np.zeros(n, dtype=np.float32)
        dq_pol = np.zeros(n, dtype=np.float32)
        tau_pol = np.zeros(n, dtype=np.float32)
        t_mos = np.zeros(n, dtype=np.float32)
        t_rot = np.zeros(n, dtype=np.float32)
        err = np.zeros(n, dtype=np.int32)
        online = np.zeros(n, dtype=bool)
        dm_map: dict[str, DmMotorState] = {}

        for j in self.cfg.dm_joints:
            m = self._motors.get(j.name)
            if m is None:
                dm_map[j.name] = DmMotorState(name=j.name)
                continue
            q_m = float(m.getPosition())
            dq_m = float(m.getVelocity())
            tau_m = float(m.getTorque())
            r = float(j.external_ratio)
            q_r = j.direction * (q_m - j.motor_zero_rad) / r
            dq_r = j.direction * dq_m / r
            tau_r = j.direction * tau_m * r
            last_ts = float(getattr(m, "last_rx_time", 0.0))
            age_ms = (now - last_ts) * 1000.0 if last_ts > 0 else 9999.0
            is_on = age_ms < 250.0
            ms = DmMotorState(
                name=j.name,
                q=q_r,
                dq=dq_r,
                tau=tau_r,
                t_mos=float(m.getTempMos()),
                t_rotor=float(m.getTempRotor()),
                err=int(m.getError()),
                online=is_on,
                enabled=motor_state_matches(m.getError(), j.tx_id, True),
                age_ms=age_ms,
            )
            dm_map[j.name] = ms
            p = j.policy_idx
            q_pol[p], dq_pol[p], tau_pol[p] = q_r, dq_r, tau_r
            t_mos[p], t_rot[p], err[p], online[p] = ms.t_mos, ms.t_rotor, ms.err, is_on

        with self._servo_lock:
            sv_map = {k: ServoState(**vars(v)) for k, v in self._servo_states.items()}
            for key, state in sv_map.items():
                state.age_ms = max(0.0, (now - self._servo_rx.get(key, 0.0)) * 1000)
                state.online &= state.age_ms <= self.cfg.safety.servo_timeout_ms
        for j in self.cfg.servo_joints:
            ss = sv_map[j.name]
            p = j.policy_idx
            q_pol[p], dq_pol[p] = ss.q, ss.dq
            t_mos[p], err[p], online[p] = ss.temp, ss.status, ss.online

        imu_state = ImuState()
        if self._imu_driver is not None:
            r = self._imu_driver.get_latest()
            age_ms = (now - r.timestamp_s) * 1000.0 if r.timestamp_s > 0 else 9999.0
            imu_state = ImuState(
                quat_wxyz=np.asarray(r.quat_wxyz, dtype=np.float64),
                gyro_rad_s=np.asarray(r.gyro_rad_s, dtype=np.float64),
                acc_m_s2=np.asarray(r.acc_m_s2, dtype=np.float64),
                rate_hz=float(r.rate_hz),
                online=bool(r.connected and age_ms < 250.0),
                age_ms=age_ms,
            )

        return HardwareSnapshot(
            timestamp_s=now,
            sim_time_s=now,
            q_policy=q_pol,
            dq_policy=dq_pol,
            tau_policy=tau_pol,
            t_mos_policy=t_mos,
            t_rotor_policy=t_rot,
            err_policy=err,
            online_policy=online,
            dm_motors=dm_map,
            servos=sv_map,
            imu=imu_state,
            source=self.backend_name,
        )

    def read_snapshot(self) -> HardwareSnapshot:
        with self._can_lock:
            for ctrl in self._controllers.values():
                ctrl.refresh_batch([m for n, m in self._motors.items() if self._joint_ctrl[n] is ctrl])
                ctrl.recv()
            return self._collect_snapshot()

    def enable_motors(self, joint_names: Sequence[str] | None = None) -> list[str]:
        if self._enable_active.is_set():
            raise RuntimeError("使能请求正在进行")
        self._enable_active.set()
        try:
            return self._enable_motors_checked(joint_names)
        finally:
            self._enable_active.clear()

    def prepare_enable(self, joint_names=None) -> None:
        targets = list(self._motors) if joint_names is None else list(joint_names)
        self._enable_validation = None
        for name in targets:
            registers = self.read_motor_registers(name)
            error = firmware_timeout_error(self.cfg, name, registers, real=True)
            if error:
                raise RuntimeError(f"{name}: {error}")
        self._enable_validation = (tuple(targets), time.monotonic())

    def _enable_motors_checked(self, joint_names: Sequence[str] | None = None) -> list[str]:
        targets = list(self._motors) if joint_names is None else list(joint_names)
        validation, self._enable_validation = self._enable_validation, None
        if not validation or validation[0] != tuple(targets) or time.monotonic() - validation[1] > 1.0:
            raise RuntimeError("请先只读复核本次使能的固件断联保护")
        with self._can_lock:
            if not self.is_open or not targets or not set(targets) <= self._motors.keys():
                raise RuntimeError("实机未连接或使能对象无效")
            if self._tx_inhibit.is_set():
                raise RuntimeError("失能锁存未解除")
            for ctrl in self._controllers.values():
                ctrl.recv()
            for name in targets:
                motor = self._motors[name]
                if (not motor_state_matches(motor.getError(), motor.SlaveID, False)
                        or motor.getAgeMs() > self.cfg.safety.can_timeout_ms):
                    raise RuntimeError(f"{name} 失能状态无法确认")
            requested_at = {}
            for name in targets:
                if self._tx_inhibit.is_set():
                    raise RuntimeError("使能已被急停中断")
                motor = self._motors[name]
                ctrl = self._joint_ctrl[name]
                j = self.cfg.by_name[name]
                # Clear any retained position/feedforward before enabling, then send damping immediately.
                kd_damp_m = float(j.damping_kd) / (float(j.external_ratio) ** 2)
                ctrl.controlMIT(motor, 0.0, kd_damp_m, 0.0, 0.0, 0.0, recv_now=False)
                if self._tx_inhibit.is_set():
                    raise RuntimeError("使能已被急停中断")
                requested_at[name] = time.monotonic()
                ctrl.send_special(motor, 0xFC)
                ctrl.controlMIT(motor, 0.0, kd_damp_m, 0.0, 0.0, 0.0, recv_now=False)
                self._enabled_motors.add(name)
            self._wait_feedback(targets, enabled=True, requested_at=requested_at)
        return sorted(self._enabled_motors)

    def release_inhibit(self) -> None:
        with self._can_lock:
            if self._enabled_motors or self._enable_active.is_set() or any(t.is_alive() for t in self._disable_workers):
                raise RuntimeError("电机使能或失能操作尚未完成")
            self._tx_inhibit.clear()

    def _wait_feedback(self, names, *, enabled: bool, requested_at=None, controllers=None) -> None:
        pending = set(names)
        since = requested_at or {name: time.monotonic() for name in names}
        deadline = time.monotonic() + self.cfg.safety.can_timeout_ms / 1000
        controllers = list(self._controllers.values()) if controllers is None else controllers
        while pending:
            for ctrl in controllers:
                ctrl.recv()
            for name in list(pending):
                motor = self._motors[name]
                if (motor.last_rx_time >= since[name]
                        and 0 <= motor.getAgeMs() <= self.cfg.safety.can_timeout_ms
                        and motor_state_matches(motor.getError(), motor.SlaveID, enabled)):
                    pending.remove(name)
            if not pending:
                return
            if time.monotonic() >= deadline or (enabled and self._tx_inhibit.is_set()):
                raise RuntimeError(f"未确认电机状态 enabled={enabled}: {sorted(pending)}")
            time.sleep(0.0002)

    def disable_all(self, repeats: int = 3) -> HardwareSnapshot:
        self.emergency_disable_all(repeats=repeats)
        return self._collect_snapshot()

    def emergency_disable_all(self, repeats: int = 3) -> None:
        """Independent bus attempts; a blocked native SDK cannot delay the other buses."""
        self._tx_inhibit.set()
        if not self._disable_lock.acquire(blocking=False):
            raise RuntimeError("失能未确认：已有停机请求进行中")
        try:
            if any(t.is_alive() for t in self._disable_workers):
                raise RuntimeError("失能未确认：底层发送仍阻塞，请使用物理急停")
            errors = []
            results_lock = threading.Lock()
            def attempt(label, fn):
                try:
                    fn()
                except Exception as exc:
                    with results_lock:
                        errors.append(f"{label}: {exc}")
            def stop_bus(ctrl, names):
                requested_at = {}
                send_errors = []
                for _ in range(max(1, min(3, int(repeats)))):
                    for name in names:
                        try:
                            requested_at[name] = time.monotonic()
                            ctrl.send_special(self._motors[name], 0xFD)
                        except Exception as exc:
                            send_errors.append(str(exc))
                if self.is_open:
                    self._wait_feedback(names, enabled=False, requested_at=requested_at, controllers=[ctrl])
                if send_errors:
                    raise RuntimeError(send_errors[0])
            jobs = [(bus, lambda c=ctrl, ns=[n for n in self._motors if self._joint_ctrl[n] is ctrl]: stop_bus(c, ns))
                    for bus, ctrl in self._controllers.items()]
            jobs.append(("servo", self._force_servos_off))
            self._disable_workers = [threading.Thread(target=attempt, args=(label, fn),
                                                      name=f"disable-{label}", daemon=True)
                                     for label, fn in jobs]
            deadline = time.monotonic() + self.cfg.safety.disable_timeout_ms / 1000
            for worker in self._disable_workers:
                worker.start()
            for worker in self._disable_workers:
                worker.join(max(0.0, deadline - time.monotonic()))
            with results_lock:
                failures = list(errors)
            failures.extend(t.name + " 超过截止时间" for t in self._disable_workers if t.is_alive())
            if failures:
                raise RuntimeError("失能未确认，请立即使用物理急停！" + " / ".join(failures))
            self._enabled_motors.clear()
        finally:
            self._disable_lock.release()

    def clear_faults(self, joint_names: Sequence[str] | None = None) -> None:
        targets = [j.name for j in self.cfg.dm_joints] if joint_names is None else list(joint_names)
        with self._can_lock:
            for name in targets:
                m = self._motors.get(name)
                ctrl = self._joint_ctrl.get(name)
                if m is not None and ctrl is not None:
                    ctrl.clear_fault(m)

    def send_mit_batch(
        self,
        commands: Mapping[str, MitCommand | Sequence[float]],
        *,
        servo_targets: Mapping[str, float] | None = None,
        servo_mode: str = "hold_zero",
        torque_scale: float = 1.0,
        substeps: int = 1,
        wait_ms: float = 0.0,
    ) -> HardwareSnapshot:
        del torque_scale, substeps
        _validate_mit_batch(self.cfg, commands)
        with self._can_lock:
            if self._tx_inhibit.is_set() or not self._enabled_motors:
                raise RuntimeError("实机已失能")
            batches = {ctrl: [] for ctrl in self._controllers.values()}
            for name, raw_cmd in commands.items():
                j = self.cfg.by_name.get(name)
                m = self._motors.get(name)
                ctrl = self._joint_ctrl.get(name)
                if j is None or m is None or ctrl is None:
                    continue
                if isinstance(raw_cmd, MitCommand):
                    kp, kd, q_r, dq_r, tau_r = raw_cmd.kp, raw_cmd.kd, raw_cmd.q_des, raw_cmd.dq_des, raw_cmd.tau_ff
                else:
                    kp, kd, q_r, dq_r, tau_r = (float(v) for v in raw_cmd)
                r = float(j.external_ratio)
                r2 = r * r
                q_m = j.motor_zero_rad + j.direction * q_r * r
                dq_m = j.direction * dq_r * r
                tau_m = j.direction * tau_r / r
                kp_m = kp / r2
                kd_m = kd / r2
                if name in self._enabled_motors:
                    if not motor_state_matches(m.getError(), m.SlaveID, True):
                        raise RuntimeError(f"{name} 运行中丢失使能反馈")
                    batches[ctrl].append((m, kp_m, kd_m, q_m, dq_m, tau_m))
            for ctrl, batch in batches.items():
                if self._tx_inhibit.is_set():
                    raise RuntimeError("急停中断控制帧")
                if batch:
                    ctrl.controlMIT_batch(batch)
                idle = [m for n, m in self._motors.items()
                        if self._joint_ctrl[n] is ctrl and n not in self._enabled_motors]
                if idle:
                    ctrl.refresh_batch(idle)
            if wait_ms > 0:
                time.sleep(wait_ms / 1000.0)
            for ctrl in self._controllers.values():
                ctrl.recv()
            if servo_mode == "full" and servo_targets:
                self.send_servo_targets(servo_targets, mode="full")
            return self._collect_snapshot()

    def send_servo_targets(self, targets_rad: Mapping[str, float], *, mode: str = "full") -> None:
        if mode != "full":
            self._force_servos_off()
            return
        bus = self._servo_port
        if bus is None:
            return
        from importlib import import_module
        ds = import_module("01-motors.dspower.ds_bus")
        if not self._servo_io.acquire(timeout=0.002):
            return
        try:
            for j in self.cfg.servo_joints:
                if j.name not in targets_rad:
                    continue
                cal = self.cfg.dspower_cal.get(j.name, {})
                anchor = cal.get("anchor_ticks")
                offset = cal.get("offset_deg")
                if not isinstance(anchor, (int, float)) or offset is None:
                    continue
                deg = math.degrees(float(targets_rad[j.name]))
                ticks = int(round(anchor + j.direction * (deg - float(offset)) * j.counts_per_turn / 360.0))
                ticks = max(0, min(4095, ticks))
                bus.send(ds.packet(j.servo_id, 3, 0x2A, ticks & 0xFF, (ticks >> 8) & 0xFF))
        finally:
            self._servo_io.release()

    def set_servo_torque(self, servo_ids: Sequence[int] | None, enabled: bool) -> dict[int, bool]:
        if not enabled:
            self._force_servos_off()
            return {int(j.servo_id): False for j in self.cfg.servo_joints}
        bus = self._servo_port
        if bus is None:
            return {int(j.servo_id): False for j in self.cfg.servo_joints}
        from importlib import import_module
        ds = import_module("01-motors.dspower.ds_bus")
        target_ids = {int(j.servo_id) for j in self.cfg.servo_joints} if servo_ids is None else {int(x) for x in servo_ids}
        out: dict[int, bool] = {}
        if not self._servo_io.acquire(timeout=0.005):
            raise RuntimeError("舵机总线忙，无法使能舵机扭矩")
        try:
            for j in self.cfg.servo_joints:
                sid = int(j.servo_id)
                if sid in target_ids:
                    bus.send(ds.packet(sid, 3, 0x28, 1))
                    out[sid] = True
        finally:
            self._servo_io.release()
        return out

    def read_motor_registers(self, joint_name: str) -> dict[str, Any]:
        from DM_CAN import DM_variable

        m = self._motors.get(joint_name)
        ctrl = self._joint_ctrl.get(joint_name)
        if m is None or ctrl is None:
            return {}
        with self._can_lock:
            return {
                "CTRL_MODE": ctrl.read_motor_param(m, DM_variable.CTRL_MODE),
                "PMAX": ctrl.read_motor_param(m, DM_variable.PMAX),
                "VMAX": ctrl.read_motor_param(m, DM_variable.VMAX),
                "TMAX": ctrl.read_motor_param(m, DM_variable.TMAX),
                "TIMEOUT": ctrl.read_motor_param(m, DM_variable.TIMEOUT),
                "sw_ver": ctrl.read_motor_param(m, DM_variable.sw_ver),
                "SN": ctrl.read_motor_param(m, DM_variable.SN),
            }

    def set_imu_mount_rpy_deg(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> None:
        if self._imu_driver is not None:
            self._imu_driver.set_mount_rpy_deg(roll_deg, pitch_deg, yaw_deg)

    def zero_imu_yaw(self) -> None:
        if self._imu_driver is not None:
            self._imu_driver.zero_yaw()
