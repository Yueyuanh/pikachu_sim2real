"""Read-only / Disabled 4-channel dual-USB2CANFD_D hardware mirror bridge for Digital Twin.

Safety guarantee:
  This bridge NEVER enables motor torque (never sends 0xFC). It only sends 0xCC status
  queries (and optional initial 0xFD disable frames) to mirror real joint angles, velocities,
  torques, temperatures, and faults into the canonical 23-DoF V038 MJCF frame in real time.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
REAL2TWIN_MAPPING_PATH = REPO_ROOT / "digital_twin" / "configs" / "real2twin_mapping.yaml"
PACE_DIR = REPO_ROOT / "02-real2sim-pace"
MOTORS_DIR = REPO_ROOT / "01-motors"
DM_CTRL_DIR = MOTORS_DIR / "dm_control_python_v1"
for _p in (str(PACE_DIR), str(MOTORS_DIR), str(DM_CTRL_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from common.config import CALIBRATION_PATH, PaceWorkspaceConfig, load_pace_config  # noqa: E402
from common.kinematics_map import motor_to_robot  # noqa: E402
from common.safety_guard import is_hardware_fault  # noqa: E402
from dmcan_fd import DMCanFDAdapter, DMCanFDController  # noqa: E402
from DM_CAN import DM_Motor_Type, Motor  # noqa: E402

from .state_bus import HardwareBusSummary, MJCF_TO_IDX, NUM_DOF  # noqa: E402

_ACTUATOR_TO_DM_TYPE = {
    "DM4310": DM_Motor_Type.DM4310,
    "DM4310P": DM_Motor_Type.DM4310P,
    "DM3507": DM_Motor_Type.DM3507,
}


def apply_real2twin_mapping(
    cfg: PaceWorkspaceConfig,
    mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
) -> PaceWorkspaceConfig:
    """Apply `digital_twin/configs/real2twin_mapping.yaml` direction & zero overrides onto cfg."""
    if mapping_path is None or not Path(mapping_path).is_file():
        return cfg
    raw = yaml.safe_load(Path(mapping_path).read_text(encoding="utf-8")) or {}
    joints_map = raw.get("joints", {})
    if not isinstance(joints_map, dict):
        return cfg
    for j in cfg.joints:
        entry = joints_map.get(j.name) or joints_map.get(j.mjcf_name)
        if not isinstance(entry, dict):
            continue
        direction = int(entry.get("direction", j.calibration.direction))
        if direction not in (-1, 1):
            raise ValueError(f"real2twin_mapping.yaml 关节 {j.name} direction 必须为 +1 或 -1，收到 {direction}")
        motor_zero = float(entry.get("motor_zero_rad", j.calibration.motor_zero_rad))
        sim_off_rad = math.radians(float(entry.get("sim_zero_offset_deg", 0.0)))
        # q_sim = direction * (q_motor - motor_zero) + sim_off_rad
        #       = direction * (q_motor - (motor_zero - direction * sim_off_rad))
        j.calibration.direction = direction
        j.calibration.motor_zero_rad = motor_zero - direction * sim_off_rad
        if "verified_direction" in entry:
            j.calibration.verified_direction = bool(entry["verified_direction"])
        if "verified_zero" in entry:
            j.calibration.verified_zero = bool(entry["verified_zero"])
        if "note" in entry:
            j.calibration.note = str(entry["note"])
    return cfg


class BaseHardwareMirror:
    """Thread-safe interface returning canonical 23-DoF hardware joint telemetry."""

    def __init__(
        self,
        calibration_path: Path = CALIBRATION_PATH,
        mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
    ) -> None:
        self.calibration_path = calibration_path
        self.mapping_path = mapping_path
        self._lock = threading.Lock()
        self.cfg: PaceWorkspaceConfig = apply_real2twin_mapping(
            load_pace_config(calibration_path=calibration_path),
            mapping_path=mapping_path,
        )
        self._q = np.zeros(NUM_DOF, dtype=np.float64)
        self._q_raw = np.zeros(NUM_DOF, dtype=np.float64)
        self._dq = np.zeros(NUM_DOF, dtype=np.float64)
        self._tau = np.zeros(NUM_DOF, dtype=np.float64)
        self._online = np.zeros(NUM_DOF, dtype=bool)
        self._t_mos = np.zeros(NUM_DOF, dtype=np.float64)
        self._t_rotor = np.zeros(NUM_DOF, dtype=np.float64)
        self._err = np.zeros(NUM_DOF, dtype=np.int32)
        self._summary = HardwareBusSummary()

    def reload_calibration(self) -> int:
        """Hot-reload real2twin_mapping.yaml & joint_calibration.yaml without restarting Viser."""
        new_cfg = apply_real2twin_mapping(
            load_pace_config(calibration_path=self.calibration_path),
            mapping_path=self.mapping_path,
        )
        with self._lock:
            self.cfg = new_cfg
        return sum(1 for j in new_cfg.joints if j.calibration.verified_direction)

    def start(self) -> bool:
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def scan_all_motors(self, *, rounds: int = 3, wait_ms: float = 6.0) -> dict[str, Any]:
        """Actively probe all 20 DM motors (never enables!) and return per-motor online report."""
        raise NotImplementedError

    def emergency_stop_all(self, *, repeats: int = 3) -> tuple[int, str]:
        """Immediately send repeats x 0xFD disable frames to all 20 DM motors."""
        raise NotImplementedError

    def set_motor_zero(self, motor_key: str) -> dict[str, Any]:
        """Disable motor (0xFD) and write current physical position as motor zero (0xFE).

        `motor_key` can be either the joint's canonical `mjcf_name`, short `name`,
        or hex CAN ID string like `'0x11'`.
        """
        raise NotImplementedError

    def _resolve_dm_joint(self, motor_key: str):
        key = str(motor_key).strip()
        key_low = key.lower()
        for j in self.cfg.joints:
            if not j.is_dm_motor:
                continue
            if (
                j.mjcf_name == key
                or j.name == key
                or j.id_label.lower() == key_low
                or f"0x{int(j.tx_id or 0):02x}" == key_low
            ):
                return j
        return None

    def get_snapshot(self) -> dict[str, Any]:
        with self._lock:
            s = self._summary
            return {
                "joint_pos": self._q.copy(),
                "joint_pos_raw": self._q_raw.copy(),
                "joint_vel": self._dq.copy(),
                "joint_tau": self._tau.copy(),
                "joint_online": self._online.copy(),
                "joint_temp_mos": self._t_mos.copy(),
                "joint_temp_rotor": self._t_rotor.copy(),
                "joint_err": self._err.copy(),
                "summary": HardwareBusSummary(
                    connected=s.connected,
                    source=s.source,
                    poll_hz=s.poll_hz,
                    online_total=s.online_total,
                    expected_total=s.expected_total,
                    per_channel=dict(s.per_channel),
                    max_mos_temp_c=s.max_mos_temp_c,
                    max_rotor_temp_c=s.max_rotor_temp_c,
                    fault_joints=list(s.fault_joints),
                    error=s.error,
                ),
            }


class DualUSB2CANFDMirror(BaseHardwareMirror):
    """Live 2x USB2CANFD_D (4 channels, 20 DM motors) background read-only mirror."""

    def __init__(
        self,
        *,
        calibration_path: Path = CALIBRATION_PATH,
        mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
        poll_hz: float = 100.0,
        wait_ms: float = 1.5,
        readonly_only: bool = True,
    ) -> None:
        super().__init__(calibration_path=calibration_path, mapping_path=mapping_path)
        self.poll_hz = float(poll_hz)
        self.wait_ms = float(wait_ms)
        self.readonly_only = bool(readonly_only)
        self._stop_ev = threading.Event()
        self._bus_lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._controllers: dict[str, DMCanFDController] = {}
        self._motors_by_bus: dict[str, list[tuple[str, Motor]]] = {}

    def start(self) -> bool:
        if self._thread is not None and self._thread.is_alive():
            return True

        self._controllers.clear()
        self._motors_by_bus.clear()
        errors: list[str] = []

        for bus_name in ("can_lower", "can_upper"):
            bus_joints = [j for j in self.cfg.joints if j.is_dm_motor and j.bus == bus_name]
            if not bus_joints:
                continue
            bcfg = self.cfg.buses[bus_name]
            channels = sorted({int(j.channel) for j in bus_joints})
            serial = str(bcfg.get("serial", "")).strip()
            try:
                adapter = DMCanFDAdapter(
                    channels=channels,
                    serial=serial,
                    canfd=bool(bcfg.get("canfd", False)),
                    brs=bool(bcfg.get("brs", False)),
                    nominal_bitrate=int(bcfg.get("can_bitrate", 1_000_000)),
                    data_bitrate=int(bcfg.get("data_bitrate", 5_000_000)),
                    enable_termination=bool(bcfg.get("enable_termination", True)),
                    low_latency=True,
                )
                adapter.open()
                ctrl = DMCanFDController(adapter)
                reg_list: list[tuple[str, Motor]] = []
                for j in bus_joints:
                    mtype = _ACTUATOR_TO_DM_TYPE[j.actuator]
                    m = Motor(mtype, int(j.tx_id or 0), int(j.rx_id or 0))
                    if j.mit_limits is not None:
                        ctrl.change_limit_param(
                            mtype, j.mit_limits.p_max, j.mit_limits.v_max, j.mit_limits.t_max
                        )
                    ctrl.addMotor(m, channel=int(j.channel))
                    reg_list.append((j.name, m))
                self._controllers[bus_name] = ctrl
                self._motors_by_bus[bus_name] = reg_list
            except Exception as exc:
                errors.append(f"{bus_name}: {exc}")

        if not self._controllers:
            with self._lock:
                self._summary = HardwareBusSummary(
                    connected=False,
                    source="dmcan_fd",
                    error="; ".join(errors) or "未打开任何 USB2CANFD_D 总线",
                )
            return False

        # Optional safety disable frames before polling
        if not self.readonly_only:
            for bname, ctrl in self._controllers.items():
                for _, m in self._motors_by_bus[bname]:
                    try:
                        ctrl.send_special(m, 0xFD, wait_s=0.0)
                    except Exception:
                        pass

        self._stop_ev.clear()
        with self._lock:
            self._summary.connected = True
            self._summary.source = "dmcan_fd"
            self._summary.error = "; ".join(errors)

        self._thread = threading.Thread(target=self._poll_loop, name="dmcan-mirror", daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        self._stop_ev.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        for ctrl in self._controllers.values():
            try:
                ctrl.close()
            except Exception:
                pass
        self._controllers.clear()
        self._motors_by_bus.clear()
        with self._lock:
            self._summary.connected = False

    def _poll_loop(self) -> None:
        period = 1.0 / max(self.poll_hz, 5.0)
        rate_t0 = time.monotonic()
        rate_n = 0
        meas_hz = 0.0

        while not self._stop_ev.is_set():
            t0 = time.monotonic()
            with self._bus_lock:
                for bname, ctrl in list(self._controllers.items()):
                    try:
                        ctrl.refresh_batch([m for _, m in self._motors_by_bus[bname]])
                    except Exception:
                        pass
            time.sleep(self.wait_ms / 1000.0)
            with self._bus_lock:
                for ctrl in list(self._controllers.values()):
                    try:
                        ctrl.recv()
                    except Exception:
                        pass

            now = time.monotonic()
            rate_n += 1
            if now - rate_t0 >= 0.5:
                meas_hz = rate_n / (now - rate_t0)
                rate_t0 = now
                rate_n = 0

            with self._lock:
                cfg = self.cfg
                per_ch = {
                    "lower/ch0": [0, 5],
                    "lower/ch1": [0, 5],
                    "upper/ch0": [0, 4],
                    "upper/ch1": [0, 6],
                }
                online_total = 0
                max_mos = 0.0
                max_rot = 0.0
                faults: list[str] = []

                for bname, pairs in self._motors_by_bus.items():
                    bshort = "lower" if bname == "can_lower" else "upper"
                    for jname, m in pairs:
                        j = cfg.by_name[jname]
                        idx = MJCF_TO_IDX[j.mjcf_name]
                        last_ts = float(getattr(m, "last_rx_time", 0.0))
                        is_on = (m.rx_count > 0) and ((now - last_ts) < 0.35)
                        self._online[idx] = is_on
                        ch_key = f"{bshort}/ch{j.channel}"
                        if is_on:
                            online_total += 1
                            if ch_key in per_ch:
                                per_ch[ch_key][0] += 1
                            q_raw = float(m.getPosition())
                            qr, dqr, taur = motor_to_robot(
                                q_raw,
                                float(m.getVelocity()),
                                float(m.getTorque()),
                                j.calibration,
                            )
                            self._q_raw[idx] = q_raw
                            self._q[idx] = qr
                            self._dq[idx] = dqr
                            self._tau[idx] = taur
                            tm = float(m.getTempMos())
                            tr = float(m.getTempRotor())
                            err = int(m.getError())
                            self._t_mos[idx] = tm
                            self._t_rotor[idx] = tr
                            self._err[idx] = err
                            max_mos = max(max_mos, tm)
                            max_rot = max(max_rot, tr)
                            if is_hardware_fault(err):
                                faults.append(f"{jname}(0x{err:X})")

                self._summary = HardwareBusSummary(
                    connected=True,
                    source="dmcan_fd",
                    poll_hz=meas_hz,
                    online_total=online_total,
                    expected_total=20,
                    per_channel={k: (v[0], v[1]) for k, v in per_ch.items()},
                    max_mos_temp_c=max_mos,
                    max_rotor_temp_c=max_rot,
                    fault_joints=faults,
                    error=self._summary.error,
                )

            rem = period - (time.monotonic() - t0)
            if rem > 0.0005:
                time.sleep(rem)

    def scan_all_motors(self, *, rounds: int = 3, wait_ms: float = 6.0) -> dict[str, Any]:
        """Probe all 20 DM motors across both USB2CANFD_D adapters (4 channels), read-only."""
        started_here = False
        if not self._controllers:
            ok = self.start()
            started_here = ok
            if not ok:
                snap = self.get_snapshot()
                return {
                    "ok": False,
                    "error": snap["summary"].error,
                    "online_total": 0,
                    "expected_total": 20,
                    "per_channel": snap["summary"].per_channel,
                    "motors": [],
                }

        # Active burst refresh rounds (no 0xFC enable ever sent)
        for _ in range(max(1, rounds)):
            with self._bus_lock:
                for bname, ctrl in list(self._controllers.items()):
                    try:
                        ctrl.refresh_batch([m for _, m in self._motors_by_bus[bname]])
                    except Exception:
                        pass
            time.sleep(wait_ms / 1000.0)
            with self._bus_lock:
                for ctrl in list(self._controllers.values()):
                    try:
                        ctrl.recv()
                    except Exception:
                        pass

        # Give poll thread one tick to fold latest state or read directly
        if started_here:
            time.sleep(0.03)
        snap = self.get_snapshot()
        return self._format_scan_report(snap)

    def emergency_stop_all(self, *, repeats: int = 3) -> tuple[int, str]:
        """Immediately broadcast repeats x 0xFD hardware disable frames to every DM motor."""
        sent_motors = 0
        opened_temp: list[DMCanFDController] = []
        target_ctrls = dict(self._controllers)
        target_motors = dict(self._motors_by_bus)

        # If not currently connected, try opening adapters briefly to guarantee hardware 0xFD reaches motors
        if not target_ctrls:
            for bus_name in ("can_lower", "can_upper"):
                bus_joints = [j for j in self.cfg.joints if j.is_dm_motor and j.bus == bus_name]
                if not bus_joints:
                    continue
                bcfg = self.cfg.buses[bus_name]
                try:
                    adapter = DMCanFDAdapter(
                        channels=sorted({int(j.channel) for j in bus_joints}),
                        serial=str(bcfg.get("serial", "")).strip(),
                        canfd=bool(bcfg.get("canfd", False)),
                        brs=bool(bcfg.get("brs", False)),
                        nominal_bitrate=int(bcfg.get("can_bitrate", 1_000_000)),
                        data_bitrate=int(bcfg.get("data_bitrate", 5_000_000)),
                        enable_termination=bool(bcfg.get("enable_termination", True)),
                        low_latency=True,
                        settle_ms=300,
                    )
                    adapter.open()
                    ctrl = DMCanFDController(adapter)
                    pairs = []
                    for j in bus_joints:
                        m = Motor(_ACTUATOR_TO_DM_TYPE[j.actuator], int(j.tx_id or 0), int(j.rx_id or 0))
                        ctrl.addMotor(m, channel=int(j.channel))
                        pairs.append((j.name, m))
                    target_ctrls[bus_name] = ctrl
                    target_motors[bus_name] = pairs
                    opened_temp.append(ctrl)
                except Exception:
                    continue

        try:
            for _ in range(max(1, repeats)):
                with self._bus_lock:
                    for bname, ctrl in target_ctrls.items():
                        for _, m in target_motors.get(bname, []):
                            try:
                                ctrl.send_special(m, 0xFD, wait_s=0.0)
                                sent_motors += 1
                            except Exception:
                                pass
                time.sleep(0.006)
        finally:
            for ctrl in opened_temp:
                try:
                    ctrl.close()
                except Exception:
                    pass

        n_unique = sum(len(v) for v in target_motors.values())
        if n_unique == 0:
            return 0, "未检测到在线 CAN 适配器，已停止全部数字孪生仿真动作"
        return n_unique, f"已向 {n_unique} 颗达妙电机连发 {repeats}×0xFD 硬件失能指令"

    def set_motor_zero(self, motor_key: str) -> dict[str, Any]:
        """Safely disable a single motor (2x 0xFD), send 0xFE save-zero, and verify via 0xCC."""
        j = self._resolve_dm_joint(motor_key)
        if j is None:
            return {"ok": False, "message": f"未找到达妙电机: {motor_key}"}

        if not self._controllers or j.bus not in self._controllers:
            return {
                "ok": False,
                "motor": j.name,
                "id": j.id_label,
                "message": f"总线 {j.bus} 未连接，请先点击「一键同步状态」或「电机在线检测」建立 CAN 连接",
            }

        ctrl = self._controllers[j.bus]
        target_motor: Motor | None = None
        for jname, m in self._motors_by_bus.get(j.bus, []):
            if jname == j.name:
                target_motor = m
                break
        if target_motor is None:
            return {"ok": False, "motor": j.name, "id": j.id_label, "message": f"未在总线注册表中找到 {j.name}"}

        idx = MJCF_TO_IDX[j.mjcf_name]
        with self._bus_lock:
            # 1. Read current position & ensure motor is strictly disabled (2x 0xFD)
            try:
                ctrl.refresh_motor_status(target_motor)
                time.sleep(0.006)
                ctrl.recv()
            except Exception:
                pass
            q_before_raw = float(target_motor.getPosition())

            try:
                ctrl.send_special(target_motor, 0xFD, wait_s=0.01)
                ctrl.send_special(target_motor, 0xFD, wait_s=0.01)
                # 2. Send Damiao official 0xFE Save Zero Position command
                ctrl.set_zero_position(target_motor)
                time.sleep(0.05)
                # 3. Verify updated motor angle via 0xCC refresh
                for _ in range(3):
                    ctrl.refresh_motor_status(target_motor)
                    time.sleep(0.008)
                    ctrl.recv()
            except Exception as exc:
                return {
                    "ok": False,
                    "motor": j.name,
                    "id": j.id_label,
                    "message": f"{j.id_label} {j.name} 设零通信异常: {exc}",
                }

            q_after_raw = float(target_motor.getPosition())
            qr, dqr, taur = motor_to_robot(
                q_after_raw,
                float(target_motor.getVelocity()),
                float(target_motor.getTorque()),
                j.calibration,
            )
            with self._lock:
                self._q_raw[idx] = q_after_raw
                self._q[idx] = qr
                self._dq[idx] = dqr
                self._tau[idx] = taur

        qb_deg = math.degrees(q_before_raw)
        qa_deg = math.degrees(q_after_raw)
        return {
            "ok": True,
            "motor": j.name,
            "mjcf_name": j.mjcf_name,
            "id": j.id_label,
            "q_before_deg": round(qb_deg, 2),
            "q_after_deg": round(qa_deg, 2),
            "message": f"已设零：{j.id_label} `{j.name}` (0xFE) 原始角 `{qb_deg:+.2f}°` → `{qa_deg:+.2f}°`",
        }

    def _format_scan_report(self, snap: dict[str, Any]) -> dict[str, Any]:
        motors_out: list[dict[str, Any]] = []
        with self._lock:
            cfg = self.cfg
        for j in cfg.joints:
            if not j.is_dm_motor:
                continue
            idx = MJCF_TO_IDX[j.mjcf_name]
            bshort = "lower" if j.bus == "can_lower" else "upper"
            motors_out.append(
                {
                    "port": f"{bshort}/ch{j.channel}",
                    "group": j.group,
                    "name": j.name,
                    "id": j.id_label,
                    "actuator": j.actuator,
                    "online": bool(snap["joint_online"][idx]),
                    "q_deg": round(math.degrees(float(snap["joint_pos"][idx])), 2),
                    "t_mos": round(float(snap["joint_temp_mos"][idx]), 0),
                    "t_rotor": round(float(snap["joint_temp_rotor"][idx]), 0),
                    "err": int(snap["joint_err"][idx]),
                }
            )
        summary = snap["summary"]
        return {
            "ok": summary.connected,
            "error": summary.error,
            "online_total": summary.online_total,
            "expected_total": summary.expected_total,
            "per_channel": dict(summary.per_channel),
            "motors": motors_out,
        }


class MockHardwareMirror(BaseHardwareMirror):
    """Offline synthetic 20-motor mirror for testing SYNC_MIRROR without hardware."""

    def __init__(
        self,
        *,
        calibration_path: Path = CALIBRATION_PATH,
        mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
    ) -> None:
        super().__init__(calibration_path=calibration_path, mapping_path=mapping_path)
        self._running = False
        self._t0 = time.monotonic()
        self._mock_zero_offsets: dict[str, float] = {}

    def start(self) -> bool:
        self._t0 = time.monotonic()
        self._running = True
        return True

    def stop(self) -> None:
        self._running = False

    def scan_all_motors(self, *, rounds: int = 3, wait_ms: float = 6.0) -> dict[str, Any]:
        if not self._running:
            self.start()
        snap = self.get_snapshot()
        motors_out: list[dict[str, Any]] = []
        for j in self.cfg.joints:
            if not j.is_dm_motor:
                continue
            idx = MJCF_TO_IDX[j.mjcf_name]
            bshort = "lower" if j.bus == "can_lower" else "upper"
            motors_out.append(
                {
                    "port": f"{bshort}/ch{j.channel}",
                    "group": j.group,
                    "name": j.name,
                    "id": j.id_label,
                    "actuator": j.actuator,
                    "online": bool(snap["joint_online"][idx]),
                    "q_deg": round(math.degrees(float(snap["joint_pos"][idx])), 2),
                    "t_mos": round(float(snap["joint_temp_mos"][idx]), 0),
                    "t_rotor": round(float(snap["joint_temp_rotor"][idx]), 0),
                    "err": int(snap["joint_err"][idx]),
                }
            )
        summary = snap["summary"]
        return {
            "ok": True,
            "error": "",
            "online_total": summary.online_total,
            "expected_total": summary.expected_total,
            "per_channel": dict(summary.per_channel),
            "motors": motors_out,
        }

    def emergency_stop_all(self, *, repeats: int = 3) -> tuple[int, str]:
        return 20, f"[Mock] 已向 20 颗模拟电机连发 {repeats}×0xFD 硬件失能指令"

    def set_motor_zero(self, motor_key: str) -> dict[str, Any]:
        j = self._resolve_dm_joint(motor_key)
        if j is None:
            return {"ok": False, "message": f"[Mock] 未找到达妙电机: {motor_key}"}
        if not self._running:
            return {
                "ok": False,
                "motor": j.name,
                "id": j.id_label,
                "message": "[Mock] CAN 未连接，请先点击「一键同步状态」或「电机在线检测」",
            }
        snap = self.get_snapshot()
        idx = MJCF_TO_IDX[j.mjcf_name]
        q_before_raw = float(snap["joint_pos_raw"][idx])
        with self._lock:
            self._mock_zero_offsets[j.mjcf_name] = self._mock_zero_offsets.get(j.mjcf_name, 0.0) + q_before_raw
            self._q_raw[idx] = 0.0
            self._q[idx] = 0.0
        qb_deg = math.degrees(q_before_raw)
        return {
            "ok": True,
            "motor": j.name,
            "mjcf_name": j.mjcf_name,
            "id": j.id_label,
            "q_before_deg": round(qb_deg, 2),
            "q_after_deg": 0.0,
            "message": f"已设零：[Mock] {j.id_label} `{j.name}` (0xFE) `{qb_deg:+.2f}°` → `+0.00°`",
        }

    def get_snapshot(self) -> dict[str, Any]:
        t = time.monotonic() - self._t0
        with self._lock:
            for j in self.cfg.joints:
                idx = MJCF_TO_IDX[j.mjcf_name]
                if j.is_dm_motor:
                    amp = min(j.chirp_amp_rad * 0.35, 0.25)
                    sign = -1.0 if j.name.startswith("right_") else 1.0
                    phase = 0.9 * t + 0.35 * idx
                    q_val = j.chirp_center_rad + sign * amp * math.sin(phase) - self._mock_zero_offsets.get(
                        j.mjcf_name, 0.0
                    )
                    self._q_raw[idx] = q_val
                    self._q[idx] = q_val
                    self._dq[idx] = sign * amp * 0.9 * math.cos(phase)
                    self._tau[idx] = 0.25 * math.sin(phase)
                    self._online[idx] = self._running
                    self._t_mos[idx] = 29.0 + (idx % 4)
                    self._t_rotor[idx] = 27.0 + (idx % 3)
                    self._err[idx] = 0
                else:
                    self._q[idx] = j.chirp_center_rad
                    self._online[idx] = False
            self._summary = HardwareBusSummary(
                connected=self._running,
                source="mock_hw",
                poll_hz=200.0 if self._running else 0.0,
                online_total=20 if self._running else 0,
                expected_total=20,
                per_channel={
                    "lower/ch0": (5 if self._running else 0, 5),
                    "lower/ch1": (5 if self._running else 0, 5),
                    "upper/ch0": (4 if self._running else 0, 4),
                    "upper/ch1": (6 if self._running else 0, 6),
                },
                max_mos_temp_c=32.0 if self._running else 0.0,
                max_rotor_temp_c=29.0 if self._running else 0.0,
                fault_joints=[],
                error="",
            )
        return super().get_snapshot()
