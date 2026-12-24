"""Unified hardware transport layer for Pikachu V038 PACE:
  1. DMCanFDRig: Dual USB2CANFD_D real hardware interface (reusing 01-motors/dmcan_fd)
  2. MockOfflineRig: Realistic physics-based offline simulator (with armature, damping,
     Coulomb friction, encoder bias, command delay, and configurable direction/stop offset)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import time
from typing import Mapping, Sequence

import numpy as np

from .config import JointRecord, PaceWorkspaceConfig, REPO_ROOT
from .kinematics_map import joint_pd_to_motor_pd, motor_to_robot, robot_to_motor
from .safety_guard import MotorFeedback

# Make 01-motors/dmcan_fd and dm_control_python_v1 importable
_MOTORS_DIR = REPO_ROOT / "01-motors"
_DM_CTRL_DIR = _MOTORS_DIR / "dm_control_python_v1"
for _p in (str(_MOTORS_DIR), str(_DM_CTRL_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from DM_CAN import Control_Type, DM_Motor_Type, DM_variable, Motor  # noqa: E402
from dmcan_fd import DMCanFDAdapter, DMCanFDController  # noqa: E402


_ACTUATOR_TO_DM_TYPE = {
    "DM4310": DM_Motor_Type.DM4310,
    "DM4310P": DM_Motor_Type.DM4310P,
    "DM3507": DM_Motor_Type.DM3507,
}


class BaseRigInterface:
    """Common interface for real USB2CANFD hardware and offline mock rig."""

    def __init__(self, joints: Sequence[JointRecord]) -> None:
        self.joints = list(joints)
        self.by_name = {j.name: j for j in self.joints}
        self._is_open = False

    def open(self) -> None:
        raise NotImplementedError

    def validate_commands(self, commands) -> None:
        """Reject the whole batch before any frame is transmitted."""
        for name, command in commands.items():
            if name not in self.by_name or len(command) != 5 or not np.isfinite(command).all():
                raise ValueError(f"无效 MIT 指令：{name}")
            j = self.by_name[name]
            kp, kd, q, dq, ff = command
            lim = j.mit_limits
            if lim is None or not (0 <= kp <= lim.kp_max and 0 <= kd <= lim.kd_max):
                raise ValueError(f"MIT 增益越界：{name}")
            qm, _, _ = robot_to_motor(q, dq, ff, j.calibration)
            if abs(qm) > lim.p_max or abs(dq) > lim.v_max or abs(ff) > lim.t_max:
                raise ValueError(f"MIT 量程越界：{name}")

    def close(self) -> None:
        raise NotImplementedError

    def refresh_all(self, wait_ms: float = 2.0) -> dict[str, MotorFeedback]:
        raise NotImplementedError

    def switch_mit_mode(self, joint_names: Sequence[str] | None = None) -> dict[str, bool]:
        raise NotImplementedError

    def enable_joints(self, joint_names: Sequence[str] | None = None) -> None:
        raise NotImplementedError

    def disable_all(self, repeats: int = 3) -> dict[str, MotorFeedback]:
        raise NotImplementedError

    def clear_faults(self, joint_names: Sequence[str] | None = None) -> None:
        raise NotImplementedError

    def set_zero_position(self, joint_name: str) -> None:
        raise NotImplementedError

    def read_registers(self, joint_name: str) -> dict[str, float | int | None]:
        raise NotImplementedError

    def send_mit_robot(
        self,
        commands: Mapping[str, tuple[float, float, float, float, float]],
        *,
        wait_ms: float = 1.0,
    ) -> dict[str, MotorFeedback]:
        """Send MIT commands in ROBOT URDF coordinates: name -> (kp, kd, q_des, dq_des, tau_ff)."""
        raise NotImplementedError

    def __enter__(self) -> BaseRigInterface:
        try:
            self.open()
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        try:
            if self._is_open:
                self.disable_all(repeats=3)
        finally:
            self.close()


class DMCanFDRig(BaseRigInterface):
    """Real Pikachu V038 multi-bus Damiao USB2CANFD_D controller."""
    backend_name = "hardware"

    def __init__(
        self,
        cfg: PaceWorkspaceConfig,
        joints: Sequence[JointRecord],
        *,
        bus_mode: str = "auto",
        channel_override: int | None = None,
        serial_override: str | None = None,
        canfd: bool | None = None,
    ) -> None:
        dm_joints = [j for j in joints if j.is_dm_motor]
        if not dm_joints:
            raise ValueError("DMCanFDRig 至少需要 1 颗达妙电机关节")
        super().__init__(dm_joints)
        self.cfg = cfg
        self.bus_mode = bus_mode  # "auto" | "dual_adapter" | "single_adapter"
        self.channel_override = channel_override
        self.serial_override = serial_override
        self.canfd_override = canfd

        self._controllers: dict[str, DMCanFDController] = {}
        self._motors: dict[str, Motor] = {}
        self._joint_ctrl: dict[str, DMCanFDController] = {}
        self._last_rx_count: dict[str, int] = {}

    def open(self) -> None:
        if self._is_open:
            return

        # Group joints by bus name ("can_lower" / "can_upper")
        bus_groups: dict[str, list[JointRecord]] = {}
        for j in self.joints:
            bus_groups.setdefault(j.bus, []).append(j)

        if self.bus_mode == "single_adapter":
            # One USB2CANFD_D adapter: ch0 -> can_lower, ch1 -> can_upper
            ch_map: dict[str, int] = {}
            for bus_name in bus_groups:
                if self.channel_override is not None:
                    ch_map[bus_name] = int(self.channel_override)
                else:
                    ch_map[bus_name] = 0 if bus_name == "can_lower" else 1
            channels = sorted(set(ch_map.values()))
            bcfg = self.cfg.buses.get("can_lower", {})
            adapter = DMCanFDAdapter(
                channels=channels,
                serial=(self.serial_override or "").strip(),
                canfd=bool(bcfg.get("canfd", False) if self.canfd_override is None else self.canfd_override),
                brs=bool(bcfg.get("brs", False)),
                nominal_bitrate=int(bcfg.get("can_bitrate", 1_000_000)),
                data_bitrate=int(bcfg.get("data_bitrate", 5_000_000)),
                enable_termination=bool(bcfg.get("enable_termination", True)),
                low_latency=bool(bcfg.get("low_latency", True)),
            )
            adapter.open()
            ctrl = DMCanFDController(adapter)
            self._controllers["shared"] = ctrl
            for bus_name, jlist in bus_groups.items():
                ch = ch_map[bus_name]
                for j in jlist:
                    self._register_motor(ctrl, j, ch)
        else:
            # Default: open one adapter per needed bus (opening all needed ch0/ch1 channels)
            for bus_name, jlist in bus_groups.items():
                bcfg = self.cfg.buses[bus_name]
                if self.channel_override is not None:
                    channels = [int(self.channel_override)]
                else:
                    channels = sorted({int(j.channel) for j in jlist})
                serial = (
                    self.serial_override.strip()
                    if self.serial_override
                    else str(bcfg.get("serial", "")).strip()
                )
                adapter = DMCanFDAdapter(
                    channels=channels,
                    serial=serial,
                    canfd=bool(
                        bcfg.get("canfd", False) if self.canfd_override is None else self.canfd_override
                    ),
                    brs=bool(bcfg.get("brs", False)),
                    nominal_bitrate=int(bcfg.get("can_bitrate", 1_000_000)),
                    data_bitrate=int(bcfg.get("data_bitrate", 5_000_000)),
                    enable_termination=bool(bcfg.get("enable_termination", True)),
                    low_latency=bool(bcfg.get("low_latency", True)),
                )
                adapter.open()
                ctrl = DMCanFDController(adapter)
                self._controllers[bus_name] = ctrl
                for j in jlist:
                    ch = int(self.channel_override) if self.channel_override is not None else int(j.channel)
                    self._register_motor(ctrl, j, ch)

        self._is_open = True

    def _register_motor(self, ctrl: DMCanFDController, j: JointRecord, channel: int) -> None:
        mtype = _ACTUATOR_TO_DM_TYPE[j.actuator]
        motor = Motor(mtype, int(j.tx_id or 0), int(j.rx_id or 0))
        if j.mit_limits is not None:
            ctrl.change_limit_param(
                mtype, j.mit_limits.p_max, j.mit_limits.v_max, j.mit_limits.t_max
            )
        ctrl.addMotor(motor, channel=channel)
        self._motors[j.name] = motor
        self._joint_ctrl[j.name] = ctrl
        self._last_rx_count[j.name] = 0

    def close(self) -> None:
        for ctrl in self._controllers.values():
            try:
                ctrl.close()
            except Exception:
                pass
        self._controllers.clear()
        self._motors.clear()
        self._joint_ctrl.clear()
        self._is_open = False

    def _collect_feedback(self, wait_ms: float) -> dict[str, MotorFeedback]:
        if wait_ms > 0:
            time.sleep(wait_ms / 1000.0)
        for ctrl in self._controllers.values():
            ctrl.recv()
        out: dict[str, MotorFeedback] = {}
        now = time.monotonic()
        for j in self.joints:
            m = self._motors[j.name]
            rx_n = int(getattr(m, "rx_count", 0))
            fresh = rx_n > self._last_rx_count.get(j.name, 0)
            self._last_rx_count[j.name] = rx_n
            last_ts = float(getattr(m, "last_rx_time", 0.0))
            age_ms = (now - last_ts) * 1000.0 if last_ts > 0.0 else 9999.0
            qm = float(m.getPosition())
            dqm = float(m.getVelocity())
            taum = float(m.getTorque())
            qr, dqr, taur = motor_to_robot(qm, dqm, taum, j.calibration)
            out[j.name] = MotorFeedback(
                joint_name=j.name,
                q_motor=qm,
                dq_motor=dqm,
                tau_motor=taum,
                q_robot=qr,
                dq_robot=dqr,
                tau_robot=taur,
                err=int(m.getError()),
                t_mos=float(m.getTempMos()),
                t_rotor=float(m.getTempRotor()),
                age_ms=age_ms,
                fresh=fresh,
            )
        return out

    def refresh_all(self, wait_ms: float = 3.0) -> dict[str, MotorFeedback]:
        by_ctrl: dict[int, tuple[DMCanFDController, list[Motor]]] = {}
        for j in self.joints:
            ctrl = self._joint_ctrl[j.name]
            by_ctrl.setdefault(id(ctrl), (ctrl, []))[1].append(self._motors[j.name])
        for ctrl, mlist in by_ctrl.values():
            ctrl.refresh_batch(mlist)
        return self._collect_feedback(wait_ms)

    def switch_mit_mode(self, joint_names: Sequence[str] | None = None) -> dict[str, bool]:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        results: dict[str, bool] = {}
        for name in names:
            ctrl = self._joint_ctrl[name]
            results[name] = bool(ctrl.switchControlMode(self._motors[name], Control_Type.MIT))
        return results

    def enable_joints(self, joint_names: Sequence[str] | None = None) -> None:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        for name in names:
            self._joint_ctrl[name].send_special(self._motors[name], 0xFC, wait_s=0.0)

    def disable_all(self, repeats: int = 3) -> dict[str, MotorFeedback]:
        errors = []
        for _ in range(max(1, int(repeats))):
            for j in self.joints:
                try:
                    # Submit every stop before waiting for any motor's reply.
                    self._joint_ctrl[j.name].send_special(self._motors[j.name], 0xFD, wait_s=0.0)
                except Exception as exc:
                    errors.append(f"{j.name}: {exc}")
            time.sleep(0.008)
        feedback = {}
        try:
            feedback = self._collect_feedback(wait_ms=3.0)
        except Exception as exc:
            errors.append(f"feedback: {exc}")
        if errors:
            raise RuntimeError("失能发送/回读有错误，请现场确认急停：" + "; ".join(errors))
        return feedback

    def clear_faults(self, joint_names: Sequence[str] | None = None) -> None:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        for name in names:
            self._joint_ctrl[name].clear_fault(self._motors[name])

    def set_zero_position(self, joint_name: str) -> None:
        self._joint_ctrl[joint_name].set_zero_position(self._motors[joint_name])

    def read_registers(self, joint_name: str) -> dict[str, float | int | None]:
        ctrl = self._joint_ctrl[joint_name]
        motor = self._motors[joint_name]
        return {
            "CTRL_MODE": ctrl.read_motor_param(motor, DM_variable.CTRL_MODE),
            "PMAX": ctrl.read_motor_param(motor, DM_variable.PMAX),
            "VMAX": ctrl.read_motor_param(motor, DM_variable.VMAX),
            "TMAX": ctrl.read_motor_param(motor, DM_variable.TMAX),
            "TIMEOUT": ctrl.read_motor_param(motor, DM_variable.TIMEOUT),
        }

    def send_mit_robot(
        self,
        commands: Mapping[str, tuple[float, float, float, float, float]],
        *,
        wait_ms: float = 1.0,
    ) -> dict[str, MotorFeedback]:
        self.validate_commands(commands)
        # Observe the interval that just ended, then submit its successor.
        # This ordering is shared with MujocoPaceRig and PACE replay.
        feedback = self._collect_feedback(wait_ms)
        by_ctrl: dict[int, tuple[DMCanFDController, list[tuple[Motor, float, float, float, float, float]]]] = {}
        for name, (kp, kd, q_r, dq_r, tau_r) in commands.items():
            j = self.by_name[name]
            q_m, dq_m, tau_m = robot_to_motor(q_r, dq_r, tau_r, j.calibration)
            kp_m, kd_m = joint_pd_to_motor_pd(kp, kd, j.calibration)
            ctrl = self._joint_ctrl[name]
            by_ctrl.setdefault(id(ctrl), (ctrl, []))[1].append(
                (self._motors[name], kp_m, kd_m, q_m, dq_m, tau_m)
            )
        for ctrl, batch in by_ctrl.values():
            ctrl.controlMIT_batch(batch)
        return feedback


@dataclass
class MockJointPhysics:
    """True hidden physics of one mock joint (for offline PACE testing)."""

    armature: float
    damping: float
    friction: float
    encoder_bias: float
    true_direction: int
    true_motor_zero_rad: float
    q_robot: float = 0.0
    dq_robot: float = 0.0
    tau_robot: float = 0.0
    enabled: bool = False
    err: int = 0
    t_mos: float = 28.0
    t_rotor: float = 26.0


class MockOfflineRig(BaseRigInterface):
    """Lightweight unit-test rig for calibration, guards and recording paths."""
    backend_name = "mock"

    def __init__(
        self,
        joints: Sequence[JointRecord],
        *,
        dt: float = 0.005,
        delay_steps: int = 2,
        noise_std_rad: float = 0.0005,
        seed: int = 42,
        real_time: bool = False,
        inject_fault: dict[str, int] | None = None,
        override_true_dir: Mapping[str, int] | None = None,
        override_true_motor_zero: Mapping[str, float] | None = None,
    ) -> None:
        super().__init__(joints)
        self.dt = float(dt)
        self.delay_steps = max(0, int(delay_steps))
        self.noise_std_rad = float(noise_std_rad)
        self.real_time = bool(real_time)
        self.rng = np.random.default_rng(seed)
        self.inject_fault = dict(inject_fault or {})

        self.phys: dict[str, MockJointPhysics] = {}
        self._delay_queues: dict[str, deque[tuple[float, float, float, float, float]]] = {}
        for i, j in enumerate(self.joints):
            is_small = j.actuator == "DM3507" or not j.is_dm_motor
            arm = (0.0035 + 0.0004 * (i % 3)) if is_small else (0.012 + 0.002 * (i % 4))
            damp = (0.12 + 0.03 * (i % 3)) if is_small else (0.35 + 0.06 * (i % 4))
            fric = (0.06 + 0.02 * (i % 3)) if is_small else (0.14 + 0.03 * (i % 4))
            bias = 0.015 if (i % 2 == 0) else -0.012
            t_dir = int((override_true_dir or {}).get(j.name, j.calibration.direction))
            t_zero = float((override_true_motor_zero or {}).get(j.name, j.calibration.motor_zero_rad))
            self.phys[j.name] = MockJointPhysics(
                armature=arm,
                damping=damp,
                friction=fric,
                encoder_bias=bias,
                true_direction=t_dir,
                true_motor_zero_rad=t_zero,
                q_robot=j.chirp_center_rad,
                dq_robot=0.0,
            )
            self._delay_queues[j.name] = deque()

    def set_physical_pose(self, joint_name: str, q_robot_rad: float) -> None:
        """Simulate hand-moving a disabled joint to a physical angle (e.g. a hard stop)."""
        self.phys[joint_name].q_robot = float(q_robot_rad)
        self.phys[joint_name].dq_robot = 0.0

    def open(self) -> None:
        self._is_open = True

    def close(self) -> None:
        self._is_open = False

    def _raw_motor_reading(self, name: str) -> tuple[float, float, float]:
        p = self.phys[name]
        # PACE convention: q_enc = q_robot - bias
        q_enc_robot = p.q_robot - p.encoder_bias
        if self.noise_std_rad > 0.0:
            q_enc_robot += float(self.rng.normal(0.0, self.noise_std_rad))
        r = float(self.by_name[name].calibration.external_ratio)
        q_m = p.true_motor_zero_rad + p.true_direction * q_enc_robot * r
        dq_m = p.true_direction * p.dq_robot * r
        tau_m = p.true_direction * p.tau_robot / r
        return q_m, dq_m, tau_m

    def _build_feedback(self) -> dict[str, MotorFeedback]:
        out: dict[str, MotorFeedback] = {}
        for j in self.joints:
            p = self.phys[j.name]
            qm, dqm, taum = self._raw_motor_reading(j.name)
            qr, dqr, taur = motor_to_robot(qm, dqm, taum, j.calibration)
            err = self.inject_fault.get(j.name, p.err)
            out[j.name] = MotorFeedback(
                joint_name=j.name,
                q_motor=qm,
                dq_motor=dqm,
                tau_motor=taum,
                q_robot=qr,
                dq_robot=dqr,
                tau_robot=taur,
                err=err,
                t_mos=p.t_mos,
                t_rotor=p.t_rotor,
                age_ms=0.6,
                fresh=True,
            )
        return out

    def refresh_all(self, wait_ms: float = 0.0) -> dict[str, MotorFeedback]:
        if self.real_time and wait_ms > 0:
            time.sleep(wait_ms / 1000.0)
        return self._build_feedback()

    def switch_mit_mode(self, joint_names: Sequence[str] | None = None) -> dict[str, bool]:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        return {n: True for n in names}

    def enable_joints(self, joint_names: Sequence[str] | None = None) -> None:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        for n in names:
            self.phys[n].enabled = True
            self._delay_queues[n].clear()

    def disable_all(self, repeats: int = 3) -> dict[str, MotorFeedback]:
        for p in self.phys.values():
            p.enabled = False
            p.tau_robot = 0.0
        for q in self._delay_queues.values():
            q.clear()
        return self._build_feedback()

    def clear_faults(self, joint_names: Sequence[str] | None = None) -> None:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        for n in names:
            self.phys[n].err = 0
            self.inject_fault.pop(n, None)

    def set_zero_position(self, joint_name: str) -> None:
        """Simulate Damiao 0xFE: set current physical position to motor raw angle = 0."""
        p = self.phys[joint_name]
        # After 0xFE, q_motor at current q_robot becomes 0 => true_motor_zero_rad = -s * q_robot
        r = float(self.by_name[joint_name].calibration.external_ratio)
        p.true_motor_zero_rad = -p.true_direction * (p.q_robot - p.encoder_bias) * r

    def read_registers(self, joint_name: str) -> dict[str, float | int | None]:
        j = self.by_name[joint_name]
        lim = j.mit_limits
        return {
            "CTRL_MODE": 1,
            "PMAX": lim.p_max if lim else 12.5,
            "VMAX": lim.v_max if lim else 30.0,
            "TMAX": lim.t_max if lim else 10.0,
            "TIMEOUT": 500,
        }

    def send_mit_robot(
        self,
        commands: Mapping[str, tuple[float, float, float, float, float]],
        *,
        wait_ms: float = 0.0,
    ) -> dict[str, MotorFeedback]:
        substeps = 5
        sub_dt = self.dt / substeps
        for name, (kp, kd, q_r_des, dq_r_des, tau_r_ff) in commands.items():
            j = self.by_name[name]
            p = self.phys[name]
            # Convert robot command to motor frame using software calibration, then physical motor receives it
            q_m_des, dq_m_des, tau_m_ff = robot_to_motor(q_r_des, dq_r_des, tau_r_ff, j.calibration)
            kp_m, kd_m = joint_pd_to_motor_pd(kp, kd, j.calibration)
            queue = self._delay_queues[name]
            queue.append((kp_m, kd_m, q_m_des, dq_m_des, tau_m_ff))
            if len(queue) > self.delay_steps + 1:
                kp_eff, kd_eff, qm_eff, dqm_eff, taum_eff = queue.popleft()
            else:
                kp_eff, kd_eff, qm_eff, dqm_eff, taum_eff = queue[0]

            if not p.enabled:
                p.tau_robot = 0.0
                continue

            # Integrate true motor-side PD + inertia + viscous + smooth Coulomb friction
            t_max = j.mit_limits.t_max if j.mit_limits else 5.0
            r = float(j.calibration.external_ratio)
            for _ in range(substeps):
                q_m_cur = p.true_motor_zero_rad + p.true_direction * (p.q_robot - p.encoder_bias) * r
                dq_m_cur = p.true_direction * p.dq_robot * r
                tau_m = kp_eff * (qm_eff - q_m_cur) + kd_eff * (dqm_eff - dq_m_cur) + taum_eff
                tau_m = max(-t_max, min(t_max, tau_m))
                tau_r = p.true_direction * tau_m * r
                # Effective joint dynamics (armature + link inertia proxy)
                j_eff = p.armature + 0.008
                coulomb = p.friction * math.tanh(p.dq_robot / 0.03)
                viscous = p.damping * p.dq_robot
                ddq = (tau_r - viscous - coulomb) / j_eff
                p.dq_robot += ddq * sub_dt
                p.q_robot += p.dq_robot * sub_dt
                # Hard mechanical stops at XML range
                lo, hi = j.xml_range_rad
                if p.q_robot < lo:
                    p.q_robot = lo
                    p.dq_robot = max(0.0, p.dq_robot)
                elif p.q_robot > hi:
                    p.q_robot = hi
                    p.dq_robot = min(0.0, p.dq_robot)
                p.tau_robot = tau_r

        if self.real_time:
            time.sleep(self.dt)
        return self._build_feedback()
