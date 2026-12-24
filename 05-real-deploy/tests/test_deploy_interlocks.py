"""Offline only. No physical adapters, stamp files or network required."""
from pathlib import Path
import math
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runtime.config import load_deploy_config
from runtime.hardware_io import LocalSimTransport, RealHardwareTransport
from runtime.control_loop import DeployRuntime
from preflight.check_hw_readonly import run_l1_health_scan
from policy_core.gamepad import GamepadSnapshot
from web.workbench import RealDeployWorkbench


@pytest.fixture
def cfg(tmp_path):
    config = load_deploy_config()
    config.recordings_dir = tmp_path
    # Synthetic firmware evidence belongs only to this scripted fixture.
    config.hardware_validation['firmware_watchdog'] = {
        j.name: dict(verified=True, evidence='offline fixture', unit_ms=.1,
                     measured_stop_ms=60, timeout_raw=500, sw_ver=1, SN=j.real_idx+1)
        for j in config.dm_joints}
    return config


def test_driver_fields_and_missing_disable_ack(cfg):
    from DM_CAN import DM_Motor_Type, Motor

    class Bus:
        def __init__(self):
            self.sent = []
            self.pending = []
            self.drop = False

        def send_special(self, motor, command):
            self.sent.append(command)
            self.pending.append(motor)

        def recv(self):
            if not self.drop:
                for motor in self.pending:
                    motor.recv_data(0, 0, 0, err=0)
            self.pending.clear()

    bus = Bus()
    tr = RealHardwareTransport(cfg)
    tr._controllers["mock"] = bus
    tr._is_open = True
    for j in cfg.dm_joints:
        m = Motor(DM_Motor_Type[j.actuator], j.tx_id, j.rx_id)
        m.recv_data(0, 0, 0, err=10, t_mos=76, t_rotor=81)
        tr._motors[j.name] = m
        tr._joint_ctrl[j.name] = bus
    snap = tr._collect_snapshot()
    assert all((ms.t_mos, ms.t_rotor, ms.err) == (76, 81, 10) for ms in snap.dm_motors.values())
    tr.emergency_disable_all()
    assert bus.sent == [0xFD] * (3 * len(cfg.dm_joints))
    bus.drop = True
    with pytest.raises(RuntimeError, match="失能未确认"):
        tr.emergency_disable_all()
    with pytest.raises(RuntimeError):
        tr.set_servo_torque(None, True)


def test_preflight_rejects_missing_or_wrong_registers_and_torque(cfg, monkeypatch):
    tr = LocalSimTransport(cfg)
    tr.open()
    snap = tr.read_snapshot()
    snap.servos[cfg.servo_joints[0].name].torque_enabled = True
    snap.dm_motors[cfg.dm_joints[0].name].t_mos = cfg.safety.max_mos_temp_c
    monkeypatch.setattr(tr, "read_snapshot", lambda: snap)
    read = tr.read_motor_registers
    wrong = cfg.dm_joints[1].name
    monkeypatch.setattr(tr, "read_motor_registers", lambda n: dict(read(n), PMAX=read(n)["PMAX"] + 0.06) if n == wrong else {})
    scan = run_l1_health_scan(cfg, tr)
    assert not scan["dm_ok"] and not scan["servo_ok"]
    assert all(not row["reg_ok"] for row in scan["dm_motors"])
    tr.close()


def test_latched_commands_cannot_rearm_or_reset(cfg, monkeypatch):
    rt = DeployRuntime(cfg, enable_gamepad=False, install_process_hooks=False)
    rt.open()
    rt.emergency_stop()
    monkeypatch.setattr(rt.transport, "enable_motors", lambda *_: pytest.fail("enable during E_STOP"))
    for action in (rt.enter_damping, rt.enter_stand_up, rt.enter_rl_policy, rt.reset_simulation,
                   lambda: rt.start_micro_step(cfg.dm_joints[0].name)):
        with pytest.raises(RuntimeError, match="锁存"):
            action()
    assert rt.fsm.state.value == "E_STOP"
    rt.clear_estop()
    assert rt.fsm.state.value == "IDLE"
    rt.stop()


def test_sim_cannot_certify_and_reconnect_clears_progress(cfg):
    wb = RealDeployWorkbench(cfg, enable_gamepad=False, install_process_hooks=False)
    with pytest.raises(RuntimeError, match="离线"):
        wb.connect_runtime(target="real")
    wb.connect_runtime(target="sim", start_loops=False)
    wb.run_l1_scan()
    wb.set_stage("L2")
    with pytest.raises(RuntimeError, match="实测"):
        wb.l2_action({"action": "confirm", "passed": True})
    wb.set_stage("L3")
    wb.runtime_action({"action": "set_safety_confirm", "confirmed": True})
    with pytest.raises(RuntimeError, match="仿真"):
        wb.generate_stamp({"l3_passed": True})
    wb.disconnect_runtime()
    assert wb.l1_scan is None and not wb.l3_safety_confirmed and wb.active_stage == "L0"
    with pytest.raises(RuntimeError):
        wb.emergency_stop()
    assert wb.l3_estop_test_ms is None


class Bench(LocalSimTransport):
    """Apply a scripted sensor trace to the real-target gates without opening any device."""
    is_real_hardware = True

    def __init__(self, cfg):
        super().__init__(cfg)
        self.trace = super().read_snapshot()
        self.enabled = set()
        self.batches = []

    def read_snapshot(self):
        self.trace.timestamp_s = time.monotonic()
        for name, m in self.trace.dm_motors.items():
            m.enabled = name in self.enabled
            m.err = int(m.enabled)
            m.q = float(self.trace.q_policy[self.cfg.by_name[name].policy_idx])
        return self.trace

    def read_motor_registers(self, name):
        return {**super().read_motor_registers(name), 'sw_ver': 1, 'SN': self.cfg.by_name[name].real_idx+1}

    def enable_motors(self, names=None):
        self.enabled = set(names or self.trace.dm_motors)
        return sorted(self.enabled)

    def disable_all(self, repeats=3):
        self.enabled.clear()
        return self.read_snapshot()

    def send_mit_batch(self, commands, **kwargs):
        self.commands = commands
        self.batches.append(set(commands))
        return self.read_snapshot()


def bench_setup(cfg):
    wb = RealDeployWorkbench(cfg, allow_real=True, enable_gamepad=False, install_process_hooks=False)
    bus = Bench(cfg)
    rt = DeployRuntime(cfg, target="real", transport=bus, authorize_real=wb._authorize_real,
                       enable_gamepad=False, install_process_hooks=False)
    rt.open()
    rt._started = True  # tick the control loop deterministically in this test
    rt.operator_heartbeat()
    wb.runtime = rt
    wb.active_stage = "L1"
    return wb, rt, bus


@pytest.mark.parametrize("imu,joints", [(False, False), (False, True), (True, False), (True, True)])
def test_real_gates_with_scripted_feedback(cfg, monkeypatch, imu, joints):
    from preflight.stamp import incomplete_stages
    wb, rt, bus = bench_setup(cfg)
    with pytest.raises(RuntimeError):
        rt.enter_damping()
    assert not bus.enabled
    # Stub only the external contract and stamp IO. Never create a pass file.
    wb.l0_result = {"passed": True, "checks": [{"category": k, "status": "pass"} for k in ("contract", "udev")]}
    monkeypatch.setattr("web.workbench.write_stamp", lambda cfg, stages, notes: {"all_required_passed": not incomplete_stages(stages), "stages": stages})
    monkeypatch.setattr("web.workbench.verify_stamp", lambda cfg: (True, {}))
    scan = wb.run_l1_scan()
    assert scan["dm_ok"] and scan["imu"]["ok"] and scan["servo_ok"]
    if imu:
        for index, idx in enumerate((0, 2, -2, 1, -1, 3, -3)):
            q = np.array([1., 0., 0., 0.])
            if idx:
                q[0], q[abs(idx)] = math.cos(math.pi/12), math.copysign(math.sin(math.pi/12), idx)
            bus.trace.imu.quat_wxyz = q
            step = wb.imu_align.current_step()["id"]
            for _ in range(3):
                bus.read_snapshot()
                wb.imu_align_action({"action": "observe", "step_id": step})
                if len(wb.imu_align.results) == index:
                    time.sleep(0.31)
            assert len(wb.imu_align.results) == index+1
        assert wb.imu_align.status_dict()["all_confirmed"]
    rt.operator_heartbeat()
    bus.trace.imu.quat_wxyz = np.array([1., 0., 0., 0.])
    if joints:
        wb.set_stage("L2")
        bus.read_snapshot()
        for j in cfg.joints:
            def measure(action, angle, **kwargs):
                bus.trace.q_policy[j.policy_idx] = angle
                bus.read_snapshot()
                return wb.l2_action({"action": action, "joint": j.name, **kwargs})

            lo, hi = j.soft_limit_rad
            measure("baseline", lo)
            measure("zero", 0)
            measure("verify_direction", lo + math.radians(9))
            measure("stop_low", lo - math.radians(.6))
            measure("stop_high", hi + math.radians(.6))
            if j.is_servo:
                for degrees in (0, 9):
                    bus.trace.servos[j.name].raw_ticks = round(j.counts_per_turn * (0.5 + degrees*j.direction/360))
                    measure("servo_scale_point", math.radians(degrees), known_angle_deg=degrees)
            measure("confirm", j.default_pos_biped, passed=True)
    with pytest.raises(RuntimeError, match="演练"):
        wb.set_stage("L3")
    wb.rehearsal = {"passed": True}
    wb.set_stage("L3")
    confirm = {"action": "set_safety_confirm", "confirmed": True}
    wb.runtime_action(confirm)
    with pytest.raises(RuntimeError, match="L4"):
        wb.runtime_action({"action": "rl_policy", "bypass_stamp": True})
    with pytest.raises(RuntimeError):
        wb.generate_stamp({"l3_passed": True})
    # The scripted bus has no background polling thread between UI actions.
    bus.read_snapshot()
    rt.enter_damping()
    rt.step_control_once()
    wb.emergency_stop()
    assert not bus.enabled and not wb.l3_safety_confirmed
    wb.clear_estop()
    wb.runtime_action(confirm)
    for j in cfg.dm_joints:
        rt.operator_heartbeat()
        bus.read_snapshot()
        rt.start_micro_step(j.name)
        task = rt.fsm.micro_step
        for phase, delta in ((0.25, 2), (0.75, -2), (1.01, 0)):
            bus.trace.q_policy[j.policy_idx] = task.start_q_rad + math.radians(delta)
            rt.step_control_once(now=task.started_at + phase * task.duration_s)
            assert bus.batches[-1] == {j.name}
        assert not bus.enabled and j.name in rt.micro_passed
    rt.enter_damping()
    with pytest.raises(RuntimeError, match="自动"):
        rt.enter_stand_up(auto_enter_rl=True, static_test=True)
    with pytest.raises(RuntimeError, match="增益"):
        rt.enter_stand_up()
    wb.runtime_action({"action": "stand_up"})
    rt.step_control_once(now=rt.fsm.state_entered_at + cfg.safety.stand_up_transition_s + 0.1)
    assert rt.fsm.static_kp_scale == cfg.safety.static_kp_scale
    stamp = wb.generate_stamp()["stamp"]
    assert stamp["all_required_passed"]
    for stage, done in (("L1", imu), ("L2", joints)):
        assert stamp["stages"][stage]["passed"] is done
        assert stamp["stages"][stage]["skipped"] is not done
    for stage in ("L0", "L3"):
        assert incomplete_stages({**stamp["stages"], stage: {"skipped": True, "passed": False}}) == [stage]
    wb.set_stage("L4")
    with pytest.raises(RuntimeError, match="RB"):
        wb.runtime_action({"action": "rl_policy"})
    rt._gamepad_link_ok = True  # scripted validated link, no physical HID
    rt._last_gamepad_snap = GamepadSnapshot(connected=True, buttons=tuple(i == 7 for i in range(10)))
    wb.runtime_action({"action": "rl_policy"})
    assert rt.fsm.state.value == "RL_POLICY"
    rt.step_control_once()
    for j in cfg.dm_joints:
        assert bus.commands[j.name][:2] == pytest.approx((j.kp_nom, j.kd_nom))
    rt._last_gamepad_snap = GamepadSnapshot()
    rt.step_control_once()
    assert not bus.enabled and rt.fsm.state.value == "E_STOP"
    rt.blackbox.stop_and_flush()
    assert rt.blackbox.last_saved_summary["estop_frames"] >= 1
    wb.disconnect_runtime()


def test_heartbeat_and_stale_feedback(cfg):
    wb, rt, bus = bench_setup(cfg)
    bus.trace.timestamp_s -= 1
    with pytest.raises(RuntimeError, match="过期"):
        wb.imu_align_action({"action": "observe", "step_id": "level"})
    bus.read_snapshot()
    bus.trace.imu.age_ms = cfg.safety.imu_timeout_ms + 1
    with pytest.raises(RuntimeError, match="IMU"):
        rt.validate_feedback(bus.trace)
    bus.trace.imu.age_ms = 0
    rt.fsm.request_damping()
    rt._operator_ts = time.monotonic() - 2
    rt.step_control_once()
    assert rt.fsm.state.value == "E_STOP" and not bus.batches
    wb.close()


def test_scale_and_ambiguous_status(cfg):
    from runtime.hardware_io import motor_state_matches

    with pytest.raises(ValueError, match="1.0"):
        DeployRuntime(cfg, torque_scale=0.5)
    for j in cfg.dm_joints:
        assert motor_state_matches(0, j.tx_id, False)
        assert motor_state_matches(1, j.tx_id, True)
        high = j.tx_id >> 4
        if high & 1:
            assert not motor_state_matches(high, j.tx_id, False)


def test_static_to_ground(cfg):
    wb = RealDeployWorkbench(cfg, enable_gamepad=False, install_process_hooks=False, run_initial_l0=False)
    wb.connect_runtime(target="sim", start_loops=False)
    rt = wb.runtime
    try:
        wb.set_stage("L3")
        wb.runtime_action({"action": "stand_up"})
        assert rt.sim_suspended
        suspended_z = rt.latest_snapshot.base_pos_w[2]
        with pytest.raises(RuntimeError, match="吊装"):
            rt.enter_rl_policy()
        wb.set_stage("L4")
        assert not rt.sim_suspended and rt.fsm.state.value == "IDLE"
        assert rt.latest_snapshot.base_pos_w[2] < suspended_z
        wb.runtime_action({"action": "stand_up"})
        assert rt.fsm.static_kp_scale == 1.0
    finally:
        wb.disconnect_runtime()


def test_root_skips_wizard_but_starts_disabled(cfg, monkeypatch):
    wb = RealDeployWorkbench(cfg, root=True, enable_gamepad=False, install_process_hooks=False)
    assert wb.get_state()["stage"] == "L4"
    assert wb.runtime is None and wb.get_state()["root"]
    bus = Bench(cfg)
    def create_runtime(cfg, **kwargs):
        rt = DeployRuntime(cfg, transport=bus, **kwargs)
        rt.start_loops = lambda: setattr(rt, "_started", True)
        return rt

    monkeypatch.setattr("web.workbench.DeployRuntime", create_runtime)
    monkeypatch.setattr("web.workbench.verify_stamp", lambda *_: pytest.fail("No wizard stamp in root"))
    bus.trace.servos[cfg.servo_joints[0].name].torque_enabled = True
    with pytest.raises(RuntimeError, match="设备异常"):
        wb.connect_runtime(target="real")
    assert wb.runtime is None and not bus.enabled
    bus = Bench(cfg)
    wb.connect_runtime(target="real")
    rt = wb.runtime
    try:
        assert not bus.enabled and rt.fsm.state.value == "IDLE"
        assert wb.l0_result is None and not wb.get_state()["stamp"]["ok"]
        with pytest.raises(RuntimeError):
            rt.enter_damping()
        rt.operator_heartbeat()
        wb.runtime_action({"action":"set_safety_confirm", "confirmed": True})
        bus.read_snapshot()
        rt.enter_damping()
        rt.enter_stand_up()
        assert rt.fsm.static_kp_scale == 1
        rt.step_control_once(now=rt.fsm.state_entered_at + cfg.safety.stand_up_transition_s + 0.01)
        with pytest.raises(RuntimeError, match="RB"):
            wb.runtime_action({"action":"rl_policy"})
        rt._gamepad_link_ok = True  # scripted validated link
        rt._last_gamepad_snap = GamepadSnapshot(connected=True, buttons=tuple(i == 7 for i in range(10)))
        wb.runtime_action({"action":"rl_policy"})
        with pytest.raises(RuntimeError, match="手柄"):
            wb.runtime_action({"action": "walk_briefly", "reverse": True})
        assert not rt._manual_cmd_vel.any()
        filter_commands = rt.arbiter.filter_commands

        def check_limits(*args, **kwargs):
            assert not kwargs["rl_policy_mode"]
            return filter_commands(*args, **kwargs)

        monkeypatch.setattr(rt.arbiter, "filter_commands", check_limits)
        rt.step_control_once()
        assert rt.fsm.state.value == "RL_POLICY"
        assert all(bus.commands[j.name][0] == pytest.approx(j.kp_nom) for j in cfg.dm_joints)
        wb.emergency_stop()
        assert not bus.enabled
        wb.clear_estop()
        assert wb.active_stage == "L4" and not wb.l3_safety_confirmed
    finally:
        wb.close()


def test_imu_rejects_wrong_sign_motion_and_old_sample(cfg):
    from preflight.check_hw_readonly import ImuAlignmentSession
    from web.robot_renderer import _euler_rpy_deg_to_quat_wxyz as quat
    session = ImuAlignmentSession()
    bus = Bench(cfg)
    snap = bus.trace
    for i in range(18):
        snap.timestamp_s = 1 + i * 0.31
        pitch = (0 if i < 3 else -30 if i < 6 else 23 if i < 9 else 30)
        snap.imu.quat_wxyz = quat(8 if 9 <= i < 12 else 0, pitch, 175)
        snap.imu.gyro_rad_s[0] = 1 if 12 <= i < 15 else 0
        session.observe(snap)
        session.observe(snap)
        if 2 <= i < 17:
            assert session.current_step()["id"] == "pitch_pos"
    assert session.current_step()["id"] == "pitch_neg"
    bus.close()


def test_connect_auto_reads_l2_first_and_refresh_preserves_progress(cfg, monkeypatch):
    wb = RealDeployWorkbench(cfg, allow_real=True, enable_gamepad=False, install_process_hooks=False,
                             run_initial_l0=False)
    wb.l0_result = {"passed": True, "checks": [{"category": k, "status": "pass"} for k in ("contract", "udev")]}
    wb.rehearsal = {"passed": True}
    bus = Bench(cfg)

    def simulated(cfg, **kwargs):
        rt = DeployRuntime(cfg, transport=bus, **kwargs)
        rt.start_loops = lambda: setattr(rt, "_started", True)
        return rt

    monkeypatch.setattr("web.workbench.DeployRuntime", simulated)
    try:
        wb.set_stage("L2")
        wb.connect_runtime(target="real")
        assert wb.active_stage == "L2" and wb.l1_scan["imu"]["ok"]
        j = cfg.dm_joints[0]
        bus.read_snapshot()
        wb.l2_action({"action": "baseline", "joint": j.name})
        wb.set_stage("L1")
        wb.run_l1_scan()
        assert j.name in wb.joint_align.baselines
        wb.set_stage("L2")
        bus.read_snapshot()
        wb.l2_action({"action": "verify_direction", "joint": j.name})
        with pytest.raises(RuntimeError, match="复测"):
            wb.set_stage("L3")
        bus.trace.q_policy[j.policy_idx] += math.radians(10)
        bus.read_snapshot()
        wb.l2_action({"action": "verify_direction", "joint": j.name})
        wb.set_stage("L1")
        wb.set_stage("L3")
        assert not bus.enabled and not wb.l3_safety_confirmed
        with pytest.raises(RuntimeError, match="验收"):
            wb.set_stage("L4")
        wb.set_stage("L1")
        bus.trace.servos[cfg.servo_joints[0].name].torque_enabled = True
        wb.run_l1_scan()
        with pytest.raises(RuntimeError, match="设备异常"):
            wb.set_stage("L3")
        assert not bus.enabled
    finally:
        wb.close()
