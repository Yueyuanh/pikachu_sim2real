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
from policy_core.gamepad import GamepadActions, GamepadCommand, GamepadSnapshot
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

    def request_servos_off_async(self):
        self.servo_off_requested = True

    def send_mit_batch(self, commands, **kwargs):
        self.commands = commands
        self.last_kwargs = kwargs
        self.batches.append(set(commands))
        return self.read_snapshot()


def install_bench_runtime(monkeypatch, bus):
    def simulated(cfg, **kwargs):
        rt = DeployRuntime(cfg, transport=bus, **kwargs)
        rt.start_loops = lambda: setattr(rt, "_started", True)
        return rt

    monkeypatch.setattr("web.workbench.DeployRuntime", simulated)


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


@pytest.mark.parametrize("start", ["stand", "policy", "biped", "rb_released", "watchdog", "idle", "micro"])
def test_rt_damping_preserves_enables_and_stop_priority(cfg, monkeypatch, start):
    wb, rt, bus = bench_setup(cfg)
    actions = GamepadActions()
    buttons = set()

    class Pad:
        def poll_command(self, *, now, **kwargs):
            snap = GamepadSnapshot(connected=True, buttons=tuple(i in buttons for i in range(10)))
            return GamepadCommand(snap, (.1, 0., 0.), actions.step(snap, True, now), True, True)

        def close(self):
            pass

    rt.gamepad_backend = Pad()
    monkeypatch.setattr(rt._gamepad_link, "poll", lambda *a, **kw: True)
    monkeypatch.setattr(bus, "set_servo_torque", lambda *a: pytest.fail("blocking servo write on RT"))
    try:
        rt.step_control_once()
        if start not in ("idle", "micro"):
            bus.enable_motors()
            rt.fsm.request_stand_up(bus.trace.q_policy, pose_name="crawl_clamped" if start == "stand" else "biped")
        if start in ("policy", "rb_released"):
            rt.blackbox.start(target="real", tag="offline_rt")
            rt.gated._start_posture = "quad"
            rt.gated.reset()
            rt.fsm.request_rl_policy(bus.trace.q_policy)
            if start == "policy":
                buttons.add(7)
        elif start == "watchdog":
            rt.fsm.trigger_damping_latched("watchdog")
        elif start == "micro":
            j = cfg.dm_joints[0]
            bus.enabled = {j.name}
            rt.fsm.start_micro_step(j.name, bus.trace.q_policy[j.policy_idx])
        buttons.add(9)
        bus.read_snapshot()
        rt.step_control_once()
        if start == "idle":
            assert rt.fsm.state.value == "IDLE" and not bus.enabled and not bus.batches
            return
        if start in ("micro", "rb_released"):
            assert rt.fsm.state.value == "E_STOP" and not bus.enabled and not bus.batches
            return
        if start == "watchdog":
            assert rt.fsm.state.value == "DAMPING_LATCHED" and rt.fsm.reason == "watchdog"
        else:
            scale = 1.0 if start == "biped" else cfg.safety.damping_protection_scale
            assert rt.fsm.rt_damping_scale == scale and not rt._active_cmd_vel.any()
            for j in cfg.dm_joints:
                kp, kd, _, dq, tau = bus.commands[j.name]
                assert (kp, dq, tau) == (0, 0, 0)
                assert kd == pytest.approx(j.damping_kd * scale)
        buttons.clear()
        rt.step_control_once(now=rt.fsm.state_entered_at + cfg.safety.damping_release_s + .1)
        if start == "watchdog":
            assert rt.fsm.state.value == "E_STOP" and not bus.enabled
            return
        assert rt.fsm.rt_damping_scale == scale and len(bus.enabled) == len(cfg.dm_joints)
        buttons.add(8)
        rt.step_control_once()
        assert rt.fsm.state.value == "E_STOP" and not bus.enabled and rt.fsm.rt_damping_scale is None
    finally:
        wb.close()


@pytest.mark.parametrize("imu,joints", [(False, False), (False, True), (True, False), (True, True)])
def test_real_gates_with_scripted_feedback(cfg, monkeypatch, imu, joints):
    from preflight.stamp import incomplete_stages
    wb, rt, bus = bench_setup(cfg)
    rt.set_deploy_mode("biped-only")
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
    # Step past bumpless STAND_UP -> RL gain blend to verify final steady-state RL gains
    rt.step_control_once(now=rt.fsm.state_entered_at + rt.fsm._rl_blend_dur_s + 0.005)
    for j in cfg.dm_joints:
        exp_kp = min(j.kp_nom, cfg.safety.rl_dm3507_kp_max) if j.actuator == "DM3507" else j.kp_nom
        exp_kd = min(j.kd_nom, cfg.safety.rl_dm3507_kd_max) if j.actuator == "DM3507" else j.kd_nom
        assert bus.commands[j.name][:2] == pytest.approx((exp_kp, exp_kd))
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
    from runtime.hardware_io import motor_state_confirmed, motor_state_matches

    with pytest.raises(ValueError, match="1.0"):
        DeployRuntime(cfg, torque_scale=0.5)
    for j in cfg.dm_joints:
        assert motor_state_matches(0, j.tx_id, False)
        assert motor_state_matches(1, j.tx_id, True)
        high = j.tx_id >> 4
        # BUG-017: upper-nibble OR overlap is accepted (matching digital_twin), real faults (>=8) always rejected
        assert motor_state_matches(high, j.tx_id, False)
        assert motor_state_matches(high | 1, j.tx_id, True)
        assert motor_state_confirmed(high, j.tx_id, False)
        assert motor_state_confirmed(high | 1, j.tx_id, True)
        assert not motor_state_matches(0x8, j.tx_id, False)
        assert not motor_state_matches(0x8, j.tx_id, True)
        assert not motor_state_confirmed(0x8, j.tx_id, False)
        assert not motor_state_confirmed(0x8, j.tx_id, True)


def test_slow_crawl_from_damping_and_live_retarget(cfg, monkeypatch):
    wb = RealDeployWorkbench(cfg, root=True, enable_gamepad=False, install_process_hooks=False)
    bus = Bench(cfg)
    bus.trace.q_policy[:] = cfg.default_crawl_policy
    for name, deg in (("left_ankle_pitch", -60.2), ("right_ankle_pitch", 55.0)):
        bus.trace.q_policy[cfg.by_name[name].policy_idx] = math.radians(deg)
    install_bench_runtime(monkeypatch, bus)
    try:
        wb.connect_runtime(target="real", deploy_mode="crawl-only")
        rt = wb.runtime
        rt.operator_heartbeat()
        wb.runtime_action({"action": "set_safety_confirm", "confirmed": True})
        bus.read_snapshot()
        rt.enter_damping()
        rt.step_control_once()
        previous = bus.commands.copy()
        monkeypatch.setattr(bus, "enable_motors", lambda *_: pytest.fail("duplicate enable"))
        monkeypatch.setattr(rt, "open", lambda: pytest.fail("extra CAN read"))
        request = {"action": "stand_up", "pose_name": "crawl", "slow_pd_mode": True}
        result = wb.runtime_action(request)
        assert result["duration_s"] >= 7.5
        assert rt.fsm.status_dict()["settle_remaining_s"] == 1.5
        t0 = rt.fsm.state_entered_at
        for tick in range(301):
            rt.step_control_once(now=t0 + tick * .005)
            for name, (kp, kd, q, dq, tau) in bus.commands.items():
                assert abs(q - previous[name][2]) < 1e-6
                assert abs(kp - previous[name][0]) < .25
                assert abs(kd - previous[name][1]) < (.025 if name == "head_pitch" else .01)
            previous = bus.commands.copy()
        assert rt.fsm.stand_progress < 1
        # A delayed callback must not skip several seconds of motion.
        rt.step_control_once(now=t0 + 5)
        for name, cmd in bus.commands.items():
            assert abs(cmd[2] - previous[name][2]) <= math.radians(1.25)
        # The loaded arm differs from the sent target. Preserve its support torque.
        j = cfg.by_name["left_arm_pitch"]
        bus.trace.q_policy[j.policy_idx] += .05
        bus.read_snapshot()
        previous = bus.commands.copy()
        wb.runtime_action(request)
        rt.step_control_once(now=rt.fsm.state_entered_at)
        for name, cmd in bus.commands.items():
            assert cmd == pytest.approx(previous[name], abs=1e-5)
        assert rt.fsm.status_dict()["settle_remaining_s"] == 0
    finally:
        wb.close()


def test_slow_crawl_sim_uses_current_pose_and_limits_command_speed(cfg, monkeypatch):
    rt = DeployRuntime(cfg, enable_gamepad=False, install_process_hooks=False)
    try:
        start = rt.open().q_policy.copy()
        monkeypatch.setattr(rt, "reset_simulation", lambda *_: pytest.fail("teleported to goal"))
        info = rt.enter_stand_up(pose_name="crawl", slow_pd_mode=True)
        np.testing.assert_allclose(rt.fsm._stand_start_q, start)
        q = start.copy()
        steps = math.ceil(info["duration_s"] / .005)
        indices = [j.policy_idx for j in cfg.dm_joints]
        for i in range(steps + 2):
            cmds, _, disable, _ = rt.fsm.compute_commands(q, q, now=rt.fsm.state_entered_at + i * .005)
            assert not disable
            for j in cfg.dm_joints:
                target = cmds[j.name][2]
                assert abs(target - q[j.policy_idx]) <= math.radians(24.0 * .005) + 1e-6
                q[j.policy_idx] = target
        assert rt.fsm.stand_progress == 1
        np.testing.assert_allclose(q[indices], cfg.compute_crawl_pose()[0][indices], atol=1e-6)
    finally:
        rt.stop()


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


@pytest.mark.parametrize("root", [False, True])
def test_readonly_connection_ignores_resting_pose_on_all_joints(cfg, monkeypatch, root):
    wb = RealDeployWorkbench(cfg, root=root, allow_real=True, run_initial_l0=False,
                             enable_gamepad=False, install_process_hooks=False)
    wb.l0_result = {"passed": True, "checks": [{"category": k, "status": "pass"} for k in ("contract", "udev")]}
    bus = Bench(cfg)
    angles = {j.name: math.degrees(j.jnt_range_rad[1]) + 20 for j in cfg.joints}
    angles.update(left_ankle_pitch=-60.2, right_ankle_pitch=55.0)
    for j in cfg.joints:
        bus.trace.q_policy[j.policy_idx] = math.radians(angles[j.name])
        if not j.is_dm_motor:
            bus.trace.servos[j.name].q = float(bus.trace.q_policy[j.policy_idx])

    install_bench_runtime(monkeypatch, bus)
    try:
        wb.connect_runtime(target="real")
        assert wb.l1_scan["dm_ok"] and wb.l1_scan["servo_ok"]
        scan = wb.run_l1_scan()
        assert not (scan["hardware_issues"] or scan["dm_issues"] or scan["servo_issues"])
        assert {r["name"]: r["q_deg"] for r in scan["dm_motors"] + scan["servos"]} == pytest.approx(angles, abs=.01)
        assert wb.runtime.fsm.state.value == "IDLE" and not bus.enabled
    finally:
        wb.close()


def test_root_reads_diagnostics_without_enabling(cfg, monkeypatch):
    wb = RealDeployWorkbench(cfg, root=True, enable_gamepad=False, install_process_hooks=False)
    bus = Bench(cfg)
    servo = bus.trace.servos[cfg.servo_joints[0].name]
    servo.calibrated = False
    bus.trace.imu.acc_m_s2[:] = 0
    read = bus.read_motor_registers
    monkeypatch.setattr(bus, "read_motor_registers", lambda name: {})

    install_bench_runtime(monkeypatch, bus)
    try:
        wb.connect_runtime(target="real")
        scan = wb.l1_scan
        assert not scan["dm_ok"] and not scan["servo_ok"] and not scan["imu"]["ok"]
        wb.runtime_action({"action": "set_safety_confirm", "confirmed": True})
        with pytest.raises(RuntimeError, match="设备异常"):
            wb.runtime.enter_damping()
        assert wb.runtime.fsm.state.value == "IDLE" and not bus.enabled
        servo.calibrated = True
        bus.trace.imu.acc_m_s2[2] = 9.81
        monkeypatch.setattr(bus, "read_motor_registers", read)
        scan = wb.run_l1_scan()
        assert scan["dm_ok"] and scan["servo_ok"] and scan["imu"]["ok"]
        assert not bus.enabled
    finally:
        wb.close()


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
    wb.connect_runtime(target="real", deploy_mode="biped-only")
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
            assert kwargs["rl_policy_mode"] is True
            return filter_commands(*args, **kwargs)

        monkeypatch.setattr(rt.arbiter, "filter_commands", check_limits)
        rt.step_control_once(now=rt.fsm.state_entered_at + rt.fsm._rl_blend_dur_s + 0.005)
        assert rt.fsm.state.value == "RL_POLICY"
        assert all(
            bus.commands[j.name][:2] == pytest.approx(
                (
                    min(j.kp_nom, cfg.safety.rl_dm3507_kp_max) if j.actuator == "DM3507" else j.kp_nom,
                    min(j.kd_nom, cfg.safety.rl_dm3507_kd_max) if j.actuator == "DM3507" else j.kd_nom,
                )
            )
            for j in cfg.dm_joints
        )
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

    install_bench_runtime(monkeypatch, bus)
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


def test_rb_then_short_a_enters_crawl_rl_and_release_rb_estops(cfg, monkeypatch):
    from policy_core.gamepad import GamepadCommandBackend, GamepadSnapshot
    from web.robot_renderer import _euler_rpy_deg_to_quat_wxyz as quat

    class FakePad:
        def __init__(self):
            self.buttons = [False] * 16

        def poll(self):
            return GamepadSnapshot(
                connected=True,
                name="FakeGameSir",
                path="/dev/input/js0",
                axes=(0.0,) * 8,
                buttons=tuple(self.buttons),
            )

        def close(self):
            pass

        def refresh(self):
            pass

    wb = RealDeployWorkbench(cfg, root=True, enable_gamepad=False, install_process_hooks=False)
    bus = Bench(cfg)
    crawl_q, _ = cfg.compute_crawl_pose()
    bus.trace.q_policy[:] = crawl_q
    bus.trace.imu.quat_wxyz = quat(0.0, 82.0, 0.0)
    for j in cfg.servo_joints:
        bus.trace.servos[j.name].q = float(crawl_q[j.policy_idx])

    install_bench_runtime(monkeypatch, bus)
    try:
        wb.connect_runtime(target="real", deploy_mode="crawl-only")
        rt = wb.runtime
        pad = FakePad()
        rt.gamepad_backend = GamepadCommandBackend(reader=pad)
        monkeypatch.setattr(rt._gamepad_link, "poll", lambda snap, now=None: snap.connected)
        rt.operator_heartbeat()

        wb.runtime_action({"action": "set_safety_confirm", "confirmed": True})
        wb.runtime_action({"action": "damping"})
        wb.runtime_action({"action": "stand_up", "pose_name": "crawl"})

        t = rt.fsm.state_entered_at
        # Advance crawl slow_pd stand-up in bounded ticks (per-step dt is capped at 0.05s)
        for _ in range(200):
            t += 0.05
            rt.step_control_once(now=t)
            if rt.fsm.stand_progress >= 1.0:
                break
        assert rt.fsm.state.value == "STAND_UP" and rt.fsm.stand_progress >= 1.0

        # 1) Short-press A WITHOUT RB -> stays in STAND_UP
        pad.buttons[0] = True
        rt.step_control_once(now=t + 0.05)
        pad.buttons[0] = False
        rt.step_control_once(now=t + 0.15)
        assert rt.fsm.state.value == "STAND_UP"

        # 2) Press A FIRST, then hold RB, then release A -> stays in STAND_UP (must hold RB first!)
        pad.buttons[0] = True
        rt.step_control_once(now=t + 0.20)
        pad.buttons[7] = True
        rt.step_control_once(now=t + 0.25)
        pad.buttons[0] = False
        rt.step_control_once(now=t + 0.30)
        assert rt.fsm.state.value == "STAND_UP"

        # 3) Holding RB alone for > 1.5s does NOT auto-start RL
        rt.step_control_once(now=t + 2.00)
        assert rt.fsm.state.value == "STAND_UP"

        # 4) Holding RB + LONG-press A (> 0.6s) -> stays in STAND_UP
        pad.buttons[0] = True
        rt.step_control_once(now=t + 2.10)
        pad.buttons[0] = False
        rt.step_control_once(now=t + 2.90)
        assert rt.fsm.state.value == "STAND_UP"

        # 5) Holding RB + SHORT-press A (<= 0.6s) -> enters crawl RL_POLICY immediately!
        pad.buttons[0] = True
        rt.step_control_once(now=t + 3.00)
        pad.buttons[0] = False
        rt.step_control_once(now=t + 3.20)
        assert rt.fsm.state.value == "RL_POLICY"
        assert rt.gated.active_mode == "crawl"
        assert rt.blackbox.is_recording

        # 6) Releasing RB while in RL_POLICY still immediately triggers E_STOP!
        pad.buttons[7] = False
        rt.step_control_once(now=t + 3.25)
        assert rt.fsm.state.value == "E_STOP"
        assert not bus.enabled
    finally:
        wb.close()


def test_real_servo_active_control_streaming_and_gamepad_split_fractions(cfg, monkeypatch):
    """Verify all 3 DSPower servos stream 0x2A (80ms in STAND_UP, 25ms in RL), disable on E-STOP/RT,
    and gamepad scales vx=0.75 while wz=1.0."""
    from runtime.hardware_io import RealHardwareTransport
    from policy_core.gamepad import GamepadSnapshot
    import threading

    # 1) RealHardwareTransport tick conversion + active 0x28/0x2A framing + emergency disable
    tr = RealHardwareTransport(cfg, enable_imu=False, enable_servos=False)
    assert tr.servo_rad_to_ticks("head_yaw", 0.0) == 1290
    assert tr.servo_rad_to_ticks("tail_pitch", math.radians(-115.0)) == 1462
    assert tr.servo_rad_to_ticks("tail_yaw", 0.0) == 1128
    # Clamps strictly to XML jnt_range_rad (head_yaw ±45° -> 1290 ± 512)
    assert tr.servo_rad_to_ticks("head_yaw", math.radians(90.0)) == 1802
    assert tr.servo_rad_to_ticks("head_yaw", math.radians(-90.0)) == 778

    class FakeBus:
        def __init__(self):
            self.sent = []
            self.torque = {1: 0, 2: 0, 3: 0}
            self.pos = {1: 1290, 2: 2770, 3: 1128}

        def send(self, frame: bytes):
            self.sent.append(frame)
            sid, _ln, op, addr = frame[2], frame[3], frame[4], frame[5]
            if op == 3 and addr == 0x28:
                self.torque[sid] = frame[6]
            elif op == 3 and addr == 0x2A:
                self.pos[sid] = int.from_bytes(frame[6:8], "big")

        def query(self, sid, addr, size):
            if addr == 0x38:
                return 0, self.pos[sid].to_bytes(2, "big")
            if addr == 0x3E:
                return 0, bytes([74])
            if addr == 0x3F:
                return 0, bytes([32])
            if addr == 0x28:
                return 0, bytes([self.torque[sid]])
            return 0, bytes(size)

    fake_bus = FakeBus()
    tr._servo_port = fake_bus
    tr.SERVO_WRITE_ACK_WAIT_S = 0.0
    # Before release_inhibit(), enabling servos MUST be rejected!
    with pytest.raises(RuntimeError, match="急停锁存"):
        tr.set_servo_torque(None, True)
    tr.release_inhibit()
    res = tr.set_servo_torque(None, True)
    assert res == {1: True, 2: True, 3: True}
    assert fake_bus.torque == {1: 1, 2: 1, 3: 1}

    tr.send_servo_targets(
        {"head_yaw": math.radians(10.0), "tail_pitch": math.radians(-115.0), "tail_yaw": math.radians(-15.0)},
        mode="full",
        runtime_ms=80,
    )
    # Run one short _servo_worker cycle in background and verify 0x2A frames with runtime_ms=80
    tr._servo_stop.clear()
    thr = threading.Thread(target=tr._servo_worker, daemon=True)
    thr.start()
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline and fake_bus.pos[2] != 1462:
        time.sleep(0.01)
    assert fake_bus.pos[2] == 1462
    write_frames = [f for f in fake_bus.sent if f[4] == 3 and f[5] == 0x2A]
    assert any(int.from_bytes(f[8:10], "big") == 80 for f in write_frames)
    # Live angle decoding works for tail_pitch too (not hardcoded 0.0)
    with tr._servo_lock:
        assert math.isclose(math.degrees(tr._servo_states["tail_pitch"].q), -115.0, abs_tol=0.2)

    # Async RT disable stops 0x2A and sends 0x28=0
    tr.request_servos_off_async()
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline and any(fake_bus.torque.values()):
        time.sleep(0.01)
    assert fake_bus.torque == {1: 0, 2: 0, 3: 0}
    tr._servo_stop.set()
    thr.join(timeout=1.0)

    # 2) Explicit per-posture gamepad velocity limits (default max 0.3 / 0.2 / 0.3) & pure trapezoidal ramp
    rt = DeployRuntime(cfg, target="sim", deploy_mode="crawl-only", enable_gamepad=True, install_process_hooks=False)
    try:
        m = rt.gamepad_backend.mapping
        assert m.fraction == pytest.approx(1.0)
        assert m.turn_fraction == pytest.approx(1.0)
        assert m.filter_alpha == pytest.approx(1.0)
        bi_lim = rt.gamepad_velocity_limits["biped"]
        cr_lim = rt.gamepad_velocity_limits["crawl"]
        assert (bi_lim.vx_fwd, bi_lim.vx_rev, bi_lim.vy_max, bi_lim.wz_max) == pytest.approx((0.30, 0.20, 0.20, 0.30))
        assert (cr_lim.vx_fwd, cr_lim.vx_rev, cr_lim.vy_max, cr_lim.wz_max) == pytest.approx((0.30, 0.15, 0.08, 0.20))

        limits = cr_lim.to_twist_limits()
        neutral = GamepadSnapshot(connected=True, axes=(0.0,) * 8, buttons=(False,) * 16)
        rt.gamepad_backend._gate.step(neutral, True, False, limits, 0.02)
        # Full forward (axis 1 = -1 -> +vx) + full left turn (axis 2 = -1 -> +wz)
        full_stick = GamepadSnapshot(connected=True, axes=(0.0, -1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0), buttons=(False,) * 16)
        trace = []
        for _ in range(80):
            out = rt.gamepad_backend._gate.step(full_stick, True, False, limits, 0.02)
            trace.append(out)
        # Verify linear trapezoidal ramp slope (dv/dt = vx_fwd / ramp_seconds) and flat top
        expected_step_dv = cr_lim.vx_fwd / cr_lim.ramp_seconds * 0.02
        assert trace[1][0] - trace[0][0] == pytest.approx(expected_step_dv, abs=1e-4)
        assert trace[10][0] - trace[9][0] == pytest.approx(expected_step_dv, abs=1e-4)
        assert trace[-1][0] == pytest.approx(0.30, abs=1e-3)
        assert trace[-1][2] == pytest.approx(0.20, abs=1e-3)
    finally:
        rt.stop()


def test_gamepad_velocity_limits_persistence_clamping_and_web_api(tmp_path):
    """Verify separate biped/crawl velocity limits save to YAML, clamp to model twist_ranges, and work via Web API."""
    import http.client
    import json
    from runtime.config import load_deploy_config, load_gamepad_velocity_limits
    from web.workbench import RealDeployWorkbench
    from web.server import RealDeployWebServer

    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    cfg.gamepad_velocity_path = tmp_path / "gamepad_velocity.yaml"

    wb = RealDeployWorkbench(cfg, enable_gamepad=False, install_process_hooks=False, run_initial_l0=False)
    srv = RealDeployWebServer(wb, port=0)
    port = srv.start()
    try:
        # POST updated biped & crawl limits (including out-of-range values that must clamp to model max)
        payload = {
            "biped": {"vx_fwd": 0.45, "vx_rev": 0.25, "vy_max": 0.18, "wz_max": 0.35, "ramp_seconds": 1.0},
            "crawl": {"vx_fwd": 0.99, "vx_rev": 0.99, "vy_max": 0.99, "wz_max": 0.99, "ramp_seconds": 0.6},
            "save": True,
        }
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3.0)
        body = json.dumps(payload).encode("utf-8")
        conn.request("POST", "/api/gamepad/velocity", body=body, headers={"Content-Type": "application/json", "Origin": f"http://127.0.0.1:{port}"})
        resp = conn.getresponse()
        res = json.loads(resp.read().decode("utf-8"))
        conn.close()
        assert resp.status == 200 and res["ok"] is True
        gv = res["gamepad_velocity"]
        assert gv["saved"] is True
        assert gv["biped"] == {"vx_fwd": 0.45, "vx_rev": 0.25, "vy_max": 0.18, "wz_max": 0.35, "ramp_seconds": 1.0}
        # Crawl must clamp cleanly to model twist_ranges (0.50 / 0.15 / 0.08 / 0.20)
        assert gv["crawl"] == {"vx_fwd": 0.5, "vx_rev": 0.15, "vy_max": 0.08, "wz_max": 0.2, "ramp_seconds": 0.6}
        assert cfg.gamepad_velocity_path.is_file()

        # Reload from saved YAML and confirm exact persistence
        reloaded = load_gamepad_velocity_limits(cfg.twist_ranges, path=cfg.gamepad_velocity_path)
        assert reloaded["biped"].vx_fwd == pytest.approx(0.45)
        assert reloaded["biped"].ramp_seconds == pytest.approx(1.0)
        assert reloaded["crawl"].vx_fwd == pytest.approx(0.50)
        assert reloaded["crawl"].ramp_seconds == pytest.approx(0.6)
    finally:
        srv.stop()


def test_biped_rb_short_a_handoff_no_windup_and_dm_only_near_static(cfg, monkeypatch):
    """Verify biped RL parity with quadruped fixes:
    1. RB + short-press A enters biped RL from biped STAND_UP even when blackbox is not yet recording
       (guards against missing BlackboxRecorder.is_saving and hardcoded crawl posture).
    2. Biped near_static checks only 20 DM joints so unpowered/offset servos keep 0.04s quick balance blend.
    3. Real-limits biped gamepad reverse clamps DriveGate limit before integration (zero release windup lag).
    """
    from policy_core.gamepad import DriveMapping, GamepadCommandBackend, GamepadSnapshot

    class FakePad:
        def __init__(self):
            self.axes = [0.0] * 8
            self.buttons = [False] * 16

        def poll(self):
            return GamepadSnapshot(
                connected=True,
                name="FakeGameSir",
                path="/dev/input/js0",
                axes=tuple(self.axes),
                buttons=tuple(self.buttons),
            )

        def close(self):
            pass

        def refresh(self):
            pass

    wb = RealDeployWorkbench(cfg, root=True, enable_gamepad=False, install_process_hooks=False)
    bus = Bench(cfg)
    biped_q = cfg.default_biped_policy.copy()
    # Simulate tail_pitch sitting at -1.0 rad (e.g. hold_zero / resting from crawl) while all 20 DM joints match biped
    tail_idx = cfg.by_name["tail_pitch"].policy_idx
    biped_q[tail_idx] = -1.0
    bus.trace.q_policy[:] = biped_q
    bus.trace.servos["tail_pitch"].q = -1.0

    install_bench_runtime(monkeypatch, bus)
    try:
        wb.connect_runtime(target="real", deploy_mode="biped-only", servo_mode="hold_zero")
        rt = wb.runtime
        pad = FakePad()
        rt.gamepad_backend = GamepadCommandBackend(
            mapping=DriveMapping(fraction=0.75, turn_fraction=1.0),
            reader=pad,
        )
        monkeypatch.setattr(rt._gamepad_link, "poll", lambda snap, now=None: snap.connected)
        rt.operator_heartbeat()

        wb.runtime_action({"action": "set_safety_confirm", "confirmed": True})
        wb.runtime_action({"action": "damping"})
        # Use direct enter_stand_up without workbench auto-record so blackbox.is_recording is False
        rt.enter_stand_up(pose_name="biped", slow_pd_mode=True)
        assert not rt.blackbox.is_recording and not rt.blackbox.is_saving

        t = rt.fsm.state_entered_at
        for _ in range(200):
            t += 0.05
            rt.step_control_once(now=t)
            if rt.fsm.stand_progress >= 1.0:
                break
        assert rt.fsm.state.value == "STAND_UP" and rt.fsm.stand_progress >= 1.0

        # Hold RB + short-press A in biped STAND_UP MUST be rejected (A is crawl-only!)
        pad.buttons[7] = True
        rt.step_control_once(now=t + 0.02)
        pad.buttons[0] = True
        rt.step_control_once(now=t + 0.04)
        pad.buttons[0] = False
        rt.step_control_once(now=t + 0.06)
        assert rt.fsm.state.value == "STAND_UP"

        # Hold RB + short-press Y (buttons[4]) -> enters biped RL, starts blackbox cleanly, keeps 0.04s quick blend!
        pad.buttons[4] = True
        rt.step_control_once(now=t + 0.08)
        pad.buttons[4] = False
        rt.step_control_once(now=t + 0.15)
        assert rt.fsm.state.value == "RL_POLICY"
        assert rt.gated.active_mode == "biped"
        assert rt.blackbox.is_recording
        assert rt.fsm._rl_blend_dur_s == pytest.approx(0.04)

        # Pull left stick full reverse (axis 1 = +1 -> -vx) for 2s, then release -> immediate decay (no windup)
        t += 0.20
        rt.step_control_once(now=t)  # arm neutral
        pad.axes[1] = 1.0
        for _ in range(400):
            t += 0.005
            rt.step_control_once(now=t)
        vx_full_rev = float(rt._active_cmd_vel[0])
        assert -cfg.biped_reverse_mps <= vx_full_rev <= -0.10
        # Release stick: within 50ms vx must already have moved noticeably toward 0 (no 330ms stuck plateau!)
        pad.axes[1] = 0.0
        for _ in range(10):
            t += 0.005
            rt.step_control_once(now=t)
        assert float(rt._active_cmd_vel[0]) > vx_full_rev + 0.01

        # Releasing RB immediately triggers E_STOP
        pad.buttons[7] = False
        rt.step_control_once(now=t + 0.005)
        assert rt.fsm.state.value == "E_STOP"
        assert not bus.enabled
    finally:
        wb.close()


def test_x_posture_toggle_auto_switches_blocks_reentry_and_resets_stick_gate(cfg):
    """Verify X (buttons[3]) auto-toggles biped <-> quad in RL_POLICY, blocks mid-transition
    double-tap reversal, resets DriveGate during transition, and ignores LB (buttons[6])."""
    from policy_core.gamepad import DriveMapping, GamepadCommandBackend, GamepadSnapshot

    class FakePad:
        def __init__(self):
            self.axes = [0.0] * 8
            self.buttons = [False] * 16

        def poll(self):
            return GamepadSnapshot(
                connected=True,
                name="FakeGameSir",
                path="/dev/input/js0",
                axes=tuple(self.axes),
                buttons=tuple(self.buttons),
            )

        def close(self):
            pass

        def refresh(self):
            pass

    rt = DeployRuntime(
        cfg,
        target="sim",
        deploy_mode="full",
        servo_mode="hold_zero",
        enable_gamepad=False,
        install_process_hooks=False,
        simulate_real_limits=True,
    )
    pad = FakePad()
    rt.gamepad_backend = GamepadCommandBackend(
        mapping=DriveMapping(fraction=0.75, turn_fraction=1.0),
        reader=pad,
    )
    try:
        rt.open()
        rt.enter_stand_up(pose_name="crawl", duration_s=0.5)
        t = rt.fsm.state_entered_at
        for _ in range(120):
            t += 0.005
            rt.step_control_once(now=t)
        rt.enter_rl_policy(posture="crawl")
        assert rt.gated.active_mode == "crawl"
        t = rt.fsm.state_entered_at
        rt.step_control_once(now=t + 0.005)  # observe X released once + arm stick

        # Pressing LB (buttons[6]) must NOT trigger posture switch in Stage 05
        pad.buttons[6] = True
        rt.step_control_once(now=t + 0.010)
        pad.buttons[6] = False
        rt.step_control_once(now=t + 0.015)
        assert rt.gated.active_mode == "crawl" and rt.gated.direction is None

        # Push forward stick while crawling, then press X -> starts crawl->biped AND resets DriveGate!
        pad.axes[1] = -1.0
        for k in range(20):
            t += 0.005
            rt.step_control_once(now=t)
        assert rt.gamepad_backend.active is True

        pad.buttons[3] = True  # X rising edge
        t += 0.005
        rt.step_control_once(now=t)
        rt.step_policy_once()
        pad.buttons[3] = False
        t += 0.005
        rt.step_control_once(now=t)
        assert rt.gated.direction == "up"
        # DriveGate must be reset/blocked during transition so stick cannot build hidden velocity
        assert rt.gamepad_backend.active is False
        assert rt.gamepad_backend.armed is False

        # Pressing X again mid-transition MUST be rejected (no mid-air reversal to down!)
        pad.buttons[3] = True
        t += 0.005
        rt.step_control_once(now=t)
        pad.buttons[3] = False
        assert rt.gated.direction == "up"
        assert "过渡进行中" in rt._last_error

        # Release stick and finish crawl -> up -> biped transition cleanly (no tracking trip!)
        pad.axes[1] = 0.0
        for i in range(1300):
            if i % 4 == 0:
                rt.step_policy_once()
            t += 0.005
            rt.step_control_once(now=t)
            assert rt.fsm.state.value == "RL_POLICY", rt.fsm.reason
            assert not rt.safety_policy.monitor.latched, rt.safety_policy.monitor.reason
        assert rt.gated.active_mode == "biped" and rt.gated.direction is None

        # Now press X from steady biped -> auto-toggles to quad (starts braking/down)!
        pad.buttons[3] = True
        t += 0.005
        rt.step_control_once(now=t)
        rt.step_policy_once()
        pad.buttons[3] = False
        assert rt.gated._pending_request == "quad"
    finally:
        rt.stop()


def test_watchdog_gamepad_disconnect_latches_once_and_disable_bounds_wait(cfg):
    """Guard against two real-hardware quadruped bugs that also affect biped:
    1. Gamepad disconnect sets _estop_latched so watchdog loop does not double-fire E-STOP 7ms later.
    2. RealHardwareTransport.emergency_disable_all bounds _wait_feedback to disable_timeout_ms
       so a dead motor does not leave a lingering worker thread past the deadline.
    """
    from fsm.watchdog import MultiChannelWatchdog
    from runtime.hardware_io import RealHardwareTransport
    from DM_CAN import DM_Motor_Type, Motor

    # 1) Watchdog single-shot latch on gamepad disconnect
    trips: list[str] = []
    wd = MultiChannelWatchdog(
        cfg.safety,
        on_emergency_disable=trips.append,
        on_soft_trip=lambda _: None,
        is_armed_fn=lambda: True,
        is_policy_active_fn=lambda: True,
        install_process_hooks=False,
    )
    t0 = 100.0
    wd.kick_control(t0)
    wd.kick_policy(t0)
    wd.update_can(ok=True, now=t0)
    wd.update_imu(connected=True, quat_wxyz=(1.0, 0.0, 0.0, 0.0), now=t0)
    wd.update_gamepad(connected=True, now=t0)
    wd.update_gamepad(connected=False, now=t0 + 0.01)
    assert len(trips) == 1
    assert wd._estop_latched is True
    # Second disconnect edge while latched does not double-fire
    wd.update_gamepad(connected=False, now=t0 + 0.02)
    assert len(trips) == 1
    wd.reset_latches(now=t0 + 0.03)
    assert wd._estop_latched is False

    # 2) emergency_disable_all exits its worker thread before disable_timeout_ms even if a motor never replies
    tr = RealHardwareTransport(cfg, enable_imu=False, enable_servos=False)
    tr._is_open = True
    j = cfg.dm_joints[0]
    m = Motor(DM_Motor_Type[j.actuator], j.tx_id, j.rx_id)

    class DeadCtrl:
        def send_special(self, motor, code):
            pass

        def recv(self):
            pass

    ctrl = DeadCtrl()
    tr._controllers = {j.bus: ctrl}
    tr._motors = {j.name: m}
    tr._joint_ctrl = {j.name: ctrl}
    with pytest.raises(RuntimeError, match="未确认电机状态"):
        tr.emergency_disable_all(repeats=1)
    assert all(not w.is_alive() for w in tr._disable_workers)


def test_stand_up_ankle_gains_and_bumpless_rl_handoff_torque_continuity(cfg):
    """Verify:
    1. STAND_UP uses 45.0 / 1.80 for left/right ankles (22.5 / 1.80 when static_kp_scale=0.5).
    2. STAND_UP -> RL_POLICY smoothly blends kp/kd AND preserves exact convex spring torque
       (zero 20~40 ms torque dip and zero mid-blend overshoot).
    """
    from fsm.state_machine import DeployStateMachine

    fsm = DeployStateMachine(cfg)
    t0 = 10.0
    q_stand = cfg.default_biped_policy.copy()
    # Simulate realistic gravity sag during STAND_UP: knee sagged +3°, ankle sagged +2°
    idx_lk = cfg.by_name["left_knee"].policy_idx
    idx_la = cfg.by_name["left_ankle_pitch"].policy_idx
    idx_ra = cfg.by_name["right_ankle_pitch"].policy_idx
    q_meas = q_stand.copy()
    q_meas[idx_lk] += math.radians(3.0)
    q_meas[idx_la] += math.radians(2.0)
    q_meas[idx_ra] -= math.radians(2.0)

    # 1) Check L3 static_test=True (half kp scale)
    fsm.request_damping(now=t0)
    fsm.request_stand_up(q_stand, pose_name="biped", static_test=True, now=t0 + 0.1)
    dm_l3, _, _, _ = fsm.compute_commands(q_meas, q_stand, now=t0 + 4.0)
    assert dm_l3["left_ankle_pitch"][:2] == pytest.approx((22.5, 1.8))
    assert dm_l3["right_ankle_pitch"][:2] == pytest.approx((22.5, 1.8))

    # 2) Check L4 normal STAND_UP (full kp scale)
    fsm.request_stand_up(q_stand, pose_name="biped", static_test=False, now=t0 + 5.0)
    dm_st, _, _, _ = fsm.compute_commands(q_meas, q_stand, now=t0 + 9.0)
    assert dm_st["left_ankle_pitch"][:2] == pytest.approx((45.0, 1.8))
    assert dm_st["right_ankle_pitch"][:2] == pytest.approx((45.0, 1.8))
    tau_st_lk = dm_st["left_knee"][0] * (dm_st["left_knee"][2] - float(q_meas[idx_lk]))
    tau_st_la = dm_st["left_ankle_pitch"][0] * (dm_st["left_ankle_pitch"][2] - float(q_meas[idx_la]))

    # 3) Enter RL_POLICY with policy target demanding the same holding torque at kp_rl=8.709
    q_pol = q_meas.copy()
    kp_rl = cfg.by_name["left_knee"].kp_nom
    q_pol[idx_lk] = q_meas[idx_lk] + tau_st_lk / kp_rl
    q_pol[idx_la] = q_meas[idx_la] + tau_st_la / kp_rl

    t_rl = t0 + 9.05
    fsm.request_rl_policy(q_meas, blend_in_s=0.04, now=t_rl)
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        dm_rl, _, _, _ = fsm.compute_commands(q_meas, q_pol, now=t_rl + frac * 0.04)
        # Spring torque must stay flat (ZERO dip, ZERO overshoot!) throughout the blend
        tau_lk = dm_rl["left_knee"][0] * (dm_rl["left_knee"][2] - float(q_meas[idx_lk]))
        tau_la = dm_rl["left_ankle_pitch"][0] * (dm_rl["left_ankle_pitch"][2] - float(q_meas[idx_la]))
        assert tau_lk == pytest.approx(tau_st_lk, abs=1e-4)
        assert tau_la == pytest.approx(tau_st_la, abs=1e-4)
        if frac == 0.0:
            assert dm_rl["left_ankle_pitch"][:2] == pytest.approx((45.0, 1.8))
        elif frac == 1.0:
            assert dm_rl["left_ankle_pitch"][:2] == pytest.approx((kp_rl, cfg.by_name["left_ankle_pitch"].kd_nom))
