"""BUG-085–095 regressions. In-memory devices only; never open physical hardware."""
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import math
import sys
import threading
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runtime.config import load_deploy_config
from runtime.control_loop import DeployRuntime
from runtime.hardware_io import LocalSimTransport, RealHardwareTransport
from runtime.field_validation import firmware_timeout_error, GamepadLinkMonitor
from fsm.watchdog import MultiChannelWatchdog
from fsm.safety_arbiter import SafetyArbiter
from preflight.check_align_interactive import JointAlignmentWizard
from preflight.check_hw_readonly import run_l1_health_scan
from telemetry.blackbox import BlackboxRecorder
from policy_core.gamepad import GamepadSnapshot
from dmcan_fd.dmcan_bus import DMCanFDAdapter, DMCanFDController, RxCanFrame
from DM_CAN import Motor, DM_Motor_Type
from digital_twin.core.imu_driver import BaseImuSource, HipnucSerialImuDriver


@pytest.fixture
def cfg(tmp_path):
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    return cfg


def test_can_preserves_arrival_rejects_reordering_and_backlog(cfg):
    j = cfg.dm_joints[0]
    ctrl = DMCanFDController(SimpleNamespace(drain_rx=lambda: []))
    motor = Motor(DM_Motor_Type[j.actuator], j.tx_id, j.rx_id)
    ctrl.addMotor(motor, j.channel)
    def frame(stamp, position=0x80):
        return RxCanFrame(j.channel, j.rx_id, bytes([0x10, position, 0, 0x80, 0, 0, 30, 30]), 0, stamp)
    old = time.monotonic() - 0.5
    ctrl._dispatch_frame(frame(old))
    assert motor.getAgeMs() >= 500
    assert motor.last_rx_time == old
    ctrl._dispatch_frame(frame(old - 1, 0))
    assert motor.rx_count == 1 and motor.last_rx_time == old
    ctrl.max_feedback_age_s = cfg.safety.can_timeout_ms / 1000
    ctrl._dispatch_frame(frame(time.monotonic() - 0.1))
    assert motor.rx_count == 1
    fresh = time.monotonic()
    ctrl._dispatch_frame(frame(fresh))
    assert motor.last_rx_time == fresh and motor.rx_count == 2


def test_state_ack_requires_arrival_after_command(cfg):
    tr = RealHardwareTransport(cfg)
    j = cfg.dm_joints[0]
    motor = Motor(DM_Motor_Type[j.actuator], j.tx_id, j.rx_id)
    tr._motors[j.name] = motor
    sent = time.monotonic()
    class Bus:
        def recv(self):
            motor.recv_data(0, 0, 0, err=0, received_at=sent - 0.001)
    with pytest.raises(RuntimeError, match="未确认"):
        tr._wait_feedback([j.name], enabled=False, requested_at={j.name: sent}, controllers=[Bus()])
    # An acknowledgement received synchronously during send is also accepted.
    motor.recv_data(0, 0, 0, err=0)
    tr._wait_feedback([j.name], enabled=False, requested_at={j.name: sent}, controllers=[])


def test_partial_enable_is_armed_and_late_completion_cannot_rearm(cfg, monkeypatch):
    rt = DeployRuntime(cfg, enable_gamepad=False, install_process_hooks=False)
    rt.open()
    entered, release = threading.Event(), threading.Event()
    errors = []
    def enable(_):
        entered.set()
        assert release.wait(1)
    monkeypatch.setattr(rt.transport, "enable_motors", enable)
    def motion():
        try:
            rt.enter_damping()
        except RuntimeError as exc:
            errors.append(str(exc))
    thread = threading.Thread(target=motion)
    rt.watchdog.kick_control(time.monotonic() - 1)
    rt.watchdog.update_can(ok=True, now=time.monotonic() - 1)
    thread.start()
    try:
        assert entered.wait(1)
        assert rt.fsm.state.value == "IDLE"
        assert rt.watchdog.check_once()[0] == "estop"
        rt.emergency_stop("test")
        with pytest.raises(RuntimeError):
            rt.clear_estop()
    finally:
        release.set()
        thread.join(1)
        rt.stop()
    assert errors and rt.fsm.state.value == "E_STOP"


def fake_adapter():
    a = DMCanFDAdapter.__new__(DMCanFDAdapter)
    a._opened, a._dev = True, object()
    a._lib = SimpleNamespace(dmcan_device_send_can=lambda *args: True)
    a.canfd = a.brs = False
    a._tx_lock = threading.Lock()
    a._rx_queue = deque()
    a.tx_count = a.tx_errors = 0
    return a


def test_tx_lock_is_bounded_and_inhibit_is_checked_at_send():
    adapter = fake_adapter()
    adapter._tx_lock.acquire()
    start = time.monotonic()
    with pytest.raises(Exception, match="lock timeout"):
        adapter.send_frame(0, 1, b'12345678')
    assert time.monotonic() - start < 0.1
    adapter._tx_lock.release()
    adapter.motion_inhibit = threading.Event()
    adapter.motion_inhibit.set()
    with pytest.raises(Exception, match="inhibited"):
        adapter.send_frame(0, 1, bytes([255] * 7 + [252]))
    adapter.send_frame(0, 1, bytes([255] * 7 + [253]))
    assert adapter.tx_count == 1


def test_stuck_native_bus_does_not_block_other_devices(cfg):
    tr = RealHardwareTransport(cfg)
    release, entered, servo_off = threading.Event(), threading.Event(), threading.Event()
    upper_sent = []
    class Bus:
        def __init__(self, stuck): self.stuck = stuck
        def send_special(self, m, cmd):
            if self.stuck:
                entered.set()
                release.wait(2)
            else:
                upper_sent.append(cmd)
    low, high = Bus(True), Bus(False)
    tr._controllers = {'lower': low, 'upper': high}
    for j in cfg.dm_joints:
        tr._motors[j.name] = Motor(DM_Motor_Type[j.actuator], j.tx_id, j.rx_id)
        tr._joint_ctrl[j.name] = low if j.bus == 'can_lower' else high
    tr._force_servos_off = servo_off.set
    tr._can_lock.acquire()
    t0 = time.monotonic()
    try:
        with pytest.raises(RuntimeError, match="截止时间"):
            tr.emergency_disable_all()
        assert time.monotonic() - t0 < 0.2
        assert entered.is_set() and servo_off.is_set() and len(upper_sent) == 30
        workers = list(tr._disable_workers)
        with pytest.raises(RuntimeError, match="仍阻塞"):
            tr.emergency_disable_all()
        assert tr._disable_workers == workers
    finally:
        tr._can_lock.release()
        release.set()
        for thread in tr._disable_workers:
            thread.join(1)


@pytest.mark.parametrize('q,gyro,acc', [
    ([0, 0, 0, 0], [0]*3, [0, 0, 9.81]),
    ([float('nan'), 0, 0, 0], [0]*3, [0, 0, 9.81]),
    ([2, 0, 0, 0], [0]*3, [0, 0, 9.81]),
    (None, [0]*3, [0, 0, 9.81]),
    ([1, 0, 0, 0], None, [0, 0, 9.81]),
    ([1, 0, 0, 0], [0]*3, [0, float('inf'), 9.81]),
])
def test_imu_rejects_raw_invalid_fields(q, gyro, acc):
    with pytest.raises(ValueError):
        BaseImuSource()._transform_sample(q, gyro, acc)


def test_imu_receiver_marks_missing_fields_invalid(monkeypatch):
    driver = HipnucSerialImuDriver()
    sample = dict(quaternion_wxyz=[1,0,0,0], euler_rad=[0,0,0], acceleration_m_s2=[0,0,9.81])
    class Port:
        def read(self, *args, **kwargs):
            driver._stop_ev.set()
            return b'fake'
        def close(self): pass
    driver._serial = Port()
    monkeypatch.setattr('digital_twin.core.imu_driver._load_official_hipnuc_decoder', lambda: None)
    monkeypatch.setattr('digital_twin.core.imu_driver._FallbackHi91Decoder.feed', lambda *args: [sample])
    driver._run_loop()
    result = driver.get_latest()
    assert not result.connected and '原始帧无效' in result.error and result.timestamp_s == 0


def make_watchdog(cfg, armed=lambda: True, arming=lambda: 0.0):
    return MultiChannelWatchdog(cfg.safety, on_emergency_disable=lambda _: None, on_soft_trip=lambda _: None,
                               is_armed_fn=armed, is_policy_active_fn=lambda: True,
                               arming_started_fn=arming, install_process_hooks=False)


def feed_watchdog(wd, ts, sample_ts):
    wd.kick_control(ts)
    wd.kick_policy(ts)
    wd.update_can(ok=True, now=ts)
    wd.update_imu(connected=True, now=ts, sample_ts=sample_ts)


def test_static_imu_new_frames_are_healthy_and_old_samples_timeout(cfg):
    wd = make_watchdog(cfg)
    for i in range(30):
        ts = 100 + i * 0.02
        feed_watchdog(wd, ts, ts)
        assert wd.check_once(ts) == (None, '')
    feed_watchdog(wd, ts + 0.06, ts)
    wd.reset_latches(ts + 0.06)
    kind, reason = wd.check_once(ts + 0.06)
    assert kind == 'damping' and 'IMU' in reason
    wd = make_watchdog(cfg, arming=lambda: 100)
    feed_watchdog(wd, 100.3, 100.3)
    assert '使能握手超时' in wd.check_once(100.3)[1]


def test_firmware_timeout_requires_units_identity_and_measured_bound(cfg):
    name = cfg.dm_joints[0].name
    regs = dict(TIMEOUT=50, sw_ver=10, SN=123)
    assert firmware_timeout_error(cfg, name, regs, real=True)
    cfg.hardware_validation['firmware_watchdog'] = {name: dict(verified=True, evidence='fixture only',
        unit_ms=1, measured_stop_ms=60, timeout_raw=50, sw_ver=10, SN=123)}
    assert not firmware_timeout_error(cfg, name, regs, real=True)
    for key, value in [('TIMEOUT', 0xFFFFFFFF), ('TIMEOUT', 101), ('sw_ver', 11), ('SN', 124)]:
        assert firmware_timeout_error(cfg, name, {**regs, key: value}, real=True)
    cfg.hardware_validation['firmware_watchdog'][name]['measured_stop_ms'] = 101
    assert firmware_timeout_error(cfg, name, regs, real=True)


def test_l1_rejects_huge_timeout(cfg, monkeypatch):
    tr = LocalSimTransport(cfg)
    tr.open()
    original = tr.read_motor_registers
    monkeypatch.setattr(tr, 'read_motor_registers', lambda n: {**original(n), 'TIMEOUT': 0xFFFFFFFF})
    try:
        scan = run_l1_health_scan(cfg, tr)
        assert not scan['dm_ok'] and all(not row['reg_ok'] for row in scan['dm_motors'])
    finally:
        tr.close()


def test_unknown_receiver_cannot_hold_real_deadman(cfg):
    rt = DeployRuntime(cfg, enable_gamepad=False, install_process_hooks=False)
    rt.transport.is_real_hardware = True  # only gate evaluation; never open this transport
    rt._last_gamepad_snap = GamepadSnapshot(connected=True, buttons=tuple(i == 7 for i in range(10)))
    assert not rt._deadman_held()
    monitor = GamepadLinkMonitor({}, 300)
    assert not monitor.poll(rt._last_gamepad_snap)


def test_periodic_hid_reports_allow_static_input_and_loss_expires(monkeypatch):
    profile = dict(report_length=2, report_id=1, status_offset=1, connected_mask=1, connected_value=1)
    monitor = GamepadLinkMonitor(profile, 300)
    monitor._fd = 123
    reports = deque()
    def read(*args):
        if reports: return reports.popleft()
        raise BlockingIOError()
    monkeypatch.setattr('runtime.field_validation.os.read', read)
    monkeypatch.setattr('runtime.field_validation.os.close', lambda _: None)
    snapshot = GamepadSnapshot(connected=True)
    for i in range(20):
        reports.append(b'\x01\x01')
        assert monitor.poll(snapshot, 100 + i * 0.1)
    assert not monitor.poll(snapshot, 102.21)
    reports.append(b'\x01\x00')
    assert not monitor.poll(snapshot, 102.22)


def test_measured_limits_rejects_nonfinite_feedback(cfg):
    tr = LocalSimTransport(cfg)
    tr.open()
    try:
        snap = tr.read_snapshot()
        arb = SafetyArbiter(cfg)
        assert arb.check_measured_limits(snap) is None
        m = snap.dm_motors['head_roll']
        m.q = float('nan')
        assert 'NaN' in arb.check_measured_limits(snap)
        ok, reason, commands, _ = arb.filter_commands({'head_roll': (8, .5, .2, 0, 0)}, {}, snapshot=snap)
        assert not ok and 'NaN' in reason and not commands
    finally:
        tr.close()


def test_l2_requires_outward_measurement_margin(cfg):
    tr = LocalSimTransport(cfg)
    tr.open()
    try:
        snap = tr.read_snapshot()
        wizard = JointAlignmentWizard(cfg)
        j = cfg.by_name['head_roll']
        for degrees, which in [(-7.5, 'low'), (9.5, 'high')]:
            snap.q_policy[j.policy_idx] = math.radians(degrees)
            wizard.capture_stop(j.name, which, snap)
        assert not wizard.records[j.name]['limits_passed']
        for rad, which in zip(j.soft_limit_rad, ['low', 'high']):
            snap.q_policy[j.policy_idx] = rad + math.radians(-.6 if which == 'low' else .6)
            wizard.capture_stop(j.name, which, snap)
        assert wizard.records[j.name]['limits_passed']
    finally:
        tr.close()


def test_servo_uses_anchor_offset_and_ssot_direction(cfg):
    tr = RealHardwareTransport(cfg)
    j = cfg.by_name['head_yaw']
    anchor = cfg.dspower_cal[j.name]['anchor_ticks']
    assert tr.servo_angle_rad(j.name, anchor) == pytest.approx(0)
    cfg.dspower_cal[j.name]['offset_deg'] = 7
    assert math.degrees(tr.servo_angle_rad(j.name, anchor + 10)) == pytest.approx(7 + j.direction * 10 * 360 / j.counts_per_turn)
    del cfg.dspower_cal["tail_pitch"]
    with pytest.raises(ValueError, match='标定'):
        tr.servo_angle_rad('tail_pitch', 2048)


def record(rec, t=0):
    a = np.zeros(len(rec.joint_names))
    rec.record_frame(t_s=t, fsm_state='RL_POLICY', active_policy='biped', q_policy=a, dq_policy=a,
        tau_policy=a, q_target_policy=a, imu_quat_wxyz=np.array([1,0,0,0]), imu_gyro_b=np.zeros(3),
        imu_acc_b=np.array([0,0,9.81]), cmd_vel=np.zeros(3), kp_policy=a+8, kd_policy=a+.5,
        tau_ff_policy=a+.1, data_age_ms=a+3, imu_age_ms=2)


def test_blackbox_validates_destination_before_recording(tmp_path):
    path = tmp_path / 'file'
    path.write_text('not a directory')
    rec = BlackboxRecorder(path, joint_names=('joint',))
    with pytest.raises(OSError): rec.start()
    assert not rec.is_recording


def test_blackbox_failure_preserves_data_and_retry_succeeds(tmp_path, monkeypatch):
    rec = BlackboxRecorder(tmp_path, joint_names=('joint',))
    rec.start()
    record(rec)
    save = rec._atomic_npz
    monkeypatch.setattr(rec, '_atomic_npz', lambda *args: (_ for _ in ()).throw(OSError('full disk')))
    rec.request_flush()
    assert rec._done.wait(1)
    assert len(rec._frames) == 1 and not rec.healthy and rec.status_dict()['error']
    with pytest.raises(OSError): rec.stop_and_flush()
    assert len(rec._frames) == 1
    monkeypatch.setattr(rec, '_atomic_npz', save)
    path = rec.stop_and_flush()
    assert path.is_file() and not rec._frames
    with np.load(path) as data:
        assert data['kp'][0, 0] == 8 and data['data_age_ms'][0, 0] == 3


def test_checkpoints_survive_before_final_export(tmp_path):
    rec = BlackboxRecorder(tmp_path, joint_names=('joint',))
    rec.start()
    record(rec, 0)
    rec._wake.set()
    deadline = time.monotonic() + 1
    while not rec._parts and time.monotonic() < deadline:
        time.sleep(.005)
    assert rec._parts and rec._parts[0].is_file()
    with np.load(rec._parts[0]) as data:
        assert data['t'].tolist() == [0]
    record(rec, 1)
    path = rec.stop_and_flush(flush_reason='estop: test')
    with np.load(path) as data:
        assert data['t'].tolist() == [0, 1] and data['estop'][-1] == 1


def test_slow_disk_does_not_block_watchdog_stop(cfg, monkeypatch):
    rt = DeployRuntime(cfg, enable_gamepad=False, install_process_hooks=False)
    rt.open()
    rt.fsm.request_damping()
    rt.blackbox.start()
    record(rt.blackbox)
    entered, release = threading.Event(), threading.Event()
    save = rt.blackbox._atomic_npz
    def slow(*args):
        entered.set()
        assert release.wait(2)
        save(*args)
    monkeypatch.setattr(rt.blackbox, '_atomic_npz', slow)
    try:
        t0 = time.monotonic()
        rt._handle_watchdog_damping('test')
        assert time.monotonic() - t0 < .05
        assert entered.wait(1)
        rt.watchdog.kick_control(time.monotonic() - 1)
        rt.watchdog.update_can(ok=True)
        kind, reason = rt.watchdog.check_once()
        assert kind == 'estop'
        t0 = time.monotonic()
        rt._handle_watchdog_estop(reason)
        assert time.monotonic() - t0 < .05 and rt.fsm.state.value == 'E_STOP'
    finally:
        release.set()
        rt.stop()


def test_logging_start_disk_stall_can_be_cancelled(cfg, monkeypatch):
    rec = BlackboxRecorder(cfg.recordings_dir, joint_names=('joint',))
    entered, release = threading.Event(), threading.Event()
    errors = []
    sync = __import__('os').fsync
    def slow(fd):
        entered.set()
        assert release.wait(2)
        sync(fd)
    monkeypatch.setattr('telemetry.blackbox.os.fsync', slow)
    def start():
        try: rec.start()
        except RuntimeError as exc: errors.append(str(exc))
    thread = threading.Thread(target=start)
    thread.start()
    try:
        assert entered.wait(1)
        t0 = time.monotonic()
        assert not rec.healthy
        rec.request_flush(flush_reason='estop: while starting')
        assert time.monotonic() - t0 < .05
    finally:
        release.set()
        thread.join(1)
    assert errors and not rec.is_recording


def test_duplicate_device_imu_clock_cannot_refresh_sample(monkeypatch):
    driver = HipnucSerialImuDriver()
    sample = dict(quaternion_wxyz=[1,0,0,0], angular_velocity_rad_s=[0,0,0],
                  acceleration_m_s2=[0,0,9.81], device_time_ms=100)
    calls = []
    class Port:
        def read(self, *args, **kwargs):
            if calls:
                calls.append(driver.get_latest().timestamp_s)
                driver._stop_ev.set()
            else:
                calls.append(0)
            return b'fake'
        def close(self): pass
    driver._serial = Port()
    monkeypatch.setattr('digital_twin.core.imu_driver._load_official_hipnuc_decoder', lambda: None)
    monkeypatch.setattr('digital_twin.core.imu_driver._FallbackHi91Decoder.feed', lambda *args: [sample])
    driver._run_loop()
    latest = driver.get_latest()
    assert latest.packet_count == 1 and latest.timestamp_s == calls[-1]
    assert '设备时钟未更新' in latest.error


def test_real_transport_rechecks_firmware_before_enable(cfg, monkeypatch):
    tr = RealHardwareTransport(cfg)
    j = cfg.dm_joints[0]
    tr._motors[j.name] = Motor(DM_Motor_Type[j.actuator], j.tx_id, j.rx_id)
    monkeypatch.setattr(tr, 'read_motor_registers', lambda _: dict(TIMEOUT=20, sw_ver=1, SN=1))
    with pytest.raises(RuntimeError, match='实测记录'):
        tr.prepare_enable([j.name])
    with pytest.raises(RuntimeError, match='复核'):
        tr.enable_motors([j.name])
    assert not tr._enabled_motors


def test_unmounted_servo_retains_readonly_raw_telemetry(cfg):
    tr = RealHardwareTransport(cfg)
    class Bus:
        def query(self, sid, reg, length):
            if reg == 0x38:
                return 0, (1290 if sid == cfg.by_name['head_yaw'].servo_id else 2048).to_bytes(2, 'big')
            if sid == cfg.servo_joints[-1].servo_id and reg == 0x28:
                tr._servo_stop.set()
            return 0, bytes([0 if reg == 0x28 else 30])
    tr._servo_port = Bus()
    tr._servo_worker()
    assert tr._servo_states['head_yaw'].q == 0 and tr._servo_states['head_yaw'].calibrated
    tail = tr._servo_states['tail_pitch']
    assert tail.online and tail.raw_ticks == 2048 and tail.q == tail.dq == 0


def test_passive_real_servo_commands_are_never_sent(cfg):
    tr = RealHardwareTransport(cfg)
    tr._servo_port = SimpleNamespace(send=lambda *_: pytest.fail("unexpected serial write"))
    with pytest.raises(RuntimeError, match="无力矩"):
        tr.send_servo_targets({"head_yaw": 0.1}, mode="full")
    with pytest.raises(RuntimeError, match="禁止使能"):
        tr.set_servo_torque(None, True)
    with pytest.raises(RuntimeError, match="无力矩"):
        tr.send_mit_batch({}, servo_targets={"head_yaw": 0.1}, servo_mode="full")


def test_shadow_excludes_latched_fallback_and_handles_quaternion_sign(cfg):
    from runtime.shadow_report import summarize_shadow

    q = np.tile(cfg.default_biped_policy, (100, 1))
    targets = q.copy()
    targets[0, cfg.by_name["right_arm_pitch"].policy_idx] += .287
    quat = np.tile([1., 0., 0., 0.], (len(q), 1))
    quat[1::2] *= -1
    args = dict(posture="biped", q=q, targets=targets, quat=quat, expected=[0., 0., -1.],
                reasons=["tracking"], imu_online=100, dm_online=100, duration=1.98, filename="test.npz")
    report = summarize_shadow(cfg, protected=np.arange(len(q)) > 0, **args)
    assert report["safety_trips"] == 1 and report["protected_frames"] == 99
    assert report["valid_frames"] == 1 and report["max_jitter_deg"] is None
    assert report["startup_deg"] is None and report["imu_align_err_deg"] == 0
    assert report["measured_step_deg"] == 0 and report["verdict"] == "FAIL"
    report = summarize_shadow(cfg, protected=np.ones(len(q), dtype=bool), **args)
    assert report["max_abs_delta_deg"] is None and report["mean_abs_delta_deg"] is None
    report = summarize_shadow(cfg, protected=np.zeros(len(q), dtype=bool), **args)
    assert report["startup_deg"] > 16 and report["max_jitter_deg"] == 0
    assert report["mean_abs_delta_deg"] == round(math.degrees(.287) / (100 * len(cfg.dm_joints)), 2)
    assert report["verdict"] == "WARN"


def test_sim_crawl_uses_unmounted_tail_and_rejects_estop_sampling(cfg):
    rt = DeployRuntime(cfg, target="sim", servo_mode="full", enable_gamepad=False, install_process_hooks=False)
    try:
        rt.open()
        rt.reset_simulation("crawl_clamped")
        result = rt.run_shadow_inference_eval(posture="crawl", duration_s=.24)
        assert result["valid_frames"] == 12 and result["safety_trips"] == 0
        assert result["imu_align_err_deg"] < 2
        with np.load(cfg.recordings_dir / result["file"], allow_pickle=False) as trace:
            assert not trace["protected"].any()
            assert trace["tau_policy"].shape == trace["q_policy"].shape
        rt.emergency_stop("test")
        with pytest.raises(RuntimeError, match="只读"):
            rt.run_shadow_inference_eval()
    finally:
        rt.stop()
