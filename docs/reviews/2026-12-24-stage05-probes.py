"""Offline review probes: never open hardware, enable motors, or verify file digests."""
from pathlib import Path
import sys, time, threading, tempfile, json
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / '05-real-deploy'))
from runtime.config import load_deploy_config
from runtime.hardware_io import LocalSimTransport, RealHardwareTransport
from runtime.control_loop import DeployRuntime
from fsm.safety_arbiter import SafetyArbiter
from fsm.watchdog import MultiChannelWatchdog
from preflight.check_hw_readonly import run_l1_health_scan
from preflight.check_align_interactive import JointAlignmentWizard
from dmcan_fd.dmcan_bus import DMCanFDAdapter, DMCanFDController, RxCanFrame
from DM_CAN import Motor, DM_Motor_Type
from digital_twin.core.imu_driver import BaseImuSource
from policy_core.gamepad import LinuxGamepad
from telemetry.blackbox import BlackboxRecorder

cfg = load_deploy_config()
results = {}

# 1: A receive frame that reached the host 500 ms ago.
j = cfg.dm_joints[0]
old = RxCanFrame(j.channel, j.rx_id, bytes([0x10, 0x80, 0, 0x80, 0, 0, 30, 30]), 100, time.monotonic() - 0.5)
ctrl = DMCanFDController(SimpleNamespace(drain_rx=lambda: [old]))
m = Motor(DM_Motor_Type[j.actuator], j.tx_id, j.rx_id)
ctrl.addMotor(m, j.channel)
ctrl.recv()
results['old_can_frame'] = dict(actual_age_ms=round((time.monotonic()-old.host_time_s)*1000, 2), reported_age_ms=round(m.getAgeMs(), 3))
assert m.getAgeMs() < cfg.safety.can_timeout_ms

# 2: Hold precisely the same TX lock used by the normal SDK path.
class FakeLib:
    def dmcan_device_send_can(self, *args):
        return True

def fake_adapter():
    a = DMCanFDAdapter.__new__(DMCanFDAdapter)
    a._opened = True
    a._lib, a._dev = FakeLib(), object()
    a.canfd = a.brs = False
    a._tx_lock = threading.Lock()
    a._rx_queue = deque()
    a.tx_count = a.tx_errors = 0
    return a

low, high = fake_adapter(), fake_adapter()
tr = RealHardwareTransport(cfg)  # constructor only; no open()
for group, adapter in [('can_lower', low), ('can_upper', high)]:
    c = DMCanFDController(adapter)
    tr._controllers[group] = c
    for spec in [x for x in cfg.dm_joints if x.bus == group]:
        mm = Motor(DM_Motor_Type[spec.actuator], spec.tx_id, spec.rx_id)
        c.addMotor(mm, spec.channel)
        tr._motors[spec.name] = mm
        tr._joint_ctrl[spec.name] = c
servo_off = threading.Event()
tr._force_servos_off = servo_off.set
low._tx_lock.acquire()
thread = threading.Thread(target=tr.emergency_disable_all, daemon=True)
t0 = time.monotonic()
thread.start()
thread.join(0.1)
results['blocked_estop'] = dict(still_blocked=thread.is_alive(), elapsed_ms=round((time.monotonic()-t0)*1000, 1), upper_bus_frames=high.tx_count, servo_off_requested=servo_off.is_set())
assert thread.is_alive() and high.tx_count == 0 and not servo_off.is_set()
low._tx_lock.release()
thread.join(1)
assert not thread.is_alive()

# 3: Invalid IMU quaternion reaches the production transform.
imu = BaseImuSource(zero_yaw_on_connect=False)
results['imu_invalid_inputs'] = []
for raw in ([0.,0.,0.,0.], [float('nan'),0.,0.,0.], [2.,0.,0.,0.]):
    q, _, _, _ = imu._transform_sample(raw, [0,0,0], [0,0,9.81])
    results['imu_invalid_inputs'].append(dict(raw=str(raw), transformed=q.tolist(), norm=float(np.linalg.norm(q))))
    assert np.allclose(q, [1,0,0,0])

# Use only MuJoCo snapshots for remaining probes.
sim = LocalSimTransport(cfg)
sim.open()
snap = sim.read_snapshot()

# 4: Firmware TIMEOUT has no upper bound.
read_regs = sim.read_motor_registers
sim.read_motor_registers = lambda name: dict(read_regs(name), TIMEOUT=4294967295)
scan = run_l1_health_scan(cfg, sim)
results['timeout_unbounded'] = dict(dm_ok=scan['dm_ok'], all_registers_accepted=all(r['reg_ok'] for r in scan['dm_motors']), timeout_reg=scan['dm_motors'][0]['timeout_reg'])
assert scan['dm_ok']

# 5: Joint actual position exceeds hardware soft limit while target remains in range.
arb = SafetyArbiter(cfg)
head = cfg.by_name['head_roll']
ms = snap.dm_motors[head.name]
ms.q = head.soft_limit_rad[1] + np.deg2rad(5)
snap.q_policy[head.policy_idx] = ms.q
ok, reason, safe, _ = arb.filter_commands({head.name: (head.kp_nom,head.kd_nom,head.soft_limit_rad[1],0,0)}, {}, snapshot=snap)
results['measured_soft_limit'] = dict(allowed=ok, reason=reason, actual_deg=round(np.rad2deg(ms.q),2), soft_high_deg=round(np.rad2deg(head.soft_limit_rad[1]),2), target_deg=round(np.rad2deg(safe[head.name][2]),2))
assert ok

# 6: Receiver device stays present but delivers no new input events.
gp = LinuxGamepad()
gp._fd = 123
gp._buttons = [False] * 12
gp._buttons[7] = True
gp._axes = [0.,-1.,0.]
gp._next_battery = float('inf')
wd = MultiChannelWatchdog(cfg.safety, on_emergency_disable=lambda _: None, on_soft_trip=lambda _: None, is_armed_fn=lambda: True, is_policy_active_fn=lambda: True, install_process_hooks=False)
with patch('policy_core.gamepad.os.read', side_effect=BlockingIOError):
    for i in range(101):
        now = 100. + i * 0.02
        state = gp.poll()
        wd.kick_control(now); wd.kick_policy(now); wd.update_can(ok=True, now=now)
        wd.update_gamepad(connected=state.connected, now=now)
    trip, reason = wd.check_once(now=102.)
results['silent_receiver'] = dict(no_input_seconds=2, connected=state.connected, rb_held=state.buttons[7], forward_axis=state.axes[1], watchdog_trip=trip)
assert trip is None and state.buttons[7]
gp._fd = None

# 7: Good static IMU packets with identical quantized orientation falsely trip freeze.
wd2 = MultiChannelWatchdog(cfg.safety, on_emergency_disable=lambda _: None, on_soft_trip=lambda _: None, is_armed_fn=lambda: True, is_policy_active_fn=lambda: True, install_process_hooks=False)
for i in range(12):
    now = 200. + i * 0.02
    wd2.kick_control(now); wd2.kick_policy(now); wd2.update_can(ok=True, now=now)
    wd2.update_imu(connected=True, quat_wxyz=(1.,0.,0.,0.), now=now)
trip, reason = wd2.check_once(now=200.22)
results['fresh_static_imu'] = dict(new_samples=12, trip=trip, reason=reason)
assert trip == 'damping'

# 8: Recording start accepts an unusable destination; write failure discards captured frames.
with tempfile.TemporaryDirectory(prefix='pikachu-review-') as directory:
    path = Path(directory)/'not-a-directory'
    path.write_text('occupied')
    rec = BlackboxRecorder(path, joint_names=tuple(j.mjcf_name for j in cfg.policy_joints))
    rec.start(target='sim')
    rec.record_frame(t_s=0, fsm_state='RL_POLICY', active_policy='biped', q_policy=snap.q_policy, dq_policy=snap.dq_policy, tau_policy=snap.tau_policy, q_target_policy=snap.q_policy, imu_quat_wxyz=snap.imu.quat_wxyz, imu_gyro_b=snap.imu.gyro_rad_s, imu_acc_b=snap.imu.acc_m_s2, cmd_vel=np.zeros(3))
    recorded = rec.is_recording
    try:
        rec.stop_and_flush()
    except OSError as exc:
        results['failed_recording'] = dict(start_accepted=recorded, error=type(exc).__name__, remaining_frames=rec.status_dict()['num_frames'], retry_result=str(rec.stop_and_flush()))
    assert rec.status_dict()['num_frames'] == 0

# 9: Slow file IO is synchronous in the watchdog's soft-trip callback.
rt = DeployRuntime(cfg, enable_gamepad=False, install_process_hooks=False)
entered, release = threading.Event(), threading.Event()
def blocked_flush(**kwargs):
    entered.set(); release.wait(1)
rt.blackbox = SimpleNamespace(is_recording=True, stop_and_flush=blocked_flush)
worker = threading.Thread(target=lambda: rt._handle_watchdog_damping('offline probe'), daemon=True)
worker.start(); assert entered.wait(1)
worker.join(0.1)
results['watchdog_flush'] = dict(callback_blocked_over_ms=100, blocked=worker.is_alive())
release.set(); worker.join(1)
assert not worker.is_alive()

# 10: An enable handshake may already have enabled one motor while FSM is IDLE.
class SlowEnable(LocalSimTransport):
    is_real_hardware = True  # Exercise real gates using only simulated feedback.
    def __init__(self, config):
        super().__init__(config)
        self.enabling = threading.Event()
        self.release = threading.Event()
    def enable_motors(self, names=None):
        self.enabling.set()
        self.release.wait(1)
        return [self.cfg.dm_joints[0].name]

bus = SlowEnable(cfg)
enabling_rt = DeployRuntime(cfg, target='real', transport=bus, authorize_real=lambda action: None,
                            enable_gamepad=False, install_process_hooks=False)
enabling_rt.open()
enabling_rt._started = True
enabling_rt.operator_heartbeat()
errors = []
def enable():
    try:
        enabling_rt.enter_damping()
    except Exception as exc:
        errors.append(str(exc))
enabler = threading.Thread(target=enable, daemon=True)
enabler.start()
assert bus.enabling.wait(1)
wd = enabling_rt.watchdog
wd.kick_control(100); wd.kick_policy(100); wd.update_can(ok=True, now=100)
trip, reason = wd.check_once(now=101)
results['enable_handshake_stall'] = dict(state=enabling_rt.fsm.state.value,
    armed=enabling_rt.fsm.state.is_armed, stale_ms=1000, watchdog_trip=trip)
assert trip is None
enabling_rt._stop_evt.set()
bus.release.set()
enabler.join(1)
enabling_rt.stop()

# 11: Current servo anchor is loaded but unused by the Stage 05 conversion.
j = cfg.by_name['head_yaw']
cal = cfg.dspower_cal[j.name]
reported = j.direction * (cal['anchor_ticks'] - 2048) / j.counts_per_turn * 360
results['servo_anchor'] = dict(joint=j.name, anchor_ticks=cal['anchor_ticks'],
    configured_offset_deg=cal['offset_deg'], stage05_reported_deg=round(reported, 3))

# 12: The L2 tolerance accepts measured travel narrower than commanded travel.
wizard = JointAlignmentWizard(cfg)
j = cfg.by_name['head_roll']
snap.q_policy[j.policy_idx] = j.soft_limit_rad[0] + np.deg2rad(2.5)
wizard.capture_stop(j.name, 'low', snap)
snap.q_policy[j.policy_idx] = j.soft_limit_rad[1] - np.deg2rad(2.5)
row = wizard.capture_stop(j.name, 'high', snap)
results['short_measured_travel'] = dict(joint=j.name,
    meas_low=row['record']['meas_low_deg'], meas_high=row['record']['meas_high_deg'],
    allowed_limits=row['soft_limit_deg'], limits_passed=row['record']['limits_passed'])
assert row['record']['limits_passed']

sim.close()
print(json.dumps(results, ensure_ascii=False, indent=2))


