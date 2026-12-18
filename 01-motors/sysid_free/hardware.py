"""Explicit, single-motor access to dual USB2CANFD_D (libdmcan) or classic serial USB2CAN.

Importing this module never opens a device. No register writes, zero changes or
mode switches. Every CAN frame / serial byte chunk and each decoded state are recorded.
"""
from __future__ import annotations

import json
import struct
import sys
import time

import numpy as np

from experiment import (REPO, caps_for, command_guard, decode_mit, encode_mit,
                        guard_state, is_valid_err, status_info, verify_safety, write_json)

_MOTORS_DIR = str(REPO / '01-motors')
if _MOTORS_DIR not in sys.path:
    sys.path.insert(0, _MOTORS_DIR)

from dmcan_fd import DMCanFDAdapter, DMCanFDController, is_dmcan_uri, parse_dmcan_uri  # noqa: E402


def decode_ver(val):
    """Decode 4-byte ASCII version registers like sw_ver=808595511 ('7020')."""
    try:
        iv = int(val)
        if iv == 0:
            return '0'
        raw = struct.pack('<I', iv & 0xFFFFFFFF)
        if all(32 <= b <= 126 for b in raw):
            txt = raw.decode('ascii').strip()
            if txt:
                return txt
        return str(iv)
    except Exception:
        return str(val)


def _open_dmcan_adapter(port, bus_cfg):
    selector, channel = parse_dmcan_uri(port)
    serial_no = ''
    dev_idx = None
    if selector and selector.lower() != 'auto':
        if selector.isdigit():
            dev_idx = int(selector)
        else:
            serial_no = selector
    canfd = bool(bus_cfg.get('canfd', False))
    adapter = DMCanFDAdapter(
        channels=[channel],
        serial=serial_no,
        device_index=dev_idx,
        canfd=canfd,
        brs=bool(bus_cfg.get('brs', False)) and canfd,
        nominal_bitrate=int(bus_cfg.get('can_bitrate', 1_000_000)),
        data_bitrate=int(bus_cfg.get('data_bitrate', 5_000_000)),
        enable_termination=bool(bus_cfg.get('enable_termination', True)),
        low_latency=bool(bus_cfg.get('low_latency', True)),
    )
    adapter.open()
    return adapter, channel


def connect(spec, port, raw_file, context):
    dm_ctrl_dir = str(REPO / '01-motors/dm_control_python_v1')
    if dm_ctrl_dir not in sys.path:
        sys.path.insert(0, dm_ctrl_dir)
    from DM_CAN import DM_Motor_Type, Motor, MotorControl

    class RecordedMotor(Motor):
        def recv_data(self, q, dq, tau, err=0, t_mos=0., t_rotor=0.):
            super().recv_data(q, dq, tau, err, t_mos, t_rotor)
            context['rx'].append((self.last_rx_time-context['epoch'], q, dq, tau, err,
                                  t_mos, t_rotor, context['phase']))
            if context.get('guard'):
                context['guard'](self)

    if is_dmcan_uri(port):
        adapter, channel = _open_dmcan_adapter(port, spec.get('bus_config', {}))
        try:
            def on_tx(ch, can_id, data, t0, t1):
                context['last_write'] = (t0 - context['epoch'], t1 - context['epoch'])
                raw_file.write(json.dumps(dict(
                    direction='tx', t=t0 - context['epoch'], write_end=t1 - context['epoch'],
                    phase=context['phase'], channel=ch, can_id=f'0x{can_id:03X}',
                    raw_hex=bytes(data).hex(),
                )) + '\n')

            def on_rx(fr):
                raw_file.write(json.dumps(dict(
                    direction='rx', t=fr.host_time_s - context['epoch'],
                    hw_timestamp_us=fr.hw_timestamp_us, phase=context['phase'],
                    channel=fr.channel, can_id=f'0x{fr.can_id:03X}',
                    raw_hex=fr.data.hex(),
                )) + '\n')

            ctrl = DMCanFDController(adapter, on_tx=on_tx, on_rx=on_rx)
            motor = RecordedMotor(getattr(DM_Motor_Type, spec['actuator']), spec['tx_id'], spec['rx_id'])
            lim = spec['mit_limits']
            ctrl.change_limit_param(motor.MotorType, *[lim[k] for k in ('p_max', 'v_max', 't_max')])
            ctrl.addMotor(motor, channel=channel)
            return ctrl, motor
        except BaseException:
            adapter.close()
            raise

    import serial

    class LoggedSerial:
        def __init__(self, ser):
            self.ser = ser
        def __getattr__(self, key):
            return getattr(self.ser, key)
        def write(self, data):
            start = time.monotonic()
            n = self.ser.write(data)
            end = time.monotonic()
            context['last_write'] = (start-context['epoch'], end-context['epoch'])
            raw_file.write(json.dumps(dict(direction='tx', t=start-context['epoch'],
                           write_end=end-context['epoch'], phase=context['phase'], raw_hex=bytes(data).hex()))+'\n')
            if n != len(data):
                raise OSError('串口发送不完整')
            return n
        def read_all(self):
            data = self.ser.read_all()
            if data:
                raw_file.write(json.dumps(dict(direction='rx', t=time.monotonic()-context['epoch'],
                               phase=context['phase'], raw_hex=data.hex()))+'\n')
            return data

    baud = int(spec.get('bus_config', {}).get('baudrate', 921600))
    ser = serial.Serial(port, baud, timeout=0, write_timeout=.05, exclusive=True)
    try:
        ctrl = MotorControl(LoggedSerial(ser))
        motor = RecordedMotor(getattr(DM_Motor_Type, spec['actuator']), spec['tx_id'], spec['rx_id'])
        lim = spec['mit_limits']
        ctrl.change_limit_param(motor.MotorType, *[lim[k] for k in ('p_max', 'v_max', 't_max')])
        ctrl.addMotor(motor)
        return ctrl, motor
    except BaseException:
        ser.close()
        raise


def special(ctrl, motor, cmd):
    """Send 0xFC/0xFD/0xFB special command without blocking sleep."""
    if isinstance(ctrl, DMCanFDController):
        ctrl.send_special(motor, cmd, wait_s=0.0)
        return
    frame = ctrl.send_data_frame.copy()
    frame[13:15] = [motor.SlaveID & 255, motor.SlaveID >> 8]
    frame[21:29] = [255]*7 + [cmd]
    ctrl.serial_.write(frame.tobytes())


def read_baseline(ctrl, motor, spec, *, require_disabled=True):
    from DM_CAN import DM_variable
    result = {}
    for key in ('CTRL_MODE', 'ESC_ID', 'MST_ID', 'PMAX', 'VMAX', 'TMAX', 'TIMEOUT', 'Inertia', 'Damp', 'sw_ver', 'hw_ver', 'SN'):
        v = ctrl.read_motor_param(motor, int(getattr(DM_variable, key)))
        if v is None:
            raise RuntimeError(f"串口已打开，电机 0x{spec['tx_id']:02X} 未回复 {key} 查询。"
                               '请核对串口和编号，再检查台架供电状态、CAN 接线及波特率。')
        if not np.isfinite(v):
            raise RuntimeError(f'寄存器 {key} 读数无效')
        result[key] = v
    if result['ESC_ID'] != spec['tx_id'] or result['MST_ID'] != spec['rx_id']:
        raise RuntimeError('设备回读的发送或反馈编号与配置不一致，请核对 CAN ID 和 Master ID')
    refresh_state(ctrl, motor, require_disabled=require_disabled)
    if result['CTRL_MODE'] != 1:
        raise RuntimeError('电机须预先设置 MIT；脚本只读取寄存器')
    for reg, key in (('PMAX', 'p_max'), ('VMAX', 'v_max'), ('TMAX', 't_max')):
        if not np.isclose(result[reg], spec['mit_limits'][key], rtol=1e-5, atol=1e-5):
            raise RuntimeError(f'{reg} 与 SSOT 不符: {result[reg]}')
    return result


def state_message(motor):
    """Protocol-aware status text accounting for firmware ID high-nibble overlap."""
    return status_info(motor.getError(), motor.SlaveID)['message']


def refresh_state(ctrl, motor, *, require_disabled=True):
    for _ in range(10):
        n = motor.rx_count
        ctrl.refresh_motor_status(motor, recv_now=False)
        end = time.monotonic()+.025
        while time.monotonic() < end:
            ctrl.recv()
            if motor.rx_count > n:
                break
            time.sleep(.0002)
        if motor.rx_count > n:
            break
    if motor.rx_count == n or motor.getAgeMs() > 50:
        raise RuntimeError('缺少新鲜状态反馈')
    if require_disabled:
        info = status_info(motor.getError(), motor.SlaveID)
        if not info['ok']:
            raise RuntimeError(info['message'] + ' 运动已锁定。')


def _build_snapshot(spec, motor, baseline, *, disables_sent=0, clears_sent=0):
    info = status_info(motor.getError(), motor.SlaveID)
    return dict(
        joint=spec['name'], model=spec['model'], registers=baseline,
        fw_text=decode_ver(baseline.get('sw_ver', 0)),
        hw_text=decode_ver(baseline.get('hw_ver', 0)),
        status=info,
        state_message=info['message'],
        q=motor.getPosition(), dq=motor.getVelocity(), tau=motor.getTorque(),
        err=motor.getError(), mos_C=motor.getTempMos(), rotor_C=motor.getTempRotor(),
        enables_sent=0, register_writes_sent=0,
        disables_sent=disables_sent, clears_sent=clears_sent,
    )


def inspect(spec, port, out, *, monitor=None, monitor_s=30.0):
    out.mkdir(parents=True, exist_ok=False)
    context = dict(epoch=time.monotonic(), phase='inspect', rx=[])
    with (out/'serial.jsonl').open('x') as raw:
        ctrl, motor = connect(spec, port, raw, context)
        try:
            # A diagnostic snapshot can show any status. Monitoring is read-only
            # and allowed whenever the motor has no hardware fault.
            baseline = read_baseline(ctrl, motor, spec, require_disabled=False)
            result = _build_snapshot(spec, motor, baseline)
            write_json(out/'inspection.json', result)
            if monitor and not result['status']['fault']:
                start = time.monotonic()
                while time.monotonic()-start < monitor_s:
                    if not monitor(time.monotonic()-start, motor):
                        break
                    time.sleep(.048)
                    refresh_state(ctrl, motor, require_disabled=False)
            return result
        finally:
            ctrl.close()


def send_disable(spec, port, out):
    """Explicit operator action: send 0xFD disable 3 times and read fresh snapshot."""
    out.mkdir(parents=True, exist_ok=False)
    context = dict(epoch=time.monotonic(), phase='disable', rx=[])
    with (out/'serial.jsonl').open('x') as raw:
        ctrl, motor = connect(spec, port, raw, context)
        try:
            for _ in range(3):
                n = motor.rx_count
                special(ctrl, motor, 0xFD)
                end = time.monotonic()+.04
                while time.monotonic() < end:
                    ctrl.recv()
                    if motor.rx_count > n:
                        break
                    time.sleep(.0005)
            context['phase'] = 'inspect'
            baseline = read_baseline(ctrl, motor, spec, require_disabled=False)
            result = _build_snapshot(spec, motor, baseline, disables_sent=3)
            write_json(out/'inspection.json', result)
            return result
        finally:
            ctrl.close()


def clear_fault(spec, port, out):
    """Explicit operator action: clear fault (0xFB) then disable (0xFD), then inspect."""
    out.mkdir(parents=True, exist_ok=False)
    context = dict(epoch=time.monotonic(), phase='clear_fault', rx=[])
    with (out/'serial.jsonl').open('x') as raw:
        ctrl, motor = connect(spec, port, raw, context)
        try:
            special(ctrl, motor, 0xFB)
            time.sleep(.04)
            ctrl.recv()
            special(ctrl, motor, 0xFD)
            time.sleep(.04)
            ctrl.recv()
            context['phase'] = 'inspect'
            baseline = read_baseline(ctrl, motor, spec, require_disabled=False)
            result = _build_snapshot(spec, motor, baseline, disables_sent=1, clears_sent=1)
            write_json(out/'inspection.json', result)
            return result
        finally:
            ctrl.close()


def scan_bus(port, specs):
    """Read-only bus scan (0xCC refresh only): report which motors reply online."""
    if not specs:
        return []
    dm_ctrl_dir = str(REPO / '01-motors/dm_control_python_v1')
    if dm_ctrl_dir not in sys.path:
        sys.path.insert(0, dm_ctrl_dir)
    from DM_CAN import DM_Motor_Type, Motor, MotorControl

    if is_dmcan_uri(port):
        adapter, channel = _open_dmcan_adapter(port, specs[0].get('bus_config', {}))
        try:
            ctrl = DMCanFDController(adapter)
            motors = []
            for s in specs:
                m = Motor(getattr(DM_Motor_Type, s['actuator']), s['tx_id'], s['rx_id'])
                lim = s['mit_limits']
                ctrl.change_limit_param(m.MotorType, lim['p_max'], lim['v_max'], lim['t_max'])
                ctrl.addMotor(m, channel=channel)
                motors.append((s, m))
            for _ in range(2):
                pending = [m for _, m in motors if m.rx_count == 0]
                if not pending:
                    break
                ctrl.refresh_batch(pending)
                end = time.monotonic() + .025
                while time.monotonic() < end:
                    ctrl.recv()
                    if all(m.rx_count > 0 for _, m in motors):
                        break
                    time.sleep(.0005)
            results = []
            for s, m in motors:
                online = m.rx_count > 0
                info = status_info(m.getError(), s['tx_id']) if online else None
                results.append(dict(
                    name=s['name'], tx=f"{s['tx_id']:02X}", rx=f"{s['rx_id']:02X}",
                    actuator=s['actuator'], online=online,
                    q=m.getPosition() if online else None,
                    mos_C=m.getTempMos() if online else None,
                    rotor_C=m.getTempRotor() if online else None,
                    status=info,
                ))
            return results
        finally:
            adapter.close()

    import serial
    baud = int(specs[0].get('bus_config', {}).get('baudrate', 921600))
    ser = serial.Serial(port, baud, timeout=0, write_timeout=.05, exclusive=True)
    results = []
    try:
        ctrl = MotorControl(ser)
        motors = []
        for s in specs:
            m = Motor(getattr(DM_Motor_Type, s['actuator']), s['tx_id'], s['rx_id'])
            lim = s['mit_limits']
            ctrl.change_limit_param(m.MotorType, lim['p_max'], lim['v_max'], lim['t_max'])
            ctrl.addMotor(m)
            motors.append((s, m))
        # Send two quick read-only 0xCC refresh probes per motor
        for _ in range(2):
            for _, m in motors:
                if m.rx_count == 0:
                    ctrl.refresh_motor_status(m, recv_now=False)
                    time.sleep(.003)
            end = time.monotonic()+.025
            while time.monotonic() < end:
                ctrl.recv()
                time.sleep(.001)
            if all(m.rx_count > 0 for _, m in motors):
                break
        for s, m in motors:
            online = m.rx_count > 0
            info = status_info(m.getError(), s['tx_id']) if online else None
            results.append(dict(
                name=s['name'], tx=f"{s['tx_id']:02X}", rx=f"{s['rx_id']:02X}",
                actuator=s['actuator'], online=online,
                q=m.getPosition() if online else None,
                mos_C=m.getTempMos() if online else None,
                rotor_C=m.getTempRotor() if online else None,
                status=info,
            ))
        return results
    finally:
        ser.close()


def collect(spec, trial, safety_path, port, out, metadata, *, confirmation=None,
            expected_registers=None, check_stop=None, publish=None):
    safety = verify_safety(safety_path, spec, trial)
    token = f"RUN {spec['tx_id']:02X} {trial['group']} {trial['kind']}"
    if confirmation is None:
        confirmation = input(f'单电机实验将使能并运动。确认台架安全后输入 {token}: ')
    if confirmation.strip() != token:
        raise ValueError('现场确认未通过，串口尚未打开')
    out.mkdir(parents=True, exist_ok=False)
    context = dict(epoch=time.monotonic(), phase='preflight', rx=[])
    caps = caps_for(spec, trial['kind'])
    ctrl = motor = None
    tx = []
    q0 = 0.
    stop_attempted = False
    stop_ack = False
    missing = ['live_bus_voltage_V', 'live_independent_phase_current_A',
               'adapter_tx_timestamp', 'rx_sequence_number']
    if not is_dmcan_uri(port):
        missing.append('can_rx_timestamp')
    meta = dict(metadata, source='hardware', status='aborted', safety=safety,
                limits=caps, spec=spec, stop_disable_confirmed=False,
                missing_channels=missing)
    failure = None
    # Persist a pending record even if the process is killed during hardware access.
    write_json(out/'metadata.json', meta)
    with (out/'serial.jsonl').open('x') as raw:
        try:
            if check_stop:
                check_stop()
            ctrl, motor = connect(spec, port, raw, context)
            meta['registers'] = read_baseline(ctrl, motor, spec)
            if expected_registers is not None:
                for k, v in expected_registers.items():
                    if meta['registers'].get(k) != v:
                        raise RuntimeError(f'设备或寄存器 {k} 已变化，请重新读取设备信息')
            if not safety.get('developer_mode') and meta['registers']['TIMEOUT'] != safety['watchdog_register']:
                raise RuntimeError('TIMEOUT 回读与安全记录中的寄存器值不符')
            q0 = motor.getPosition()
            temperatures = (motor.getTempMos(), motor.getTempRotor())
            if abs(motor.getVelocity()) > .1:
                raise RuntimeError('开始前电机须静止')
            def guard(m):
                enabled = context['phase'] != 'preflight'
                guard_state(m.getPosition(), m.getVelocity(), m.getTorque(), m.getError(),
                            m.getTempMos(), m.getTempRotor(), q0, temperatures, caps, enabled,
                            tx_id=spec['tx_id'])
            context['guard'] = guard
            guard(motor)
            # Reject the entire quantized candidate before enabling. Absolute q is
            # deliberately left in the encoder frame; no zero-register write.
            for index, offset in enumerate(trial['q']):
                if check_stop and index % 64 == 0:
                    check_stop()
                cmd = decode_mit(encode_mit(q0+offset, trial['kp'], trial['kd'], spec), spec)
                if abs(cmd['q_des']-q0) > caps['command_rad']:
                    raise RuntimeError('量化后候选波形越过偏移边界，请缩小候选幅值')
            meta['q0_encoder_rad'] = q0
            meta['initial_temperatures_C'] = temperatures
            # Long sweeps can take many feedback periods to encode.
            refresh_state(ctrl, motor)
            if abs(motor.getVelocity()) > .1 or abs(motor.getPosition()-q0) > .002:
                raise RuntimeError('预检期间电机发生移动，请重新检查')
            if check_stop:
                check_stop()
            context['guard'] = None
            context['phase'] = 'enable'
            stop_attempted = True  # An enable write may fail after bytes reached the adapter.
            n_enable = motor.rx_count
            special(ctrl, motor, 0xFC)
            deadline = time.monotonic()+max(0.15, 5/trial['rate'])
            while time.monotonic() < deadline:
                if check_stop:
                    check_stop()
                ctrl.recv()
                if motor.rx_count > n_enable:
                    if motor.getError() >= 0x8:
                        raise RuntimeError(f'使能反馈错误: 0x{motor.getError():X}')
                    if is_valid_err(motor.getError(), spec['tx_id'], True):
                        break
                time.sleep(.0002)
            if motor.rx_count == n_enable or not is_valid_err(motor.getError(), spec['tx_id'], True):
                raise RuntimeError('未及时收到使能确认')
            context['guard'] = guard
            guard(motor)
            phase_start = time.monotonic()
            context['phase'] = 'ramp'
            start = None
            next_tick = phase_start
            last_print = phase_start
            last_sample = phase_start
            max_age_ms = max(25.0, 10000.0/trial['rate'])
            max_jitter_s = max(0.025, 10.0/trial['rate'])
            while True:
                if check_stop:
                    check_stop()
                now = time.monotonic()
                if now < next_tick:
                    ctrl.recv()
                    time.sleep(min(next_tick-now, .0002))
                    continue
                ctrl.recv()
                if motor.getAgeMs() > max_age_ms:
                    raise RuntimeError(f'反馈超过 {max_age_ms:.0f} ms 未刷新，已保护停机')
                if now-next_tick > max_jitter_s:
                    raise RuntimeError(f'主机调度卡顿超过 {max_jitter_s*1000:.0f} ms，已保护停机')
                if start is None and now-phase_start >= .5:
                    start = now
                    context['phase'] = 'trial'
                if start is None:
                    alpha = np.clip((now-phase_start)/.5, .15, 1.)
                    q, kp = q0, trial['kp']*alpha
                else:
                    t = now-start
                    if t > trial['t'][-1]:
                        break
                    # Evaluate the planned smooth waveform at actual elapsed time.
                    q, kp = q0+np.interp(t, trial['t'], trial['q']), trial['kp']
                payload = encode_mit(q, kp, trial['kd'], spec)
                cmd = decode_mit(payload, spec)
                command_guard(cmd, motor.getPosition(), motor.getVelocity(), q0, caps)
                before = time.monotonic()-context['epoch']
                if check_stop:
                    check_stop()
                ctrl.controlMIT(motor, kp, trial['kd'], q, 0., 0., recv_now=False)
                if start is not None:
                    sent, after = context['last_write']
                    tx.append((sent, after, cmd['q_des'], cmd['v_des'], cmd['kp'], cmd['kd'],
                               cmd['tau_ff'], before, q, kp, trial['kd']))
                next_tick = now+1/trial['rate']  # Never burst to catch up missed deadlines.
                if publish and now-last_sample >= .01:
                    publish((now-start if start is not None else now-phase_start-.5,
                             cmd['q_des']-q0, motor.getPosition()-q0, motor.getVelocity(),
                             motor.getTorque(), motor.getTempMos(), motor.getTempRotor()))
                    last_sample = now
                if not publish and now-last_print >= .5:
                    print(f"{context['phase']:5s} q-q0={motor.getPosition()-q0:+.5f} rad "
                          f"dq={motor.getVelocity():+.3f} tau={motor.getTorque():+.3f} "
                          f"T={motor.getTempMos():.0f}/{motor.getTempRotor():.0f} C")
                    last_print = now
            # Drain the last response without sending another command.
            end = time.monotonic()+max(0.015, 5/trial['rate'])
            while time.monotonic() < end:
                ctrl.recv()
                time.sleep(.0002)
            meta['status'] = 'completed'
        except (Exception, KeyboardInterrupt) as exc:
            failure = f'{type(exc).__name__}: {exc}'
            meta['failure'] = failure
            meta['abort_time_s'] = time.monotonic()-context['epoch']
        finally:
            context['guard'] = None
            context['phase'] = 'stop'
            meta['stop_time_s'] = time.monotonic()-context['epoch']
            if ctrl is not None:
                if stop_attempted:
                    # Disable first; continue retries even after an I/O failure.
                    for _ in range(3):
                        try:
                            n = motor.rx_count
                            special(ctrl, motor, 0xFD)
                            end = time.monotonic()+.04
                            while time.monotonic() < end:
                                ctrl.recv()
                                if motor.rx_count > n and is_valid_err(motor.getError(), spec['tx_id'], False):
                                    stop_ack = True
                                    break
                                time.sleep(.0002)
                        except Exception as exc:
                            meta.setdefault('stop_errors', []).append(str(exc))
                try:
                    ctrl.close()
                except Exception as exc:
                    meta.setdefault('stop_errors', []).append(str(exc))
            meta['enable_attempted'] = stop_attempted
            meta['stop_disable_confirmed'] = stop_ack
            if stop_attempted and not stop_ack:
                meta['status'] = 'aborted'
                failure = meta['failure'] = (failure or '')+'; 未收到失能确认，请现场急停/断电'
            rx = [r for r in context['rx'] if r[-1] == 'trial']
            a = np.asarray(tx, dtype=float).reshape(-1, 11)
            b = np.asarray([r[:7] for r in rx], dtype=float).reshape(-1, 7)
            # TX and RX share the session's single monotonic origin.
            data = dict(t_tx=a[:, 0], t_tx_end=a[:, 1], q_des=a[:, 2]-q0,
                        v_des=a[:, 3], kp=a[0, 4] if len(a) else 0.,
                        kd=a[0, 5] if len(a) else 0., tau_ff=a[:, 6],
                        t_enqueue=a[:, 7], q_requested=a[:, 8]-q0,
                        kp_requested=a[:, 9], kd_requested=a[:, 10],
                        t_rx=b[:, 0], q=b[:, 1]-q0, dq=b[:, 2], tau=b[:, 3],
                        err=b[:, 4], mos_C=b[:, 5], rotor_C=b[:, 6])
            np.savez_compressed(out/'trial.npz', name=spec['actuator'], group=trial['group'],
                                split=trial['split'], accepted=False, source='hardware', **data)
            # Every state, including ramp, enable and stop, is retained separately.
            with (out/'states.jsonl').open('x') as f:
                for r in context['rx']:
                    f.write(json.dumps(dict(zip(('t', 'q', 'dq', 'tau', 'err', 'mos_C', 'rotor_C', 'phase'), r)))+'\n')
            write_json(out/'metadata.json', meta)
    if failure:
        print('实验中止:', failure)
    return data, meta
