"""Single-page developer workbench. The HTTP layer never controls timing or sends CAN frames."""
from __future__ import annotations

import multiprocessing as mp
import os
import queue
import secrets
import signal
import threading
import time
from datetime import datetime
from zoneinfo import ZoneInfo

import numpy as np
from serial.tools import list_ports

import hardware
from dmcan_fd import enumerate_dmcan_channels
from experiment import (ROOT, caps_for, cfg, design, motor_spec, quality, status_info,
                        topology, write_json)
from fit_progress import FitProgress
from plan import jobs, profile
from run import (accept_run, fit_dataset, load_run, metadata, review_run, simulate,
                 synthetic_runs, synthetic_truth)

API_REV = 2
BASE = ROOT / 'runs/web'
SEQUENCE = [('S', 'probe'), ('B', 'probe'), ('B', 'step'), ('P1', 'probe'),
            ('P1', 'step'), ('D1', 'probe'), ('D1', 'step'),
            ('V', 'probe'), ('V', 'validation')]
FAST_SEQUENCE = [('S', 'probe'), ('B', 'step'), ('P1', 'step'), ('V', 'validation')]
TARGET = cfg['common']['target_tx_hz']
FALLBACK = cfg['common']['fallback_tx_hz']
DEFAULT_RATE = FALLBACK
RATES = [FALLBACK, TARGET]
LEASE_TIMEOUT = 3.0
BENCH = ('left_hip_pitch', 'left_hip_roll', 'left_arm_yaw')
CTX = mp.get_context('spawn')


def catalog():
    result = []
    for j in topology['joints']:
        if j['actuator'] not in cfg['motors']:
            continue
        s = motor_spec(j['name'])
        result.append(dict(name=s['name'], model=s['model'], actuator=s['actuator'],
                           tx=f"{s['tx_id']:02X}", rx=f"{s['rx_id']:02X}",
                           bench=s['name'] in BENCH,
                           bus=j['bus'], channel=s['bus_config'].get('channel', 0),
                           baud=s['bus_config'].get('baudrate', 921600),
                           limits=s['mit_limits'], ratio=s['electrical']['gear_ratio']))
    return result


def experiment_matrix(actuator):
    """Same combinations, splits and repetition targets as plan.manifest()."""
    p = profile(actuator)
    repeats = cfg['plan']['repetitions']
    return [dict(group=g, kind=k, split=split, kp=p['gains'][g][0], kd=p['gains'][g][1],
                 repetitions=repeats.get(k, repeats['chirp']), band=p['bands'].get(k),
                 amplitude=p['bands'][k][2] if k in p['bands'] else p['amplitudes_rad'][k])
            for g, k, split in jobs(actuator)]


def prerequisites(group, kind, approved, actuator, *, fast_mode=True):
    """Informational prerequisite helper (does not block developer workbench)."""
    if fast_mode:
        if group == 'S' and kind == 'probe':
            return []
        return [('S', 'probe')] if ('S', 'probe') not in approved else []
    required = []
    if group != 'S':
        required.append(('S', 'probe'))
    if group not in ('S', 'B'):
        required.append(('B', 'step'))
    if group not in ('S', 'B', 'P1'):
        required.append(('P1', 'step'))
    if group in ('P2', 'D2'):
        required.append(('D1', 'step'))
    if kind != 'probe':
        required.append((group, 'probe'))
    bands = list(profile(actuator)['bands'])
    if kind in bands or kind == 'check':
        required.append((group, 'validation' if group == 'V' else 'step'))
    if kind in bands:
        required.extend((group, k) for k in bands[:bands.index(kind)])
    return [pair for pair in required if pair not in approved]


def ports():
    """List dual USB2CANFD_D channels (primary) and classic serial USB2CAN ports (fallback)."""
    result = list(enumerate_dmcan_channels())
    aliases = {}
    for sym in ('/dev/can_lower', '/dev/can_upper'):
        if os.path.islink(sym) or os.path.exists(sym):
            try:
                aliases[os.path.realpath(sym)] = os.path.basename(sym)
            except OSError:
                pass
    for p in sorted(list_ports.comports()):
        usb = f'{p.vid:04x}:{p.pid:04x}' if p.vid is not None and p.pid is not None else ''
        access = os.access(p.device, os.R_OK | os.W_OK)
        real_dev = os.path.realpath(p.device) if os.path.exists(p.device) else p.device
        result.append(dict(device=p.device, backend='dm_usb2can_serial',
                           adapter='USB2CAN', description=p.description, usb=usb,
                           usable=access and usb == '2e88:4603', access=access,
                           alias=aliases.get(real_dev, ''),
                           location=p.location, serial=p.serial_number))
    return result


def adapter(device):
    for p in ports():
        if p['device'] == device and p['usable']:
            return p
    raise ValueError('未找到可用 CAN 通道/串口，请刷新并选择有读写权限的 USB2CANFD 通道或 USB2CAN 串口')


def scan_bench_motors(device, all_motors=False):
    """Read-only 0xCC ping across bench motors on the selected port."""
    p = adapter(device)
    specs = [motor_spec(j['name']) for j in topology['joints']
             if j['actuator'] in cfg['motors'] and (all_motors or j['name'] in BENCH)]
    return dict(port=p, motors=hardware.scan_bus(p['device'], specs))


def point_data(data, count=720):
    """Display decimation only. Preserve independent TX/RX timestamps on disk."""
    tx, rx = data['t_tx'], data['t_rx']
    if not len(rx) or not len(tx):
        return []
    ix = np.linspace(0, len(rx) - 1, min(len(rx), count), dtype=int)
    cmd = np.searchsorted(tx, rx[ix], side='right').clip(1) - 1
    return np.column_stack([rx[ix] - tx[0], data['q_des'][cmd],
                            *(data[k][ix] for k in ('q', 'dq', 'tau', 'mos_C', 'rotor_C'))]).tolist()


def preview(spec, trial):
    ix = np.linspace(0, len(trial['t']) - 1, min(1200, len(trial['t'])), dtype=int)
    velocity = np.gradient(trial['q'], trial['t'])
    acceleration = np.gradient(velocity, trial['t'])
    return dict(peak_speed=float(max(abs(velocity))), peak_accel=float(max(abs(acceleration))),
                group=trial['group'], kind=trial['kind'], rate=trial['rate'],
                split=trial['split'], kp=trial['kp'], kd=trial['kd'],
                duration=float(trial['t'][-1]), peak=float(max(abs(trial['q']))),
                caps=caps_for(spec, trial['kind']),
                wave=np.column_stack([trial['t'][ix], trial['q'][ix]]).tolist())


def check_lease(stopped, heartbeat):
    if stopped.value:
        raise RuntimeError('操作员已请求停止，本条已中止。')
    if time.monotonic() - heartbeat.value > LEASE_TIMEOUT:
        raise RuntimeError('操作页面失联，本条已中止。')


def capture(spec, trial, folder, port, registers, token, stopped, heartbeat, samples):
    """Separate process: no rendering, HTTP, or blocking telemetry writes in the loop."""
    def cancel(*_):
        stopped.value = 1

    signal.signal(signal.SIGINT, cancel)
    signal.signal(signal.SIGTERM, cancel)

    def check():
        check_lease(stopped, heartbeat)

    def publish(point):
        try:
            samples.put_nowait(point)
        except queue.Full:
            pass

    deadline = time.monotonic() + LEASE_TIMEOUT
    while not heartbeat.value and not stopped.value and time.monotonic() < deadline:
        time.sleep(.01)
    if stopped.value or time.monotonic() - heartbeat.value > LEASE_TIMEOUT:
        folder.mkdir()
        write_json(folder / 'cancelled.json', dict(device_opened=False))
        return
    if adapter(port['device']) != port:
        raise ValueError('串口已变化')
    meta = dict(metadata(spec, trial, 'hardware'), run_id=folder.name,
                repetition=int(folder.name.split('_')[2][1:]), port=port)
    hardware.collect(spec, trial, folder.with_suffix('.json'), port['device'],
                     folder, meta, confirmation=token,
                     expected_registers=registers, check_stop=check, publish=publish)


class Bench:
    def __init__(self, allow_motion=True, base=BASE, strict_readonly=False):
        self.lock = threading.RLock()
        self.allow_motion = False if strict_readonly else allow_motion
        self.strict_readonly = strict_readonly
        self.base = base
        self.version = secrets.randbits(40)
        self.worker = None
        self.owner = None
        self.clear()

    def clear(self, motor_name='left_hip_roll', mode='synthetic', port_info=None):
        self.spec = motor_spec(motor_name)
        self.port = port_info if mode == 'hardware' else None
        self.folder = None
        self.original = None
        self.last = None
        self.fit_progress = None
        self.approved = {}
        self.points = []
        self.fast_mode = True
        self.auto_approve = False
        self.trial = design(self.spec, 'S', 'probe', DEFAULT_RATE)
        self.state = dict(
            api_rev=API_REV,
            mode=mode,
            motor=self.spec['name'],
            port=self.port,
            session='',
            busy='',
            error='',
            notice='',
            inspection=None,
            plan=preview(self.spec, self.trial),
            review=None,
            result=None,
            accepted=[],
            can_fit=False,
            demo=False,
            allow_motion=self.allow_motion,
            strict_readonly=self.strict_readonly,
            fast_mode=self.fast_mode,
            auto_approve=self.auto_approve,
            track=[list(p) for p in FAST_SEQUENCE],
            suggested=list(FAST_SEQUENCE[0]),
            phase='',
            progress=0,
        )
        self.version += 1

    def _ensure_session(self):
        if self.folder is not None:
            return
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d-%H%M%S')
        self.folder = self.base / f"{stamp}-{self.spec['tx_id']:02X}-{secrets.token_hex(3)}"
        self.folder.mkdir(parents=True, exist_ok=True)
        self.state['session'] = self.folder.name
        if not self.port:
            write_json(self.folder / 'synthetic_truth.json', synthetic_truth(self.spec))

    def _status_ok(self, insp):
        if not insp:
            return False
        st = insp.get('status')
        if isinstance(st, dict):
            return bool(st.get('ok'))
        return status_info(insp.get('err', 0), self.spec['tx_id'])['ok']

    def snapshot(self, owner=None):
        with self.lock:
            if owner and owner == self.owner and self.state['busy'] == 'capture':
                now = time.monotonic()
                if not self.heartbeat.value or now - self.heartbeat.value <= LEASE_TIMEOUT:
                    self.heartbeat.value = now
            state = dict(
                self.state,
                api_rev=API_REV,
                version=self.version,
                points=self.points.copy(),
                allow_motion=self.allow_motion,
                fast_mode=self.fast_mode,
                auto_approve=self.auto_approve,
                track=[list(p) for p in (FAST_SEQUENCE if self.fast_mode else SEQUENCE)],
            )
            if self.fit_progress and state['busy'] == 'fit':
                state.update(self.fit_progress.snapshot())
            return state

    def start(self, job, fn, *args):
        def work():
            try:
                fn(*args)
            except Exception as exc:
                with self.lock:
                    self.state['error'] = str(exc) or type(exc).__name__
            finally:
                with self.lock:
                    self.state['busy'] = ''
                    self.owner = None
                    self.version += 1
        self.state.update(busy=job, error='', notice='', progress=0, phase='')
        self.worker = threading.Thread(target=work, name=job)
        self.worker.start()

    def action(self, body):
        with self.lock:
            op = body['op']
            s = self.state
            if op == 'stop':
                if s['busy'] in ('capture', 'monitor'):
                    self.stopped.value = 1
                self.version += 1
                return
            if s['busy'] or body.get('version') != self.version:
                raise ValueError('任务进行中或页面已过期，请稍候重试')

            if op == 'reset':
                keep_hw = bool(body.get('keep_device') and self.port)
                self.clear(
                    motor_name=body.get('motor', self.spec['name']),
                    mode='hardware' if keep_hw else body.get('mode', 'synthetic'),
                    port_info=self.port if keep_hw else None,
                )
                return

            if op == 'select':
                mode = body.get('mode', s['mode'])
                if mode not in ('hardware', 'synthetic'):
                    raise ValueError('无效模式')
                motor_name = body.get('motor', self.spec['name'])
                spec = motor_spec(motor_name)
                port_info = adapter(body['port']) if mode == 'hardware' else None
                same_target = (
                    mode == s['mode']
                    and spec['name'] == self.spec['name']
                    and (port_info is None or (self.port and port_info['device'] == self.port['device']))
                )
                if not same_target or body.get('new_session'):
                    self.clear(motor_name=spec['name'], mode=mode, port_info=port_info)
                else:
                    self.port = port_info
                    self.state['port'] = port_info
                if mode == 'hardware' and body.get('inspect', True):
                    self._ensure_session()
                    self.points = []
                    self.start('inspect', self.inspect)

            elif op == 'set_track':
                self.fast_mode = body.get('mode', 'fast') == 'fast'
                s['fast_mode'] = self.fast_mode
                s['suggested'] = self.sequence()

            elif op == 'set_auto_approve':
                self.auto_approve = bool(body.get('enabled'))
                s['auto_approve'] = self.auto_approve

            elif op == 'plan':
                self.plan(body['group'], body['kind'], body.get('rate', self.trial['rate']),
                          kp=body.get('kp'), kd=body.get('kd'), amp=body.get('amp'))

            elif op == 'inspect':
                if not self.port:
                    raise ValueError('当前为离线模式')
                self._ensure_session()
                self.points = []
                self.start('inspect', self.inspect)

            elif op == 'monitor':
                if not self.port:
                    raise ValueError('当前为离线模式')
                self._ensure_session()
                self.points = []
                self.stopped = CTX.RawValue('b', 0)
                self.start('monitor', self.inspect, True)

            elif op == 'disable_motor':
                if not self.port:
                    raise ValueError('当前为离线模式')
                self._ensure_session()
                self.points = []
                self.start('inspect', self._do_disable)

            elif op == 'clear_fault':
                if not self.port:
                    raise ValueError('当前为离线模式')
                self._ensure_session()
                self.points = []
                self.start('inspect', self._do_clear_fault)

            elif op == 'run':
                self.prepare(body)

            elif op == 'approve':
                if not s['review']:
                    raise ValueError('当前没有待复核记录')
                self.approve()

            elif op == 'reject':
                s.update(review=None, error='', notice='已丢弃本条，可重新采集。', phase='')
                self.points = []

            elif op == 'demo_fit':
                motor_name = body.get('motor', self.spec['name'])
                self.clear(motor_name=motor_name, mode='synthetic')
                self._ensure_session()
                self.trial = design(self.spec, 'V', 'validation', DEFAULT_RATE)
                self.state.update(demo=True, plan=preview(self.spec, self.trial))
                self.begin_fit(body.get('backend', 'cuda'), demo=True)

            elif op == 'fit':
                if not s['can_fit']:
                    raise ValueError('至少需采纳 B 阶跃、P1 阶跃与 V 验证 3 条数据')
                self.begin_fit(body.get('backend', 'cuda'))

            else:
                raise ValueError(f'未知操作: {op}')
            self.version += 1

    def _finish_inspect(self, result, note=''):
        with self.lock:
            self.original = result['registers']
            self.state['inspection'] = result
            if note:
                self.state['notice'] = note

    def _do_disable(self):
        if adapter(self.port['device']) != self.port:
            raise ValueError('串口已变化，请重新选择')
        result = hardware.send_disable(self.spec, self.port['device'],
                                       self.folder / ('disable-' + secrets.token_hex(3)))
        self._finish_inspect(result, '已发送失能 (0xFD)')

    def _do_clear_fault(self):
        if adapter(self.port['device']) != self.port:
            raise ValueError('串口已变化，请重新选择')
        result = hardware.clear_fault(self.spec, self.port['device'],
                                      self.folder / ('clear-' + secrets.token_hex(3)))
        self._finish_inspect(result, '已清除故障 (0xFB) 并失能')

    def inspect(self, monitor=False):
        if adapter(self.port['device']) != self.port:
            raise ValueError('串口已变化，请重新选择')

        def observe(t, motor):
            if self.stopped.value:
                return False
            self.points.append([t, None, motor.getPosition(), motor.getVelocity(), motor.getTorque(),
                                motor.getTempMos(), motor.getTempRotor()])
            return True

        result = hardware.inspect(self.spec, self.port['device'],
                                  self.folder / ('inspect-' + secrets.token_hex(3)),
                                  monitor=observe if monitor else None)
        if monitor and self.points:
            _, _, q, dq, tau, mos, rotor = self.points[-1]
            result.update(q=q, dq=dq, tau=tau, mos_C=mos, rotor_C=rotor)
        self._finish_inspect(result)

    def sequence(self):
        track = FAST_SEQUENCE if self.fast_mode else SEQUENCE
        nxt = next((pair for pair in track if pair not in self.approved), None)
        return list(nxt) if nxt else None

    def plan(self, group, kind, rate=DEFAULT_RATE, *, kp=None, kd=None, amp=None):
        actuator = self.spec['actuator']
        if (group, kind) not in [(g, k) for g, k, _ in jobs(actuator)] or rate not in RATES:
            raise ValueError('此电机无该波形或采样率')
        trial = design(self.spec, group, kind, rate, kp=kp, kd=kd, amp=amp)
        self.trial = trial
        self.points = []
        self.state.update(
            plan=preview(self.spec, trial),
            review=None,
            error='',
            notice='',
            phase='',
            progress=0,
            suggested=self.sequence(),
        )

    def prepare(self, body):
        if 'group' in body and 'kind' in body:
            same_plan = (body['group'] == self.trial['group']
                         and body['kind'] == self.trial['kind']
                         and body.get('rate', self.trial['rate']) == self.trial['rate']
                         and body.get('kp') is None and body.get('kd') is None and body.get('amp') is None)
            if not same_plan:
                self.plan(body['group'], body['kind'], body.get('rate', self.trial['rate']),
                          kp=body.get('kp'), kd=body.get('kd'), amp=body.get('amp'))
        self._ensure_session()
        g, k = self.trial['group'], self.trial['kind']
        repetition = 1 + sum(1 for a, b, _ in self.state['accepted'] if (a, b) == (g, k))
        folder = self.folder / f"{g}_{k}_r{repetition:02d}_{secrets.token_hex(4)}"
        token = f"RUN {self.spec['tx_id']:02X} {g} {k}"
        if self.port:
            if not self.allow_motion:
                raise ValueError('当前为 --readonly 只读模式，无法运动')
            if adapter(self.port['device']) != self.port:
                raise ValueError('串口已变化，请重新选择')
            timeout_reg = int(self.original.get('TIMEOUT', 0)) if self.original else 0
            record = dict(
                developer_mode=True,
                joint=self.spec['name'],
                model=self.spec['model'],
                operator='developer',
                watchdog_register=timeout_reg,
            )
            write_json(folder.with_suffix('.json'), record)
        owner = body.get('owner') or 'dev'
        self.owner = owner
        self.stopped = CTX.RawValue('b', 0)
        self.heartbeat = CTX.RawValue('d', 0 if self.port else time.monotonic())
        self.points = []
        self.state['review'] = None
        auto_ok = bool(body.get('auto_approve', self.auto_approve))
        self.start('capture', self.collect, folder, token, auto_ok)

    def collect(self, folder, token, auto_ok=False):
        if self.port:
            samples = CTX.Queue(maxsize=128)
            proc = CTX.Process(target=capture, args=(self.spec, self.trial, folder,
                               self.port, None, token, self.stopped, self.heartbeat, samples))
            self.state['phase'] = '预检中'
            proc.start()
            while proc.is_alive():
                try:
                    point = samples.get(timeout=.05)
                except queue.Empty:
                    continue
                with self.lock:
                    self.state['phase'] = '建立刚度' if point[0] < 0 else '采集中'
                    self.points.append(point)
            proc.join()
            samples.close()
            if proc.exitcode:
                raise RuntimeError('采集进程异常退出')
            if (folder / 'cancelled.json').is_file():
                with self.lock:
                    self.state.update(error='已取消，未打开串口。', phase='')
                return
            data, meta = load_run(folder)
            if meta.get('registers'):
                self.original = meta['registers']
            if meta['status'] != 'completed' or not meta['stop_disable_confirmed'] or self.stopped.value:
                with self.lock:
                    self.points = []
                    detail = meta.get('failure', '采集中止')
                    prefix = (
                        '已确认失能。' if meta['stop_disable_confirmed']
                        else '未发送使能。' if not meta.get('enable_attempted', True)
                        else '失能未确认，请检查急停/断电！'
                    )
                    self.state.update(review=None, phase='', error=prefix + detail)
                return
        else:
            data = simulate(self.spec, self.trial, np.random.default_rng(20261217))
            self.state['phase'] = '模拟采集'
            start = time.monotonic()
            # Faster playback in offline simulation (4x speed) so testing is snappy
            for point in point_data(data, 600):
                check_lease(self.stopped, self.heartbeat)
                time.sleep(max(0, start + point[0] * 0.25 - time.monotonic()))
                self.points.append(point)
            folder.mkdir()
            meta = dict(metadata(self.spec, self.trial, 'synthetic'), run_id=folder.name,
                        repetition=int(folder.name.split('_')[2][1:]))
            np.savez_compressed(folder / 'trial.npz', name=meta['motor'], group=meta['group'],
                                split=meta['split'], accepted=False, source='synthetic', **data)
            write_json(folder / 'metadata.json', meta)

        self.state['phase'] = '生成图表'
        checks = review_run(folder)
        with self.lock:
            if self.stopped.value:
                self.state.update(error=('已确认失能。' if self.port else '') + '本条已取消。')
                return
            self.last = folder
            self.points = point_data(data, 1200)
            self.state.update(
                review=dict(checks, path=folder.name, disabled=meta.get('stop_disable_confirmed')),
                phase='完成',
            )
            if auto_ok and checks['reviewable']:
                self.approve(keep_points=True)

    def approve(self, *, keep_points=False):
        if not self.state['review'] or not self.state['review']['reviewable']:
            raise ValueError('该记录质检未通过，无法采纳')
        data, meta = load_run(self.last)
        if not quality(data, meta)['reviewable']:
            raise ValueError('记录质量检查失败')
        pair = (meta['group'], meta['kind'])
        if meta['split'] != 'gate':
            accept_run(self.last, self.folder / 'dataset', synthetic_reference=not self.port)
        write_json(self.last / 'review.json', dict(approved=True, operator='developer'))
        self.approved[pair] = self.last.name
        self.state['accepted'].append([*pair, self.last.name])
        self.state['can_fit'] = all(p in self.approved for p in
                                    [('B', 'step'), ('P1', 'step'), ('V', 'validation')])
        nxt = self.sequence()
        self.state['suggested'] = nxt
        note = f"已采纳 {pair[0]} / {pair[1]}"
        if self.state['can_fit']:
            note += ' · 已齐最小拟合集，可立即点击「GPU 联合拟合」'
        if nxt:
            prev_pts = self.points if keep_points else []
            self.plan(*nxt, self.trial['rate'])
            if keep_points:
                self.points = prev_pts
            self.state['notice'] = note
        else:
            self.state.update(review=None, phase='', notice=note)

    def begin_fit(self, backend, demo=False):
        if backend not in ('cuda', 'cpu'):
            raise ValueError('请选择 GPU 或 CPU')
        self.state.update(result=None, backend=backend)
        self.fit_progress = FitProgress(backend, cfg['fit']['effective_delay_ms_grid'], demo)
        self.start('fit', self.fit, backend, demo)

    def fit(self, backend, demo):
        out = self.folder / ('result-' + secrets.token_hex(3))

        def progress(delay, score):
            with self.lock:
                self.fit_progress.candidate(delay, score)

        def stage(*args):
            with self.lock:
                self.fit_progress.update(*args)

        if demo:
            for i, (folder, trial, data) in enumerate(synthetic_runs(self.spec, self.folder, DEFAULT_RATE)):
                accept_run(folder, self.folder / 'dataset', synthetic_reference=True)
                with self.lock:
                    self.state['accepted'].append([trial['group'], trial['kind'], folder.name])
                    self.points = point_data(data, 1200)
                    self.state.update(plan=preview(self.spec, trial))
                    stage('simulate', i + 1, 3)
            with self.lock:
                self.state.update(can_fit=True)
        result = fit_dataset(self.folder / 'dataset', out, progress, backend=backend, stage=stage)
        with self.lock:
            self.state.update(
                phase='拟合完成',
                progress=1,
                notice='拟合完成，可查看结果或打开交互报告',
                result=dict(
                    path=out.name,
                    device=result['device'],
                    timing=result['timing'],
                    candidates=len(result['solutions']),
                    J=result['effective_J_total'],
                    b=result['effective_b'],
                    delay=result['delay_ms'],
                    notes=result['review_notes'],
                    frequency=(out / 'frequency.csv').exists(),
                    validation=[r['fitted'] for r in result['trials'] if r['group'] == 'V'],
                ),
            )
