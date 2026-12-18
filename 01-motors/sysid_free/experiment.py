"""Shared offline experiment design, exact MIT decoding and quality gates."""
from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1]
sys.path.insert(0, str(ROOT / 'Damiao_SysID_kit'))
from plan import cfg, generate, profile, topology, nominal  # noqa: E402


def motor_spec(key):
    """CLI motor identifiers are hexadecimal CAN TX IDs; also accept joint names."""
    matches = [j for j in topology['joints'] if j['actuator'] in cfg['motors']
               and (j['name'] == key or f"{j['tx_id']:x}" == key.lower().removeprefix('0x'))]
    if len(matches) != 1:
        raise ValueError(f'未知电机 {key!r}，请使用 topology 中的 TX ID（如 12）或关节名')
    j = matches[0]
    return dict(j, **nominal[j['actuator']], bus_config=topology['buses'][j['bus']])


def design(spec, group, kind, rate, *, kp=None, kd=None, amp=None):
    if not np.isfinite(rate) or not 100 <= rate <= 1000:
        raise ValueError('采样率范围为 100–1000 Hz')
    name = spec['actuator']
    p = profile(name)
    if group not in p['gains'] or kind not in {'probe', 'step', 'check', 'validation', *p['bands']}:
        raise ValueError('未知档位或波形')
    if group == 'S' and kind != 'probe':
        raise ValueError('S 档仅用于 probe')
    if kind == 'validation' and group != 'V':
        raise ValueError('validation 波形使用 V 档')
    if group == 'V' and kind not in {'probe', 'validation', *p['bands']}:
        raise ValueError('V 档使用 validation 或扫频波形')
    if kind == 'check' and group != 'B':
        raise ValueError('check 幅值留出使用 B 档')
    if kind in p['bands'] and rate < 20 * p['bands'][kind][1]:
        raise ValueError('发送率低于扫频上限的 20 倍，请降低频带')
    t, q = generate(name, kind, rate)
    base_amp = float(max(abs(q)))
    if amp is not None:
        amp = float(amp)
        caps = caps_for(spec, kind)
        if not np.isfinite(amp) or not 0.01 <= amp <= caps['command_rad']:
            raise ValueError(f"摆幅须在 [0.01, {caps['command_rad']}] rad 之间")
        if base_amp > 0:
            q = q * (amp / base_amp)
    # Nearest rounding can move an endpoint outwards by half a position count.
    # Explicitly reserve one position count for both signs before collection;
    # retain the applied scale in the plan/metadata rather than clipping live.
    qstep = 2*spec['mit_limits']['p_max']/65535
    scale = 1-qstep/max(abs(q))
    q = q*scale
    use_kp = float(p['gains'][group][0] if kp is None else kp)
    use_kd = float(p['gains'][group][1] if kd is None else kd)
    if not (0.1 <= use_kp <= 100.0):
        raise ValueError('Kp 须在 [0.1, 100] 之间')
    if not (0.01 <= use_kd <= 5.0):
        raise ValueError('Kd 须在 [0.01, 5.0] 之间')
    split = 'gate' if kind == 'probe' else ('test' if group == 'V' or kind == 'check' else 'fit')
    return dict(t=t, q=q, kp=use_kp, kd=use_kd,
                group=group, kind=kind, split=split, rate=rate,
                quantization_headroom_rad=qstep, amplitude_scale=scale)


def decode_mit(payload, spec):
    b = bytes(payload)
    lim = spec['mit_limits']
    counts = [(b[0] << 8) | b[1], (b[2] << 4) | (b[3] >> 4),
              ((b[3] & 15) << 8) | b[4], (b[5] << 4) | (b[6] >> 4),
              ((b[6] & 15) << 8) | b[7]]
    ranges = [(-lim['p_max'], lim['p_max'], 16), (-lim['v_max'], lim['v_max'], 12),
              (*lim['kp_range'], 12), (*lim['kd_range'], 12), (-lim['t_max'], lim['t_max'], 12)]
    return dict(zip(('q_des', 'v_des', 'kp', 'kd', 'tau_ff'),
                    [n / ((1 << bits) - 1) * (hi - lo) + lo
                     for n, (lo, hi, bits) in zip(counts, ranges)]))


def encode_mit(q, kp, kd, spec):
    """Same nearest rounding as the repository driver; reject before clamping."""
    lim = spec['mit_limits']
    def code(x, lo, hi, bits):
        if not np.isfinite(x) or not lo <= x <= hi:
            raise ValueError(f'MIT 指令超出量程: {x} / [{lo}, {hi}]')
        return int(round((x - lo) / (hi - lo) * ((1 << bits) - 1)))
    p = code(q, -lim['p_max'], lim['p_max'], 16)
    v = code(0., -lim['v_max'], lim['v_max'], 12)
    k = code(kp, *lim['kp_range'], 12)
    d = code(kd, *lim['kd_range'], 12)
    u = code(0., -lim['t_max'], lim['t_max'], 12)
    return bytes([p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (k >> 8), k & 255,
                  d >> 4, ((d & 15) << 4) | (u >> 8), u & 255])


def caps_for(spec, kind):
    c = cfg['review_caps']
    p = cfg['motors'][spec['actuator']]['profile']
    return dict(c[p]['probe' if kind == 'probe' else 'expanded'],
                temperature_C=c['reject_temperature_C'], rise_C=c['reject_temperature_rise_C'])


FAULT_CODES = {
    0x8: '超压', 0x9: '欠压', 0xA: '过流', 0xB: 'MOS过温',
    0xC: '线圈过温', 0xD: '通信丢失', 0xE: '过载',
}


def status_info(err, tx_id=0):
    """Decode Damiao status nibble accounting for firmware ID high-nibble OR overlap.

    Damiao firmware encodes feedback D[0] = (state << 4) | SlaveID without masking
    SlaveID to 4 bits. For Pikachu TX IDs (0x11..0x52), id_hi = (tx_id >> 4) is 1..5:
      - disabled (0): err is 0 or id_hi
      - enabled  (1): err is 1 or (1 | id_hi)
      - fault (>=8):  err >= 0x8 (bit 3 is never set by Pikachu TX IDs)
    """
    err = int(err) & 0xF
    id_hi = (int(tx_id) >> 4) & 0xF
    if err >= 0x8:
        name = FAULT_CODES.get(err) or FAULT_CODES.get(err & ~id_hi) or '硬件故障'
        return dict(ok=False, fault=True, overlap=False, state='fault',
                    label=f'故障 0x{err:X} ({name})',
                    message=f'检测到硬件故障 0x{err:X}（{name}）。请先排查供电/接线/温度，确认安全后可点击「清除故障」。')
    if err == 0:
        return dict(ok=True, fault=False, overlap=False, state='disabled',
                    label='已失能', message='电机处于失能待机状态，无硬件故障。')
    if id_hi and err == id_hi:
        ambiguous = bool(id_hi & 1)
        return dict(
            ok=True, fault=False, overlap=True,
            state='idle_overlap' if ambiguous else 'disabled',
            label='正常待机' if ambiguous else '已失能',
            message=(
                f'通信正常、无硬件故障（TX=0x{tx_id:02X} 高四位 0x{id_hi:X} 与状态位重叠，属达妙固件特性；'
                '可轻转输出轴或点「实时监测」确认处于自由失能状态）。'
            ) if ambiguous else f'电机处于失能待机状态（TX=0x{tx_id:02X} 高位叠加 0x{id_hi:X}，无故障）。',
        )
    if err in (1, 1 | id_hi):
        return dict(ok=False, fault=False, overlap=bool(id_hi and err != 1), state='enabled',
                    label='已使能', message='电机当前处于使能状态，可点击「发送失能 (0xFD)」切回待机。')
    return dict(ok=False, fault=False, overlap=False, state='unknown',
                label=f'状态 0x{err:X}', message=f'收到非常规状态码 0x{err:X}，建议点击「发送失能 (0xFD)」或核对驱动器。')


def is_valid_err(err, tx_id=0, enabled=False):
    err = int(err) & 0xF
    id_hi = (int(tx_id) >> 4) & 0xF
    if err >= 0x8:
        return False
    if enabled:
        return err in (1, 1 | id_hi)
    return err in (0, id_hi)


def verify_safety(path, spec, trial):
    if path is None:
        raise ValueError('实机运行须提供现场填写的 --safety YAML')
    s = yaml.safe_load(Path(path).read_text())
    if not isinstance(s, dict):
        raise ValueError('安全配置应为 YAML 对象')
    if s.get('developer_mode') is True:
        if s.get('joint') != spec['name'] or s.get('model') != spec['model']:
            raise ValueError('安全配置的关节/完整型号与 SSOT 不符')
        return s
    allow_zero_timeout = s.get('allow_zero_timeout') is True
    skip_probe_gate = s.get('skip_probe_gate') is True
    required_bools = ['fixed_unloaded', 'independent_stop_verified', 'safety_limits_verified']
    if not allow_zero_timeout:
        required_bools.extend(['watchdog_disconnect_tested',
                               'independent_phase_current_protection',
                               'independent_bus_voltage_protection'])
    for k in required_bools:
        if s.get(k) is not True:
            raise ValueError(f'请现场确认安全项: {k}')
    if s.get('joint') != spec['name'] or s.get('model') != spec['model']:
        raise ValueError('安全配置的关节/完整型号与 SSOT 不符')
    required_strs = ['operator'] if allow_zero_timeout else [
        'operator', 'serial_number', 'firmware', 'hardware_revision', 'watchdog_test_record']
    for k in required_strs:
        if not isinstance(s.get(k), str) or not s[k].strip():
            raise ValueError(f'请填写现场记录: {k}')
    def number(k, lo, hi):
        v = s.get(k)
        if isinstance(v, bool) or not isinstance(v, (float, int)) or not np.isfinite(v) or not lo <= v <= hi:
            raise ValueError(f'{k} 应位于 [{lo}, {hi}]')
        return v
    number('bus_voltage_V', 20.0 if allow_zero_timeout else 23.01, 28.0 if allow_zero_timeout else 25.99)
    number('ambient_C', -10, 45)
    caps = caps_for(spec, trial['kind'])
    number('phase_current_limit_A', 0.01, max(caps['phase_A'], 10.0) if allow_zero_timeout else caps['phase_A'])
    if allow_zero_timeout:
        number('watchdog_register', 0, 2000)
        if int(s['watchdog_register']) != s['watchdog_register']:
            raise ValueError('watchdog_register 必须为整数')
    else:
        number('watchdog_stop_ms', 1, 100)
        number('watchdog_register', 1, 2000)
        if int(s['watchdog_register']) != s['watchdog_register']:
            raise ValueError('watchdog_register 必须为整数')
    # The original design calls for per-gain probe review before expanding.
    if not skip_probe_gate:
        if trial['group'] != 'S' and not s.get('reviewed_initial_probe_run'):
            raise ValueError('请先复核 S 档，并填写 reviewed_initial_probe_run')
        if trial['kind'] != 'probe':
            if s.get('reviewed_probe_group') != trial['group'] or not s.get('reviewed_probe_run'):
                raise ValueError('请先复核本档 probe，并填写 reviewed_probe_group / reviewed_probe_run')
    return s


def guard_state(q, dq, tau, err, mos, rotor, q0, temperatures, caps, enabled, tx_id=0):
    if not np.isfinite([q, dq, tau, mos, rotor]).all():
        raise RuntimeError('反馈含非有限值')
    if not is_valid_err(err, tx_id, enabled):
        info = status_info(err, tx_id)
        raise RuntimeError(f"电机状态异常: {info['label']} (0x{int(err):X})")
    if abs(q - q0) >= caps['excursion_rad'] or abs(dq) >= caps['speed_rad_s']:
        raise RuntimeError('实测位置/速度越界')
    if abs(tau) >= caps['torque_Nm']:
        raise RuntimeError('回读力矩越界')
    if max(mos, rotor) >= caps['temperature_C'] or max(mos-temperatures[0], rotor-temperatures[1]) >= caps['rise_C']:
        raise RuntimeError('温度或温升越界')


def command_guard(cmd, q, dq, q0, caps):
    if abs(cmd['q_des']-q0) > caps['command_rad']:
        raise RuntimeError('量化后的目标偏移越界；请重新设计，脚本不会裁剪波形')
    tau = cmd['kp']*(cmd['q_des']-q) + cmd['kd']*(cmd['v_des']-dq) + cmd['tau_ff']
    if abs(tau) >= caps['torque_Nm']:
        raise RuntimeError(f'估计指令力矩越界: {tau:.5f} Nm')


def timing(t):
    d = np.diff(t)
    if len(d) == 0 or not np.isfinite(d).all() or np.any(d <= 0):
        return dict(hz=0., p50_ms=None, p95_ms=None, p99_ms=None, max_ms=None)
    return dict(hz=float(1/np.mean(d)), **dict(zip(('p50_ms', 'p95_ms', 'p99_ms', 'max_ms'),
                map(float, [*np.percentile(d*1000, [50, 95, 99]), max(d)*1000]))))


def quality(data, meta):
    reasons = []
    warnings = []
    tx, rx = data['t_tx'], data['t_rx']
    for label, t in (('TX', tx), ('RX', rx)):
        if len(t) < 100 or not np.isfinite(t).all() or not np.all(np.diff(t) > 0):
            reasons.append(f'{label} 样本不足或时间非严格递增')
    for k in ('q_des', 'q', 'dq', 'v_des', 'tau_ff', 'kp', 'kd'):
        if not np.isfinite(data[k]).all():
            reasons.append(f'{k} 含无效值')
    if len(tx) != len(data['q_des']) or len(rx) != len(data['q']) or len(rx) != len(data['dq']):
        reasons.append('输入输出数组长度不匹配')
    ts, rs = timing(tx), timing(rx)
    count_ratio = len(rx)/max(1, len(tx))
    if meta.get('status') != 'completed':
        reasons.append('本次运行未完整结束')
        if meta.get('failure'):
            reasons.append(meta['failure'])
    if meta.get('source') == 'hardware' and meta.get('stop_disable_confirmed') is not True:
        reasons.append('未收到失能确认')
    if not len(tx) or not len(rx):
        reasons.append('缺少收发数据')
    else:
        edge_tol = max(0.015, 5/meta['rate'])
        if tx[-1]-tx[0] < meta['duration_s']-edge_tol:
            reasons.append('发送时长不足')
        if rx[0]-tx[0] > edge_tol or tx[-1]-rx[-1] > edge_tol:
            reasons.append('反馈未覆盖首尾')
        if not 0.95 <= count_ratio <= 1.05:
            reasons.append('RX/TX 帧数比超出 95%–105%；核对额外反馈/收包缺失')
        p99_lim = 3000/meta['rate']
        hard_max_lim = max(15.0, 5000/meta['rate'])
        for label, stats in (('TX', ts), ('RX', rs)):
            if stats['p99_ms'] is not None and stats['p99_ms'] > p99_lim:
                reasons.append(f'{label} P99 间隔 ({stats["p99_ms"]:.2f} ms) 超过 3 个采样周期')
            elif stats['max_ms'] is not None and stats['max_ms'] > hard_max_lim:
                reasons.append(f'{label} 最大间隔 ({stats["max_ms"]:.2f} ms) 超过 {hard_max_lim:.1f} ms，存在严重卡顿')
            elif stats['max_ms'] is not None and stats['max_ms'] > p99_lim:
                warnings.append(f'{label} 存在偶发单帧抖动 ({stats["max_ms"]:.2f} ms，P99={stats["p99_ms"]:.2f} ms)，整体有效')
        band = profile(meta['motor'])['bands'].get(meta['kind'])
        if band and rs['hz'] < 20*band[1]:
            reasons.append('有效反馈率不足最高激励频率的 20 倍')
        if np.any(np.abs(data['q'][:max(2, int(rs['hz']*.2))]) > .015) or np.max(np.abs(data['dq'][:max(2, int(rs['hz']*.2))])) > .20:
            reasons.append('开始静止段运动过大')
    def peak(a):
        a = np.asarray(a)
        a = a[np.isfinite(a)]
        return float(np.max(abs(a))) if a.size else None
    q_peak = peak(data['q'])
    if q_peak is not None and q_peak < 0.005:
        warnings.append('电机几乎未转动（峰值偏移 < 0.3°），请增大 Kp 或摆幅')
    reviewable = not reasons
    if meta['split'] == 'gate':
        reasons.append('probe 仅用于流程和安全检查，排除拟合')
    return dict(reviewable=reviewable, eligible=not reasons, reasons=reasons, warnings=warnings,
                tx=ts, rx=rs, rx_tx_count_ratio=count_ratio,
                q_peak_rad=q_peak, dq_peak_rad_s=peak(data['dq']),
                # Receiver frames carry no sequence counter: this is a host-side count ratio.
                timestamp_basis='host_write_start / host_frame_parse; adapter/CAN timestamps unavailable')


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
