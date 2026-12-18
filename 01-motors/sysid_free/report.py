"""Headless scientific figures plus a self-contained interactive HTML report."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from experiment import profile


def write_report(out, records, result, frequency):
    """Embed raw samples once per channel. Reports work locally without a server."""
    assets = Path(__file__).with_name('web')
    template = (assets/'report.html').read_text()
    payload = dict(records=records, result=result, frequency=frequency)
    data = json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
    content = template.replace('__CSS__', (assets/'report.css').read_text())
    content = content.replace('__JS__', (assets/'report.js').read_text())
    path = out/'report.html'
    path.write_text(content.replace('__DATA__', data.replace('<', r'\u003c')))
    return path


def plots(out, records, result=None, frequency=()):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    bundle = []
    for i, (data, meta, metrics, predictions) in enumerate(records):
        tx, rx = data['t_tx'], data['t_rx']
        origin = tx[0] if len(tx) else 0.
        tx, rx = tx-origin, rx-origin
        source = meta['source'].upper()
        title = f"{source} | {meta['motor']} | {meta['group']} / {meta['kind']} | {meta['split']}"
        record = {k:meta[k] for k in ('motor', 'group', 'kind', 'source', 'split')}
        record.update(quality=metrics, channels={})
        bundle.append(record)
        if not len(tx) or not len(rx) or not all(np.isfinite(data[k]).all()
                for k in ('t_tx', 't_rx', 'q_des', 'q', 'dq')):
            continue
        qref = data['q_des'][np.maximum(0, np.searchsorted(tx, rx, side='right')-1)]
        fig, ax = plt.subplots(3, 2, figsize=(14, 10), layout='constrained')
        fig.suptitle(title, fontsize=15)
        ax[0, 0].step(tx, data['q_des'], where='post', color='.5', label='sent target')
        ax[0, 0].plot(rx, data['q'], label='observed', lw=1.4)
        ax[0, 1].plot(rx, data['dq'], label='observed')
        for name, (q, v) in predictions.items():
            ax[0, 0].plot(rx, q, label=name, alpha=.8, lw=1)
            ax[0, 1].plot(rx, v, label=name, alpha=.8, lw=1)
        ax[1, 0].plot(rx, data['q']-qref, label='observed - target')
        if 'fitted' in predictions:
            ax[1, 0].plot(rx, predictions['fitted'][0]-data['q'], label='model - observed')
        for t, label in ((tx, 'TX'), (rx, 'RX')):
            ax[1, 1].plot(t[1:], np.diff(t)*1000, label=label, alpha=.8)
        if 'tau' in data:
            ax[2, 0].plot(rx, data['tau'], label='feedback torque (Nm)')
        if 'mos_C' in data:
            ax[2, 1].plot(rx, data['mos_C'], label='MOS (C)')
            ax[2, 1].plot(rx, data['rotor_C'], label='rotor (C)')
        for a, label in zip(ax.flat, ('position (rad)', 'velocity (rad/s)', 'error (rad)',
                                     'host interval (ms)', 'torque (Nm)', 'temperature (C)')):
            a.set(xlabel='time from first TX (s)', ylabel=label)
            a.grid(alpha=.2)
            handles, _ = a.get_legend_handles_labels()
            if handles:
                a.legend(fontsize=8)
        filename = f'trial_{i+1:02d}.png'
        fig.savefig(out/filename, dpi=140)
        plt.close(fig)
        channels = dict(tx=tx, rx=rx, target=data['q_des'], observed=data['q'],
                        velocity=data['dq'], tracking=data['q']-qref,
                        tx_gap=np.diff(tx)*1000, rx_gap=np.diff(rx)*1000)
        for name, (q, v) in predictions.items():
            channels[name] = q
            channels[name+'_v'] = v
        if 'fitted' in predictions:
            channels['residual'] = predictions['fitted'][0]-data['q']
        for key in ('tau', 'mos_C', 'rotor_C'):
            if key in data:
                channels[key] = data[key]
        record['channels'] = {k:v.tolist() for k,v in channels.items() if np.isfinite(v).all()}
    if result:
        s = result['solutions']
        fig, ax = plt.subplots(figsize=(9, 4), layout='constrained')
        ax.plot([v['delay_ms'] for v in s], [v['score'] for v in s], 'o-')
        ax.set(xlabel='effective input-output delay (ms)', ylabel='training score',
               title='Delay profile (holdout excluded)')
        ax.grid(alpha=.2)
        fig.savefig(out/'delay_profile.png', dpi=150)
        plt.close(fig)
    rows = []
    if result:
        for r in result['trials']:
            for model in ('raw', 'N2', 'Jonly', 'fitted'):
                rows.append(dict(file=r['file'], group=r['group'], split=r['split'], model=model, **r[model]))
        with (out/'validation.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            w.writeheader()
            w.writerows(rows)
    return write_report(out, bundle, result, frequency)


def frequency_response(data, meta, predictions, spec):
    """Known-phase local chirp regression; reject fades and short/noisy windows."""
    band = profile(meta['motor'])['bands'].get(meta['kind'])
    if not band or 'fitted' not in predictions:
        return []
    lo, hi, _, duration = band
    k = np.log(hi/lo)/duration
    rx = data['t_rx']-data['t_tx'][0]-1.  # pre-padding from the design
    phase = 2*np.pi*lo*np.expm1(k*np.clip(rx, 0, duration))/k
    rows = []
    qstep = 2*spec['mit_limits']['p_max']/65535
    txlocal = data['t_tx']-data['t_tx'][0]-1.
    for f in np.geomspace(lo, hi, 18):
        center = np.log(f/lo)/k
        # A full four pi of known phase, independent of the changing frequency.
        pc = 2*np.pi*lo*np.expm1(k*center)/k
        mask = (abs(phase-pc) <= 2*np.pi) & (rx >= 1.) & (rx <= duration-1.)
        if mask.sum() < 20 or np.ptp(phase[mask]) < 3.9*np.pi:
            continue
        x = np.column_stack((np.sin(phase[mask]), np.cos(phase[mask]), np.ones(mask.sum())))
        u = data['q_des'][np.clip(np.searchsorted(txlocal, rx[mask], side='right')-1, 0, len(txlocal)-1)]
        def phasor(y):
            a = np.linalg.lstsq(x, y, rcond=None)[0]
            return a[0]+1j*a[1]
        u0, observed, fitted = phasor(u), phasor(data['q'][mask]), phasor(predictions['fitted'][0][mask])
        if abs(u0) < 1e-10 or 2*abs(observed) < 10*qstep or abs(fitted) < 1e-10:
            continue
        h, hs = observed/u0, fitted/u0
        rows.append(dict(frequency_Hz=float(f), observed_gain_dB=float(20*np.log10(abs(h))),
                         model_gain_dB=float(20*np.log10(abs(hs))),
                         observed_phase_deg=float(np.angle(h, deg=True)),
                         model_phase_deg=float(np.angle(hs, deg=True)),
                         gain_error_dB=float(20*np.log10(abs(hs/h))),
                         phase_error_deg=float(np.angle(hs/h, deg=True))))
    return rows
