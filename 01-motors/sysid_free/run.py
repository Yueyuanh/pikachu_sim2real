#!/usr/bin/env python3
"""Single-motor unloaded identification workflow. Default actions are offline."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys
import time
from zoneinfo import ZoneInfo

import numpy as np

from experiment import (REPO, ROOT, caps_for, cfg, decode_mit, design, encode_mit,
                        motor_spec, quality, write_json)


def metadata(spec, trial, source):
    revision = subprocess.run(['git', 'describe', '--always', '--dirty'], cwd=REPO,
                              capture_output=True, text=True, check=False).stdout.strip()
    return dict(schema='pikachu-free-sysid-v1', source=source,
                created_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
                code_revision=revision, motor=spec['actuator'], joint=spec['name'],
                group=trial['group'], kind=trial['kind'], split=trial['split'],
                rate=trial['rate'], duration_s=float(trial['t'][-1]), status='completed',
                quantization_headroom_rad=trial['quantization_headroom_rad'],
                amplitude_scale=trial['amplitude_scale'])


def load_run(path):
    with np.load(path/'trial.npz', allow_pickle=False) as f:
        data = {k: f[k] for k in f.files}
    meta = json.loads((path/'metadata.json').read_text())
    return data, meta


def review_run(path, dataset=None, synthetic_reference=False):
    from report import plots
    data, meta = load_run(path)
    checks = quality(data, meta)
    write_json(path/'quality.json', checks)
    plots(path, [(data, meta, checks, {})])
    if dataset is not None:
        accept_run(path, dataset, synthetic_reference)
    print(json.dumps(checks, ensure_ascii=False, indent=2))
    return checks


def accept_run(path, dataset, synthetic_reference=False):
    data, meta = load_run(path)
    checks = quality(data, meta)
    if not checks['eligible']:
        raise ValueError('质量检查未通过: '+'；'.join(checks['reasons']))
    dataset.mkdir(parents=True, exist_ok=True)
    target = dataset/(path.name+'.npz')
    if target.exists() or target.with_suffix('.json').exists():
        raise ValueError(f'拟合副本已存在，拒绝覆盖: {target}')
    data['accepted'] = True
    np.savez_compressed(target, **data)
    write_json(target.with_suffix('.json'), dict(meta, manual_review=not synthetic_reference,
               synthetic_reference_review=synthetic_reference,
               original_run=str(path.resolve()), quality=checks))
    print('已建立合成数据拟合副本:' if synthetic_reference else '已建立人工审查后的拟合副本:', target)


def fit_dataset(dataset, out, progress=None, *, backend='cuda', stage=None):
    started = time.perf_counter()
    def update(phase, done=0, total=1, detail=''):
        if stage:
            stage(phase, done, total, detail)
    update('load')
    from identify import F, Trial, fit, priors
    from report import frequency_response, plots
    if out.exists():
        raise ValueError('结果目录已存在，请换一个 --out 保留历史')
    trials, records = [], []
    sources, joints = set(), set()
    for p in sorted(dataset.glob('*.npz')):
        with np.load(p, allow_pickle=False) as f:
            data = {k: f[k] for k in f.files}
        if data.get('accepted', np.array(False)).item() is not True:
            continue
        meta = json.loads(p.with_suffix('.json').read_text())
        if meta.get('manual_review') is not True and not (
                meta.get('source') == 'synthetic' and meta.get('synthetic_reference_review') is True):
            raise ValueError(f'缺少审查记录: {p}')
        checks = quality(data, meta)
        if not checks['eligible']:
            raise ValueError(f'{p.name}: 数据质量检查失败 {checks["reasons"]}')
        if str(data['name']) != meta['motor'] or str(data['group']) != meta['group'] or str(data['split']) != meta['split']:
            raise ValueError('NPZ 与实验元信息不匹配')
        if str(data.get('source')) != meta['source']:
            raise ValueError('NPZ 与实验元信息的数据来源不匹配')
        if (meta['group'] == 'V' or meta['kind'] == 'check') and meta['split'] != 'test':
            raise ValueError('留出数据须标记 test')
        sources.add(meta['source'])
        joints.add(meta['joint'])
        e = Trial(**{k: data[k] for k in 'name split group t_tx t_rx q_des q dq kp kd v_des tau_ff'.split()})
        e.filename = p.name
        trials.append(e)
        records.append((data, meta, checks, {}))
    if len(sources) != 1 or len(joints) != 1:
        raise ValueError('每次拟合只允许同一颗电机、同一种数据来源')
    if len({e.group for e in trials if e.split == 'fit'}) < 2:
        raise ValueError('至少准备两档 fit 数据（B、P1）')
    if not any(e.group == 'V' and e.split == 'test' for e in trials):
        raise ValueError('缺少独立 V 留出数据')
    print(f'联合拟合 {len(trials)} 条记录；V 仅用于最后验证。', flush=True)
    grid = F['effective_delay_ms_grid']
    if backend not in ('cuda', 'cpu'):
        raise ValueError('请指定 cuda 或 cpu')
    engine = 'CPU · MuJoCo'
    search = None
    search_start = time.perf_counter()
    update('setup', 0, len(trials), backend)
    if backend == 'cuda':
        try:
            import gpu_fit
            engine = gpu_fit.device().name
            search = gpu_fit.search
        except (ImportError, RuntimeError, OSError) as exc:
            raise RuntimeError(f'GPU 初始化失败，请检查 Warp 和显卡驱动或选择 CPU。{exc}') from exc
    update('search' if backend=='cuda' else 'priors', 0, len(grid), engine)
    completed = 0
    def on_delay(d, score):
        nonlocal completed
        completed += 1
        if backend == 'cpu':
            update('search', completed, len(grid), engine)
        if progress:
            progress(d, score)
        else:
            print(f'  delay={d:2g} ms, score={score:.6g}', flush=True)
    def iteration(step, done):
        if backend == 'cuda':
            update('search', done, len(grid), f'{engine} · 第 {step} 轮')
        else:
            update('priors', step, 3*len(grid), engine)
    timing = {}
    def validation(i, n):
        if i == 0:
            timing['search_s'] = time.perf_counter()-search_start
        update('validate', i, n, engine)
    result = fit(trials, grid, progress=on_delay, search=search, iteration=iteration,
                 validation=validation, predictions=[r[3] for r in records])
    timing['fit_s'] = time.perf_counter()-search_start
    result.update(backend=backend, device=engine, timing=timing)
    result.update(source=next(iter(sources)), joint=next(iter(joints)), review_notes=[])
    notes = result['review_notes']
    if result['delay_ms'] in (min(grid), max(grid)):
        notes.append('最佳延迟位于搜索边界，请复核延迟范围')
    scores = sorted(v['score'] for v in result['solutions'])
    if scores[1]-scores[0] < max(1e-8, scores[0]*.05):
        notes.append('相邻延迟候选得分接近，延迟分辨能力较弱')
    prior = priors(trials[0].name)
    if result['effective_J_total'] <= prior[0, 0]/5*1.05 or result['effective_J_total'] >= prior[1, 0]*5*.95:
        notes.append('惯量拟合接近搜索边界')
    if result['effective_b'] <= 1.05e-8 or result['effective_b'] >= prior[1, 1]*10*.95:
        notes.append('阻尼拟合接近搜索边界')
    fr = []
    for e, record, metrics in zip(trials, records, result['trials']):
        data, meta, checks, predictions = record
        pp = float(np.ptp(data['q_des']))
        metrics['fitted']['q_nrmse_actual_pp'] = metrics['fitted']['q_rmse_rad']/pp if pp > 0 else None
        if meta['split'] == 'test' and (pp <= 0 or metrics['fitted']['q_rmse_rad'] > .05*pp):
            notes.append(f'{e.filename} 留出位置误差超过目标峰峰值的 5%')
        fr.extend(dict(file=e.filename, **r) for r in frequency_response(data, meta, predictions, motor_spec(meta['joint'])))
    notes.extend(['有效惯量和阻尼采用固定力矩比例 1；力矩尺度仍待独立标定',
                  '延迟包含命令、反馈及滤波的综合时差',
                  '当前模型含线性惯量与阻尼；换向摩擦、齿隙和饱和需结合残差继续评估'])
    update('export', 0, 1, engine)
    out.mkdir(parents=True)
    if fr:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        with (out/'frequency.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(fr[0]))
            w.writeheader()
            w.writerows(fr)
        fig, axes = plt.subplots(2, 1, figsize=(9, 7), layout='constrained')
        for name in sorted({r['file'] for r in fr}):
            rr = [r for r in fr if r['file'] == name]
            for a, key in zip(axes, ('gain', 'phase')):
                for prefix, style in (('observed', '-'), ('model', '--')):
                    unit = 'dB' if key == 'gain' else 'deg'
                    y = [r[f'{prefix}_{key}_{unit}'] for r in rr]
                    if key == 'phase':
                        y = np.rad2deg(np.unwrap(np.deg2rad(y)))
                    a.semilogx([r['frequency_Hz'] for r in rr], y, style, label=f'{name} {prefix}')
                a.set(xlabel='frequency (Hz)', ylabel=key+' ('+unit+')')
                a.grid(alpha=.2)
                a.legend(fontsize=7)
        fig.savefig(out/'frequency.png', dpi=140)
        plt.close(fig)
        result['frequency_valid_windows'] = len(fr)
        result['frequency_exceeds_screening_caps'] = any(abs(r['gain_error_dB']) > 1.5 or abs(r['phase_error_deg']) > 10 for r in fr)
    else:
        notes.append('本批无有效扫频窗口；频段验收尚待扫频数据')
    plots(out, records, result, fr)
    timing['total_s'] = time.perf_counter()-started
    write_json(out/'motor_fit.json', result)
    update('done', 1, 1, engine)
    print(json.dumps({k: result[k] for k in ('backend', 'device', 'timing', 'source', 'effective_J_total', 'effective_b', 'delay_ms', 'review_notes')}, ensure_ascii=False, indent=2))
    print('报告:', (out/'report.html').resolve())
    return result


def synthetic_truth(spec):
    from identify import priors
    truth = dict(J=float(priors(spec['actuator'])[1, 0]*1.18),
                 b=float(priors(spec['actuator'])[1, 1]*.8), delay_ms=3)
    return truth


def simulate(spec, trial, rng, *, compare_priors=False):
    """Use the same quantized commands and MuJoCo model in CLI and web demos."""
    from identify import Trial
    truth = synthetic_truth(spec)
    group = trial['group']
    # Independent TX/RX grids, nonzero shared time origin, actual decoded gains.
    tx = 10+trial['t']
    rx = tx+.0004+rng.uniform(0, .00008, len(tx))
    q0 = .123
    commands = [decode_mit(encode_mit(q0+q, trial['kp'], trial['kd'], spec), spec) for q in trial['q']]
    values = {k: np.asarray([c[k] for c in commands]) for k in commands[0]}
    e = Trial(spec['actuator'], trial['split'], group, tx, rx, values['q_des']-q0,
              tx*0, tx*0, values['kp'][0], values['kd'][0], values['v_des'], values['tau_ff'])
    if compare_priors:
        from identify import priors
        estimates = []
        for inertia, damping in priors(spec['actuator']):
            q, v = e.sim(inertia, damping, truth['delay_ms'])
            # Input delayed on the same time base as the rollout.
            ix = (np.searchsorted(tx, rx-truth['delay_ms']*.001,side='right')-1).clip(0)
            tau = e.kp*(e.u[ix]-q)-e.kd*v
            estimates.append(dict(J=float(inertia), b=float(damping), phase_ms=truth['delay_ms'],
                offset=float(max(abs(q))), speed=float(max(abs(v))),
                acceleration=float(max(abs(np.gradient(v,rx)))), torque=float(max(abs(tau)))))
        return estimates
    q, v = e.sim(**truth)
    q += rng.normal(0, 1e-5, len(q))
    v += rng.normal(0, 2e-4, len(v))
    data = dict(t_tx=tx, t_rx=rx, q_des=values['q_des']-q0, q=q, dq=v,
                kp=values['kp'][0], kd=values['kd'][0], v_des=values['v_des'], tau_ff=values['tau_ff'],
                tau=values['kp'][0]*(values['q_des']-q0-q)+values['kd'][0]*(values['v_des']-v)+values['tau_ff'],
                mos_C=np.full(len(rx), 25.), rotor_C=np.full(len(rx), 25.), err=np.ones(len(rx)))
    return data


def synthetic_runs(spec, out, rate):
    rng = np.random.default_rng(20261217)
    for group in ('B', 'P1', 'V'):
        kind = 'validation' if group == 'V' else 'step'
        trial = design(spec, group, kind, rate)
        data = simulate(spec, trial, rng)
        run = out/f'{group}_{kind}'
        run.mkdir()
        np.savez_compressed(run/'trial.npz', name=spec['actuator'], group=group, split=trial['split'],
                            accepted=False, source='synthetic', **data)
        write_json(run/'metadata.json', metadata(spec, trial, 'synthetic'))
        yield run, trial, data


def demo(spec, out, rate, backend="cuda"):
    if out.exists():
        raise ValueError('演示目录已存在，请换一个 --out')
    out.mkdir(parents=True)
    truth = synthetic_truth(spec)
    write_json(out/'synthetic_truth.json', dict(source='synthetic', **truth))
    for run, _, _ in synthetic_runs(spec, out, rate):
        # Synthetic reference data have no operator or physical hardware to approve.
        review_run(run, out/'dataset', synthetic_reference=True)
    result = fit_dataset(out/'dataset', out/'result', backend=backend)
    if abs(result['effective_J_total']/truth['J']-1) > .03 or abs(result['effective_b']/truth['b']-1) > .08 or result['delay_ms'] != truth['delay_ms']:
        raise RuntimeError('合成参数恢复未达到误差阈值')
    print('PASS: 合成闭环恢复已知惯量、阻尼与 3 ms 延迟；无设备访问。')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest='command', required=True)
    for cmd in ('plan', 'collect', 'demo', 'inspect'):
        p = sub.add_parser(cmd)
        p.add_argument('--motor', default='12', help='十六进制 TX ID 或关节名；每次仅一颗')
        p.add_argument('--out', type=Path, required=True, help='新的输出目录，拒绝覆盖')
        if cmd in ('plan', 'collect', 'demo'):
            p.add_argument('--rate', type=float, default=500)
        if cmd in ('plan', 'collect'):
            p.add_argument('--group', default='S', choices=list('S')+['B', 'P1', 'D1', 'P2', 'D2', 'V'])
            p.add_argument('--kind', default='probe', choices=['probe', 'step', 'check', 'validation', 'L', 'M', 'H', 'X'])
        if cmd in ('collect', 'inspect'):
            p.add_argument('--port', help='指定 CAN 通道或串口（如 dmcan://0/ch0、dmcan://0/ch1 或 /dev/ttyACM0）')
        if cmd == 'demo':
            p.add_argument('--backend', choices=['cuda','cpu'], default='cuda')
        if cmd == 'collect':
            p.add_argument('--execute', action='store_true', help='启用现场模式；缺省只预览')
            p.add_argument('--safety', type=Path)
    p = sub.add_parser('review')
    p.add_argument('run', type=Path)
    p.add_argument('--approve', action='store_true', help='已人工检查图表与现场情况，建立拟合副本')
    p.add_argument('--dataset', type=Path)
    p = sub.add_parser('fit')
    p.add_argument('dataset', type=Path)
    p.add_argument('--backend', choices=['cuda','cpu'], default='cuda')
    p.add_argument('--out', type=Path, required=True)
    a = cli.parse_args()
    try:
        if a.command == 'review':
            if a.approve != (a.dataset is not None):
                raise ValueError('--approve 和 --dataset 须一起提供')
            review_run(a.run, a.dataset)
        elif a.command == 'fit':
            fit_dataset(a.dataset, a.out, backend=a.backend)
        else:
            spec = motor_spec(a.motor)
            if a.command == 'demo':
                demo(spec, a.out, a.rate, a.backend)
            elif a.command == 'inspect':
                if not a.port:
                    raise ValueError('只读检查须明确指定 --port')
                from hardware import inspect
                print(json.dumps(inspect(spec, a.port, a.out), ensure_ascii=False, indent=2))
            else:
                trial = design(spec, a.group, a.kind, a.rate)
                if a.command == 'collect' and a.execute:
                    if not a.port:
                        raise ValueError('现场执行须明确指定 --port')
                    from hardware import collect
                    _, meta = collect(spec, trial, a.safety, a.port, a.out, metadata(spec, trial, 'hardware'))
                    review_run(a.out)
                    if meta['status'] != 'completed':
                        return 2
                else:
                    a.out.mkdir(parents=True, exist_ok=False)
                    np.savetxt(a.out/'waveform.csv', np.column_stack((trial['t'], trial['q'])),
                               delimiter=',', header='t_s,q_offset_rad', comments='')
                    info = dict(metadata(spec, trial, 'design'), requested_kp=trial['kp'], requested_kd=trial['kd'],
                                candidate_only=True, peak_rad=float(max(abs(trial['q']))), caps=caps_for(spec, a.kind))
                    write_json(a.out/'plan.json', info)
                    from report import plots
                    data = dict(t_tx=trial['t'], t_rx=trial['t'], q_des=trial['q'], q=trial['q'],
                                dq=np.gradient(trial['q'], trial['t']))
                    plots(a.out, [(data, info, dict(candidate_only=True, device_opened=False), {})])
                    print('离线候选预览（无串口访问）:', a.out.resolve())
    except (ValueError, OSError, RuntimeError, AssertionError, KeyError, EOFError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
