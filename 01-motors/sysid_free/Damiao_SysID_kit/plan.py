"""Offline design and manifest only. No device access. Requires numpy and PyYAML."""
import csv, pathlib, numpy as np, yaml
root=pathlib.Path(__file__).resolve().parent
cfg=yaml.safe_load((root/'bench.yaml').read_text())
# bench.yaml preserves the original screenshot/design record. Runtime hardware
# values always come from the repository SSOT, including the fitting priors.
repo=root.parents[2]
topology=yaml.safe_load((repo/'configs/robot_topology.yaml').read_text())
nominal=yaml.safe_load((repo/'configs/actuators/nominal_actuators.yaml').read_text())['actuators']
for name, motor in cfg['motors'].items():
    joint=next(j for j in topology['joints'] if j['actuator']==name)
    actuator=nominal[name]
    motor.update(tx=hex(joint['tx_id']),rx=hex(joint['rx_id']),
                 N=actuator['electrical']['gear_ratio'],
                 J_raw=actuator['bench_nominal']['rotor_inertia_kgm2'],
                 b_raw=actuator['bench_nominal']['viscous_coeff_motor'],
                 PMAX_VMAX_TMAX=[actuator['mit_limits'][k] for k in ('p_max','v_max','t_max')])
mots=cfg['motors']; plan=cfg['plan']
def profile(m): return cfg['profiles'][mots[m]['profile']]
def smooth(x):
    u=np.clip(x,0,1)
    return u**3*(10-15*u+6*u**2)
def generate(m,kind,fs=1000):
    p=profile(m); pad=plan['pre_post_s']
    if kind in p['bands']:
        lo,hi,A,T=p['bands'][kind]
        t=np.arange(round((T+2*pad)*fs)+1)/fs
        u=np.clip(t-pad,0,T); k=np.log(hi/lo)/T
        w=smooth(np.minimum(u,T-u)/plan['fade_s'])
        q=A*w*np.sin(2*np.pi*lo*np.expm1(k*u)/k)
    else:
        A=p['amplitudes_rad'][kind];r=plan['ramp_s'][kind];d=r+plan['plateau_s']
        t=np.arange(round((4*d+2*pad)*fs)+1)/fs
        q=A*sum(a*smooth((t-pad-i*d)/r) for i,a in enumerate((1,-1,-1,1)))
    return t,q
def jobs(m):
    for g in profile(m)['gains']:
        yield g,'probe','gate'
        if g=='S':continue
        yield g,('validation' if g=='V' else 'step'),('test' if g=='V' else 'fit')
        if g=='B':yield g,'check','test'
    for band in profile(m)['bands']:
        for g in plan['chirp_groups']:
            yield g,band,('test' if g=='V' else 'fit')
def manifest():
    fields='motor group kind split rep kp kd duration_s peak_rad peak_rad_s peak_rad_s2 candidate_only'.split()
    with open(root/'manifest.csv','w',newline='') as f:
        out=csv.writer(f);out.writerow(fields)
        for m in mots:
            for g,k,split in jobs(m):
                t,q=generate(m,k);dt=t[1];v=np.gradient(q,dt);a=np.gradient(v,dt)
                assert abs(q[0])+abs(q[-1])<1e-9 and np.isfinite(a).all()
                reps=plan['repetitions'].get(k,plan['repetitions']['chirp'])
                for rep in range(1,reps+1):
                    out.writerow([m,g,k,split,rep,*profile(m)['gains'][g],t[-1],*[round(abs(x).max(),7) for x in (q,v,a)],True])
if __name__=='__main__':manifest()
