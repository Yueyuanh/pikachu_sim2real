"""Offline fixed-base MuJoCo fit. No CAN, file writing limited to user-directed redirection."""
from plan import cfg,mots,profile,generate
import argparse,json,pathlib
import numpy as np
import mujoco as mj
from mujoco import rollout
from scipy.optimize import least_squares
F=cfg['fit']; H=F['dt_s']; EPS=F['dummy_inertia_kg_m2']
def priors(name):
    a=mots[name]
    return np.array([a['J_raw'],a['b_raw']])[None,:]*np.array([1,a['N']**2])[:,None]
class Trial:
    def __init__(self,name,split,group,t_tx,t_rx,q_des,q,dq,kp,kd,v_des,tau_ff):
        self.name=str(name); self.group=str(group); self.split=str(split)
        self.kp=float(kp);self.kd=float(kd)
        assert self.name in mots and self.split in ('fit','test','gate') and self.group in profile(self.name)['gains']
        assert (self.group!='S' or self.split=='gate') and not(self.group=='V' and self.split=='fit')
        assert all(np.isfinite(x).all() for x in [kp,kd,t_tx,t_rx,q_des,q,dq,v_des,tau_ff])
        assert self.kp>0 and self.kd>0 and t_tx.shape==q_des.shape and t_rx.shape==q.shape==dq.shape
        assert all(t.ndim==1 and len(t)>10 and np.all(np.diff(t)>0) for t in (t_rx,t_tx))
        assert 0<t_rx[-1]-t_rx[0]<180 and t_tx[0]<=t_rx[0]+0.02
        self.t=t_rx-t_rx[0]; self.tx=t_tx-t_rx[0];self.q=q;self.dq=dq
        self.u=q_des+(self.kd*v_des+tau_ff)/self.kp
        assert self.u.shape==q_des.shape
        self.grid=np.arange(int(np.ceil(self.t[-1]/H)))*H
        self.mask=(self.t>0.5)&(self.t<self.t[-1]-0.5)
        assert self.mask.any()
        self.qscale=max(np.ptp(q_des)/2,0.005)
        self.vscale=max(np.percentile(abs(dq),95),0.1)
        self.ids=np.where(self.mask)[0][::max(1,int(0.003/np.median(np.diff(self.t))))]
        xml=f"""<mujoco><option gravity="0 0 0" integrator="implicitfast" timestep="{H}"/>
        <worldbody><body><inertial mass="0.001" pos="0 0 0" diaginertia="{EPS} {EPS} {EPS}"/>
        <joint name="axis" type="hinge" axis="0 0 1"/></body></worldbody>
        <actuator><position joint="axis" kp="{self.kp}" kv="{self.kd}"/></actuator></mujoco>"""
        self.m=mj.MjModel.from_xml_string(xml);self.d=mj.MjData(self.m)
        self.ts=np.arange(len(self.grid)+1)*H;self.last=None
    def sim(self,J,b,delay_ms):
        if self.last!=delay_ms:
            idx=np.searchsorted(self.tx,self.grid-delay_ms*1e-3+1e-11,side='right')-1
            self.ctrl=np.ascontiguousarray(self.u[idx.clip(0)][:,None]);self.last=delay_ms
        m=self.m; m.dof_armature[0]=J-EPS;m.dof_damping[0]=b
        mj.mj_setConst(m,self.d)
        init=np.array([0.,self.q[0],0.])
        st,_=rollout.rollout(m,self.d,init,self.ctrl)
        st=np.vstack((init,st[0]))
        if not np.isfinite(st).all() or np.any(np.diff(st[:,0])<=0):raise ValueError('unstable rollout')
        return tuple(np.interp(self.t,self.ts,st[:,k]) for k in (1,2))
    def residual(self,x,d):
        q,v=self.sim(*np.exp(x),d);i=self.ids
        return np.r_[(q-self.q)[i]/self.qscale,0.3*(v-self.dq)[i]/self.vscale]/np.sqrt(len(i))
    def metrics(self,q,v):
        rms=lambda a:float(np.sqrt(np.mean(a[self.mask]**2)))
        return dict(q_rmse_rad=rms(q-self.q),v_rmse_rad_s=rms(v-self.dq),q_nrmse_pp=rms(q-self.q)/(2*self.qscale))
def cpu_search(tr,grid,pri,bounds,progress,iteration):
    def fun(x,d):return np.concatenate([e.residual(x,d) for e in tr])
    def score(x,d):return float(np.sum(fun(x,d)**2)/len(tr))
    baselines=[];xs=[]
    for p in (pri[0],pri[1],np.array([pri[1,0],pri[0,1]])):
        x=np.log(p)
        candidates=[]
        for d in grid:
            candidates.append((score(x,d), d))
            if iteration:
                iteration(len(baselines)*len(grid)+len(candidates), 0)
        s,d=min(candidates)
        baselines.append(dict(J=p[0],b=p[1],score=s,delay_ms=d))
        xs.append((s,d,x))
    # Profile each delay: a new continuous optimum per grid point.
    sols=[]
    for d in grid:
        x=min([z for _,_,z in xs],key=lambda z:score(z,d))
        sol=least_squares(fun,x,args=(d,),bounds=bounds,max_nfev=24)
        sols.append((float(sol.fun@sol.fun/len(tr)),d,sol.x))
        if progress is not None:progress(d,sols[-1][0])
    return baselines,sols


def fit(data,grid,progress=None,*,search=None,iteration=None,validation=None,predictions=None):
    if any(e.split=='gate' for e in data): raise ValueError('probe 仅用于模拟和安全复核')
    tr=[e for e in data if e.split=='fit']
    assert len(set(e.name for e in data))==1 and len(set(e.group for e in tr))>=2
    assert any(e.group=='V' and e.split=='test' for e in data)
    pri=priors(tr[0].name)
    bounds=np.log([[pri[0,0]/5,1e-8],[pri[1,0]*5,pri[1,1]*10]])
    if search is None:
        baselines,sols=cpu_search(tr,grid,pri,bounds,progress,iteration)
    else:
        baselines,sols=search(tr,grid,pri,bounds,progress,iteration)
    s,d,x=min(sols,key=lambda u:u[0]);J,b=np.exp(x)
    # Validate the GPU optimum and all three priors in the original MuJoCo
    # model. Reuse those exact trajectories when drawing the report.
    models = [('raw',*pri[0],baselines[0]['delay_ms']),
              ('N2',*pri[1],baselines[1]['delay_ms']),
              ('Jonly',pri[1,0],pri[0,1],baselines[2]['delay_ms']),
              ('fitted',J,b,d)]
    results=[]
    for i,e in enumerate(data):
        row=dict(group=e.group,split=e.split,file=getattr(e,'filename','synthetic'))
        for j,(label,inertia,damping,delay) in enumerate(models):
            if validation:
                validation(i*len(models)+j,len(data)*len(models))
            series=e.sim(inertia,damping,delay)
            row[label]=e.metrics(*series)
            if predictions is not None:
                predictions[i][label]=series
        results.append(row)
    return dict(motor=tr[0].name,sim_version=mj.__version__,dt_s=H,baselines_raw_N2_Jonly=baselines,
        effective_J_total=J,effective_b=b,delay_ms=d,train_score=s,torque_scale_fixed=1,
        solutions=[dict(score=v,delay_ms=w,J=np.exp(z[0]),b=np.exp(z[1])) for v,w,z in sols],
        trials=results)


def synth(m):
    J,b=priors(m)[1]*[1.18,0.8];data=[]
    for g in ['B','P1','V']:
        t,u=generate(m,'step' if g!='V' else 'validation')
        t=t[:2000];u=u[:2000]
        k,c=profile(m)['gains'][g]
        e=Trial(m,'fit' if g!='V' else 'test',g,t,t,u,t*0,t*0,k,c,0.,0.)
        e.q,e.dq=e.sim(J,b,3);e.vscale=max(np.percentile(abs(e.dq),95),0.1);data.append(e)
    res=fit(data,[2,3,4])
    print(m,'synthetic',res['effective_J_total'],res['effective_b'],res['delay_ms'])
    assert abs(res['effective_J_total']/J-1)<.02 and abs(res['effective_b']/b-1)<.05 and res['delay_ms']==3
if __name__=='__main__':
    cli=argparse.ArgumentParser();cli.add_argument('--self-test',action='store_true');cli.add_argument('directory',nargs='?');a=cli.parse_args()
    if a.self_test:
        for name in mots:synth(name)
    elif a.directory:
        ds=[]
        for f in sorted(pathlib.Path(a.directory).glob('*.npz')):
            with np.load(f,allow_pickle=False) as v:
                if not bool(v['accepted'].item()): continue
                e=Trial(**{k:v[k] for k in 'name split group t_tx t_rx q_des q dq kp kd v_des tau_ff'.split()})
                e.filename=f.name;ds.append(e)
        print(json.dumps(fit(ds,F['effective_delay_ms_grid']),indent=2))
    else:cli.error('supply one motor directory or --self-test')
