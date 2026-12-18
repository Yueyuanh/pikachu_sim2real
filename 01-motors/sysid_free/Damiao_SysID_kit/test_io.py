"""NPZ interface test with synthetic (not measured) data."""
from identify import *
import tempfile,subprocess,sys
m='DM4310'
with tempfile.TemporaryDirectory() as tmp:
    for g in ('B','P1','V'):
        t,u=generate(m,'step' if g!='V' else 'validation')
        k,c=profile(m)['gains'][g]
        t=t[:2000];u=u[:2000]
        e=Trial(m,'fit' if g!='V' else 'test',g,t,t,u,t*0,t*0,k,c,0.,0.)
        q,v=e.sim(0.0028,0.027,3)
        np.savez(pathlib.Path(tmp)/(g+'.npz'),accepted=True,name=m,group=g,split=e.split,t_tx=t,t_rx=t,q_des=u,q=q,dq=v,kp=k,kd=c,v_des=0.,tau_ff=0.)
    result=json.loads(subprocess.check_output([sys.executable,str(pathlib.Path(__file__).with_name('identify.py')),tmp]))
    assert result['delay_ms']==3 and abs(result['effective_J_total']-0.0028)<1e-6 and len(result['trials'])==3
    print('PASS synthetic NPZ, 13 delays, holdout, JSON')
