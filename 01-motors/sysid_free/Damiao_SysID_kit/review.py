"""Static review. Never authorizes motion, even if thresholds pass."""
from plan import cfg,profile,mots,root
import csv,sys
issues=[]
rows=list(csv.DictReader(open(root/'manifest.csv')))
for r in rows:
    m=r['motor'];k=r['kind'];g=r['group']
    p=cfg['review_caps'][mots[m]['profile']]['probe' if k=='probe' else 'expanded']
    kp,kd=float(r['kp']),float(r['kd'])
    def reject(reason): issues.append((m,k,g,reason))
    if not (0<kp<=500 and 0<kd<=5 and round(kd*4095/5)>0):reject('PD')
    if [kp,kd]!=profile(m)['gains'][g]:reject('unknown gain pair')
    if float(r['peak_rad'])>p['command_rad'] or float(r['peak_rad_s'])>=p['speed_rad_s']:reject('reference peak')
    if g=='V' and r['split']=='fit':reject('leakage')
    if r['candidate_only']!='True':reject('candidate flag')
print('Rows:',len(rows),'static violations:',issues)
print('BLOCKED: offline-only, no device I/O or motion authorization.')
if not cfg['common']['timeout_register']:print('Timeout register observed as zero. Verify independent protection.')
print('Missing verified limits:',[k for k,v in cfg['verified_limits'].items() if v is None])
sys.exit(2)
