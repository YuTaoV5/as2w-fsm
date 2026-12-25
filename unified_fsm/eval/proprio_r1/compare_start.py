from pathlib import Path
import numpy as np,json
folder=Path(__file__).resolve().parent
x,y,c=[np.loadtxt(folder/('start_'+s+'.txt')) for s in ['ref','sim','cmd']]
assert x.shape==y.shape==c.shape==(600,16)
def signs(k):
    return np.r_[np.tile([k,1,1],4),np.ones(4)]
def stats(x,y,c):
    e=abs(x-y)
    return dict(hip_mae={f'real{a:+}/sim{b:+}':float(abs((x*signs(a)-y*signs(b))[:,0:12:3]).mean()) for a in (1,-1) for b in (1,-1)},
        leg_mae_rad=float(e[:,:12].mean()),leg_p95_rad=float(np.percentile(e[:,:12],95)),
        wheel_mae_rad_s=float(e[:,12:].mean()),wheel_p95_rad_s=float(np.percentile(e[:,12:],95)),
        request_over_12=int((abs(c[:,12:])>12).sum()),feedback_over_12=int((abs(x[:,12:])>12).sum()))
out={f'sec{i+1}':stats(x[i*200:i*200+200],y[i*200:i*200+200],c[i*200:i*200+200]) for i in range(3)}
out['all']=stats(x,y,c)
print(out['all'])
(folder/'dynamic.json').write_text(json.dumps(out,indent=2))
