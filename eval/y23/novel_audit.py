import numpy as np,csv,hashlib
from pathlib import Path
def read(f):
 return list(csv.DictReader(open(f)))
rows=[]
for ver in (397,398):
 a=[z for z in read('novel398.csv') if z['model']==('v346' if ver==397 else 'v398')]
 assert len(a)==16 and len({(r['profile'],r['yaw']) for r in a})==16
 for r in a:
  p=Path("novel{profile}_{model}_{yaw}.csv".format(**r))
  x=np.loadtxt(p,delimiter=',',skiprows=1)
  assert np.isfinite(x).all()
  changes=x[:,10]!=x[:,11]
  levels=sum(np.any((x[:,1]>q+4.5)&(x[:,1]<q+7.5)&(x[:,3]>4*h+.22)) for q,h in [(0,.12),(20,.14),(40,.16)])
  ok=len(x)==9350 and x[-1,1]>59 and abs(x[:,2]).max()<1 and x[:,12].max()<58 and abs(x[-50:,7:10]).mean(0).max()<.08
  assert int(ok)==int(r['ok']) and changes.sum()==int(r['changes']) and (not ok or levels==3)
  rows.append(dict(**r,levels=levels,heading_peak=np.rad2deg(max(abs(np.unwrap(x[:,19])-x[:,15]))),switch_leg=max(x[changes,13],default=0),switch_wheel=max(x[changes,14],default=0),sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
 print(ver,sum(int(r['ok']) for r in a),sum(float(r['peak'])>58 for r in a),sum(int(r['changes']) for r in a),[(r['profile'],r['yaw'],round(float(r['end']),2),round(float(r['side']),2)) for r in a if r['ok']=='0'])
with open('novel_audit.csv','w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
