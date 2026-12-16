import numpy as np,csv,sys,hashlib,json
from pathlib import Path
for f in sys.argv[1:]:
 rows=list(csv.DictReader(open(f)))
 for name in sorted(set(r['model'] for r in rows)):
  a=[r for r in rows if r['model']==name]
  assert len(set((r['h'],r['yaw'],r['rough'],r['turn']) for r in a))==len(a)==144
  out={'model':name,'sha256':hashlib.sha256(Path(name+'.onnx').read_bytes()).hexdigest()}
  for t in ['0','0.2','-0.2']:
   b=[r for r in a if r['turn']==t]
   assert len(b)==48
   windows=[]
   for r in b:
    p='switchfull/{model}_{h}_{yaw}_{rough}_{turn}_post.csv'.format(**r)
    if int(r['changes']):
     w=np.loadtxt(p,delimiter=',',skiprows=1,ndmin=2)
     assert (w[:,1]!=w[:,2]).sum()==int(r['changes'])
     windows.append(w)
   w=np.vstack(windows)
   out[t]=dict(pass_by_height=[sum(int(r['ok']) for r in b if r['h']==h) for h in ['12','16','20']],fall=sum(r['cause']=='fall' for r in b),pass_side=sum(int(r['ok']) and float(r['side'])<=.2 for r in b),pass_stairs_dy=sum(int(r['ok']) and float(r['stairs_dy'])<=.2 for r in b),pass_rate=sum(int(r['ok'])*int(r['rate_ok']) for r in b),valid=sum(int(r['full_window']) for r in b),sign=sum(int(r['full_window']) and float(t)*float(r['mean_w'])>0 for r in b),transition_max=w[w[:,1]!=w[:,2],8:11].max(0).round(4).tolist(),window_max=w[:,8:11].max(0).round(4).tolist())
  Path(name+'_switch_audit.json').write_text(json.dumps(out,indent=2))
  print(name,out['0'])
