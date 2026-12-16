import csv,numpy as np
def read(f):
 a=list(csv.DictReader(open(f+'.csv')))
 b={(r['h'],r['v'],r['rough'],r['steps'],r['yaw']):r for r in a}
 assert len(a)==len(b)==120
 return b
a,b=read('grid441'),read('all441')
assert a.keys()==b.keys()
for n in ['4','8']:
 for sign in [1,0,-1]:
  keys=[k for k in a if k[3]==n and np.sign(float(k[4]))==sign]
  print(n,sign,len(keys),sum(dict(a[k],model='v441')!=b[k] for k in keys),sum(a[k]['ok']=='0' and b[k]['ok']=='1' for k in keys),sum(a[k]['ok']=='1' and b[k]['ok']=='0' for k in keys))
 for d in [a,b]:
  w=[]
  for k,r in d.items():
   if k[3]!=n or int(r['changes'])==0:continue
   x=np.loadtxt('grid441/{steps}_{v}_{model}_{h}_{yaw}_{rough}_{turn}_post.csv'.format(**r),delimiter=',',skiprows=1,ndmin=2)
   assert np.isfinite(x).all() and sum(x[:,1]!=x[:,2])==int(r['changes'])
   w.append(x)
  print(n,r['model'],len(w),np.max(np.vstack(w)[:,8:11],0).round(3))
