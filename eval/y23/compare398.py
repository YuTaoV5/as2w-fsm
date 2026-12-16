import csv,numpy as np
for f in ('shared_audit.csv','novel_audit.csv'):
 a=list(csv.DictReader(open(f)))
 def group(m):
  return {(r['profile'],r['yaw']):r for r in a if r['model']==m}
 b,c=map(group,['v346','v398'])
 assert len(b)==16 and b.keys()==c.keys()
 print(f)
 for d in b,c:
  print(sum(int(r['ok']) for r in d.values()),'median side',np.median([float(r['side']) for r in d.values()]),'max',max(float(r['side']) for r in d.values()),'peak tilt',max(float(r['peak']) for r in d.values()))
 for k in sorted(b):
  if b[k]['changes']!=c[k]['changes'] or b[k]['ok']!=c[k]['ok'] or abs(float(b[k]['end'])-float(c[k]['end']))>.01:
   print(k,[(r['ok'],r['changes'],round(float(r['end']),2),round(float(r['side']),2)) for r in (b[k],c[k])])
