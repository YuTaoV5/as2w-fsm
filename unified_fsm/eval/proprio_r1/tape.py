from pathlib import Path
import csv,sys,hashlib,numpy as np
sys.path.insert(0,'.')
import unified_fsm as u
log=Path(sys.argv[1])
assert hashlib.sha256(log.read_bytes()).hexdigest()=='3844b8375ae5f85803dffcf226ee778186492f71e53a5d7c6e76841023ce5f31'
f=u.UnifiedFSM(lane='flat',model='w3l_2000')
f.request('w3l_2000')
a=[]
for v in csv.DictReader(log.open()):
 if v['lane']=='flat' and v['state']=='F160WALK':
  stick=[float(v['stick_'+k]) for k in ['vx','vy','wz']]
  t=f.step(stick)
  a.append([not any(stick),float(v['cmd_wz']),f.last_cmd[2],t['upright'],t['state']=='F160WALK',stick[2]])
x=np.array(a)
b=x[x[:,0]==1]
print('TAPE',x.shape,len(b),int(sum(abs(b[:,1])>.05)),int(sum(abs(b[:,2])>0)),x[:,3].min(),x[:,4].sum(),np.max(abs(x[:,2]-x[:,5]*.9/.8)),t['state'])
