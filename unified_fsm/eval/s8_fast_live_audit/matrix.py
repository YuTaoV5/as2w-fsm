from s8_f160_bench import *
from drive import *
from prev import Drive as Prev
from collections import deque
data=dict(np.load('incident.npz'))
def check():
 c=Ctrl('./candidate.so')
 c.tick(data['q'],data['dq'],[0,0,-1],[0,0,0])
 old=c.torques(data['q'],data['dq'])
 assert np.allclose(old[2:12:3],data['cmd'][2:12:3],atol=.01)
 drive=Drive();drive.unload=True
 new=drive.step(data['q'],data['dq'],(c.target,c.kp,c.kd))
 assert max(abs(new))<.1
 print('entry knees',old[2:12:3],new[2:12:3])
 for ms,row in zip(data['ms'],data['feedback']):
  if ms<0:continue
  drive.monitor(row[:,0],row[:,1],row[:,3])
  if drive.fault:print('recorded trace trip',ms,drive.fault);break
 assert drive.fault
 for why in ['power','oscillation','invalid','limit']:
  d=Drive()
  for n in range(80):
   q=data['q'].copy()
   if why=='limit':q[0]=1
   if why=='invalid':q[0]=np.nan
   d.monitor(q,np.full(16,2*(-1)**(n//8) if why=='oscillation' else 2.),np.full(16,15. if why=='power' else 0.))
  assert d.fault==why,(d.fault,why)
  assert not d.step(data['q'],data['dq'],None).any()
 c.close()
def run(s,seed,case,delay,mu,old=False):
 m,d=s.model,s.data
 mujoco.mj_resetData(m,d)
 m.geom_friction[:,0]=orig
 if mu:
  m.geom_friction[:,0]=np.minimum(orig,mu)
  m.geom_friction[0,0]=mu
 d.qpos[:],d.qvel[:]=seed
 qa=[s.joint_qadr[n] for n in H.ACTION_ORDER]
 va=[s.joint_dadr[n] for n in H.ACTION_ORDER]
 if case not in ['ready','passive']:
  d.qpos[qa]=data['q'];d.qvel[va]=data['dq'];d.qpos[3:7]=data['quat']
  if case=='spread':d.qpos[qa[0::3][:4]]=[.72,-.72,.72,-.72]
  if case=='cross':d.qpos[qa[:12:3]]=[-.55,.55,-.55,.55]
  d.qpos[2]=.45
  for _ in range(400):
   mujoco.mj_forward(m,d)
   if any(0 in con.geom for con in d.contact):break
   d.qpos[2]-=.001
  assert d.qpos[2]>.06,d.qpos[:3]
 z0=d.qpos[2]
 c=Ctrl("./candidate.so" if old else "./fast.so");drive=Prev() if old else Drive()
 rng=np.random.default_rng(1224)
 packets=deque();active=None;hold=0;result='timeout';peak=np.zeros(4);ph=[]
 samples=deque(maxlen=3)
 impulse=0;over=0;first=-1;gamma=0;start=3200 if case.startswith("push") else 1640
 force=float(case[4:]) if case[:4] in ("push","kick","long") else 0
 if not old:drive.unload=min(d.qpos[qa[2:12:3]]-lo[2::3])<.035
 for n in range(11200):
  mujoco.mj_forward(m,d)
  q,v=d.qpos[qa],d.qvel[va]
  gyro,grav,*_=s.parts()
  samples.append((q,v,grav.copy(),gyro.copy()))
  qs,vs,g,w=samples[0] if delay else samples[-1]
  if n%16==0:
   if not old and drive.unload and n<160:
    if min(qs[2:12:3]-lo[2::3])<.035:
     c.target=qs.copy();c.target[2:12:3]=lo[2::3]+.16;c.kp=100.;c.kd=5.
    else:drive.unload=False;c.tick(qs,vs,g,w)
   else:drive.unload=False;c.tick(qs,vs,g,w)
   if not ph or ph[-1]!=c.phase:ph.append(c.phase)
   if c.phase==7 and first<0:first=n/800
   if c.phase==8:result='STOP';break
  if n%16==0:
   if c.phase==5:offset=np.clip(c.target[:12]-qs[:12],-.04,.04)
   target=c.target.copy()
   if c.phase in (6,7):target[:12]+=offset*(200/c.kp-1)
   packet=(target,c.kp,c.kd)
   packets.append((n+max(0,round(delay/1.25-2+rng.uniform(-1.,1.))),packet))
  while packets and packets[0][0]<=n:active=packets.popleft()[1]
  if active is None:active0=(q.copy(),50,2)
  else:active0=active
  u=drive.step(q,v,active0)
  peak=np.maximum(peak,[max(abs(v[:12])),max(abs(v[12:])),max(abs(u[:12])),max(abs(u[12:]))])
  over=max(over,max(lo-q[:12]),max(q[:12]-hi))
  if drive.fault:result=drive.fault;break
  d.qfrc_applied[va]=u
  d.qfrc_applied[1]=force if start<=n<start+(11200 if case.startswith('long') else 80) else 0.
  impulse+=d.qfrc_applied[1]/800
  for con in d.contact:
   if 0 in con.geom:
    gamma=con.friction[0]
    if mu:assert abs(gamma-mu)<1e-6
  mujoco.mj_step(m,d)
  hold=hold+1 if c.phase==7 and -grav[2]>.96 and d.qpos[2]>.365 and max(abs(q[:12]-np.tile([-.15,.6,-1.2,.15,.6,-1.2],2)))<.30 else 0
  if hold>=1600:result='HOLD2s';break
 c.close()
 if result=='HOLD2s' and force and not case.startswith('long'):assert abs(impulse-force*.1)<1e-6
 return [case,mu,delay,'base' if old else 'fast',result,round(n/800,3),*peak.round(3),round(over,5),round(impulse,2),round(gamma,3),first,'-'.join(map(str,ph))]
def worker(args):
 case,mu,delay,old=args
 return run(s,ready if case=='ready' else falls[mu],case,delay,mu,old)
if __name__=='__main__':
 import multiprocessing as mp,csv
 f=U.UnifiedFSM(lane='flat',model='v454');s=f.sim
 snap=lambda:(s.data.qpos.copy(),s.data.qvel.copy())
 ready=snap();f.handle_key('0')
 for _ in range(110):f.step((0,0,0))
 passive=snap();set_plant(s,'f160_800')
 orig=s.model.geom_friction[:,0].copy()
 falls={0.:passive}
 for mu in map(float,sys.argv[2].split(',')):
  if not mu:continue
  f=U.UnifiedFSM(lane='flat',model='v454')
  f.sim.model.geom_friction[:,0]=np.minimum(orig,mu)
  f.sim.model.geom_friction[0,0]=mu
  f.handle_key('0')
  for _ in range(110):f.step((0,0,0))
  falls[mu]=(f.sim.data.qpos.copy(),f.sim.data.qvel.copy())
 tasks=[(a,float(b),float(c),int(e)) for e in sys.argv[4].split(',') for b in sys.argv[2].split(',') for c in sys.argv[3].split(',') for a in sys.argv[1].split(',')]
 with mp.get_context('fork').Pool(7) as pool:
  for row in pool.imap(worker,tasks):
   print(*row,sep=',',flush=True)


