"""S8 LEGACY (archived 2026-12-28): old S8 roll/pitch auto-getup verification (27 cases).
This script targets the S8 getup removed from the FSM; current getup is V12 (see verify_v12.py).
Kept only as historical reference; do not run against the V12 FSM.
"""
import unified_fsm as U,mujoco,numpy as np,multiprocessing as mp
def check(pair):
 r,p=pair
 f=U.UnifiedFSM(lane='flat',model='v454');f.request('v454')
 a,b=np.deg2rad(pair)/2;c,s=np.cos(a),np.sin(a);u,v=np.cos(b),np.sin(b)
 d=f.sim.data;d.qpos[2]=.4;d.qpos[3:7]=[c*u,s*u,c*v,-s*v];d.qvel[:]=0
 mujoco.mj_forward(f.sim.model,d)
 f.step((0,0,0));assert f.state=='PASSIVE' and f.resume_model=='v454'
 enter=0;fs=0;resumed=False;before=f.state
 for k in range(1800):
  t=f.step((0,0,0))
  if before!='GETUP' and f.state=='GETUP':
   enter+=1
   assert k+2>=60  # first guard step and zero-indexed loop
  if f.state=='FACTORY_STAND': fs+=1
  if fs>0 and before=='FACTORY_STAND' and f.state=='FLATWALK':
   resumed=True; break
  before=f.state
 assert enter<=1
 assert fs>0 and resumed and f.state=='FLATWALK' and f.model=='v454' and f.resume_after_getup is False
 assert t['upright']>.95
 assert f.sim.model.opt.timestep==.005 and not np.any(f.sim.data.qfrc_applied)
 return pair,enter,fs,resumed,t['upright'],t['z'],getattr(f,'getup_metrics',{})
if __name__=='__main__':
 f=U.UnifiedFSM(lane='flat',model='v454');f.request('v454')
 f.sim.data.qpos[3:7]=[0,1,0,0];mujoco.mj_forward(f.sim.model,f.sim.data)
 f.step((0,0,0));assert f.pending_fall is not None
 f.handle_key('0')
 for _ in range(230):assert f.step((0,0,0))['state']=='PASSIVE'
 print('CANCEL OK',flush=True)
 with mp.get_context('fork').Pool(6) as pool:
  for result in pool.imap(check,[(r,p) for r in [-60,-90,-120,-150,60,90,120,150,180] for p in (0,25,-25)]):print('RESULT',result,flush=True)
