import sys,os,numpy as np,csv,itertools,multiprocessing as mp
from pathlib import Path
sys.path.insert(0,'mj')
src=Path('conf_route.py').read_text().split('w=csv.writer')[0]
src=src.replace('d.qpos[0]>2.41','d.qpos[0]>2.58').replace('  t=k*.02','  t=k*.02\n  if k==-50:integral=np.zeros(3);filtered=np.zeros(3)').replace('  rate=np.where',"""  if arrival>=0 and k>arrival+76 and end<0:
   vel=np.r_[(d.xmat[1].reshape(3,3).T@d.qvel[:3])[:2],d.qvel[5]]
   filtered=.85*filtered+.15*vel
   if d.qpos[0]<4.0 or d.qpos[0]>=5.6:
    req[2]=np.clip(-2*M.yaw_of(d.qpos)-.9*d.qpos[1],-.55,.55) if d.qpos[0]<4 else np.clip(-2.8*M.yaw_of(d.qpos)-1.35*d.qpos[1],-.65,.65)
   error=req-filtered
   if not turn[0]:error[1]=0
   integral=np.clip(integral+np.array([.021,.035,.028])*error,-.22,.22)
   req=np.clip(req+integral+[.24,.35,.25]*error,[-.65,-.4,-.65],[.65,.4,.65])
  rate=np.where""")
src=src.replace("tempfile.NamedTemporaryFile(suffix='.xml')","tempfile.NamedTemporaryFile(suffix='.xml',delete=False)").replace('  tree.write(tmp.name)','  tmp.close();tree.write(tmp.name)').replace(' s.wheel_feedback=True',' os.remove(tmp.name);mem[0,3]=-81;s.wheel_feedback=True').replace('  if d.qpos[0]>3.35:req[0]=.64',"""  if arrival>=0 and k==arrival+76:mem[:]=[0,0,0,-145]
  if d.qpos[0]>3.35:req[0]=.45
  if 4.0<d.qpos[0]<5.6:req[1:]=turn
""").replace('  peak=max','  if 4.25<d.qpos[0]<5.55:logs.append([*(d.xmat[1].reshape(3,3).T@d.qvel[:3])[:2],d.qvel[5]])\n  peak=max')
def trial(job):
 h,v,y,turn=job
 logs=[];ns=dict(turn=turn,logs=logs,os=os);exec(src,ns)
 a=ns['trial']('y22_kd1.onnx',h,y,v)
 return a+list(turn)+list(np.mean(logs,axis=0) if logs else [np.nan]*3)
if __name__=='__main__':
 w=csv.writer(sys.stdout);w.writerow('model h v yaw arrival top park end peak side err ok vy wz ax ay aw'.split())
 with mp.Pool(7) as p:
  for r in p.imap(trial,itertools.product([12,16,20],[.4],[0,3,-3],[(0,0),(.1,0),(-.1,0),(0,.15),(0,-.15),(.08,-.1),(-.08,.1)])):w.writerow(r);sys.stdout.flush()

