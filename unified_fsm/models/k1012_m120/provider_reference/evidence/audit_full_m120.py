from pathlib import Path
import os,sys,numpy as np,json,onnx
from concurrent.futures import ProcessPoolExecutor
out=Path.cwd()
os.chdir(Path.home()/'unified_fsm')
sys.path[:0]=[os.getcwd(),os.getcwd()+'/env']
import unified_fsm as U
from world import TOPS
assert U.V454_SHA=='f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2'
print([(x.name,[z.dim_value for z in x.type.tensor_type.shape.dim]) for x in onnx.load(U.V454_POLICY).graph.input])
def run(job):
 lane,v,assist=job
 f=U.UnifiedFSM(lane=lane,model='v454')
 t=TOPS[lane];s=f.sim;first=dict(long=-4.2,lab=1.,wide=2.5)[lane]
 rows=[]
 for j in range(6):
  f.reset_lane(lane,quiet=True);s.reset(x=first-3+.015*(j-2.5),y=t['yc'],z=U.H.RESET_Z,yaw=0);s.data.qacc_warmstart[:]=0
  f._enter_walk('v454')
  route=None;edge=None;xs=[];hold=0;result='timeout'
  for i in range(950):
   x,y,z=s.root_xyz();xs.append(float(x))
   gap=first-max(s.wheel_pos()[k][0] for k in ['FL','FR'])-.086
   vx=float((x-xs[-6])/.1) if i>=5 else 0.
   if edge is None and gap<=0:edge=vx
   if route is None and f.v454.memory[0]>0:route=[i,vx,float(gap)]
   cmd=.32 if assist and route is not None else v
   f.step([cmd,0,0])
   if f.state!='FLATWALK' or f._upright()<.53:result='stop';break
   assert abs(f.last_cmd[0]-cmd)<1e-5
   hold=hold+1 if t['x_min']+.24<=x<t['ramp_x'] and abs(y-t['yc'])<t['half'] and z>=t['top_h']+.30 and f._upright()>.85 else 0
   if hold>=5:result='top';break
  rows.append([result,edge,route])
 return [job,rows]
jobs=[(l,v,a) for l in ['long','lab','wide'] for v in [.8,1.,1.2] for a in [False,True]]
with ProcessPoolExecutor(6) as pool:r=list(pool.map(run,jobs))
(out/'audit_full_m120.json').write_text(json.dumps(r,allow_nan=False))
for job,b in r:print('RESULT',job,sum(x[0]=='top' for x in b),round(np.median([x[1] for x in b if x[1]!=None]),3))
