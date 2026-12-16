import sys,os,numpy as np,csv,multiprocessing as mp,itertools,tempfile,xml.etree.ElementTree as E
sys.path.insert(0,'mj')
from pathlib import Path
import mujoco as mj, multicap_eval_mj as M,onnxruntime as ort
from functools import lru_cache
@lru_cache(None)
def net(name):
 opt=ort.SessionOptions();opt.intra_op_num_threads=1
 return ort.InferenceSession(name+'.onnx',opt,providers=['CPUExecutionProvider'])
def trial(job):
 name,deg,req=job
 src=Path(M.build_real_course(1,''));tree=E.parse(src)
 tree.find('compiler').set('meshdir',str(src.parent/'assets'))
 body=tree.find(".//body[@name='real_course']")
 for g in list(body):body.remove(g)
 ang=-np.deg2rad(deg)
 tree.find(".//geom[@name='ground']").set('euler',f'0 {ang} 0')
 for a in tree.findall('.//velocity'):
  if a.get('joint') in M.WHEELS:a.set('kv','1');a.set('ctrlrange','-98.47 98.47')
 with tempfile.TemporaryDirectory() as tmp:
  path=tmp+'/test.xml';tree.write(path);s=M.StrictMujoco(path,servo=True)
 s.wheel_feedback=True;d=s.data;d.qpos[2]=.46/np.cos(ang);d.qpos[3:7]=[np.cos(ang/2),0,np.sin(ang/2),0];mj.mj_forward(s.model,d)
 mem=np.array([[0,0,0,-145]],'f');cmd=np.zeros(3);vel=[];peak=0;integral=np.zeros(3);filtered=np.zeros(3)
 for k in range(-50,310):
  goal=np.array(req) if 0<=k<210 else np.zeros(3)
  actual=np.r_[(d.xmat[1].reshape(3,3).T@d.qvel[:3])[:2],d.qvel[5]]
  filtered=.85*filtered+.15*actual
  if 0<=k<210 and abs(req[1])>0:
   error=goal-filtered
   integral=np.clip(integral+np.array([.021,.035,.028])*error,-.22,.22)
   goal=np.clip(goal+integral+[.24,.35,.25]*error,[-.65,-.4,-.65],[.65,.4,.65])
  rate=np.where((cmd*goal>=0)&(abs(goal)>abs(cmd)),[4,3,6],[5,3,6])
  cmd+=np.clip(goal-cmd,-rate*.02,rate*.02)
  obs=s.build_obs(cmd).reshape(6,57);obs[:,6:9]/=[2,2,.25]
  if name=='flat':a=net(name).run(None,{'obs':obs[:1]})[0][0]
  else:
   raw,mem=net(name).run(None,{'obs':obs.reshape(1,-1),'memory':mem});a=raw[0]
  s.apply(a*np.array([.5,1,1]*4+[.5]*4,'f'));s.step(4);s.last_action[:]=a;mj.mj_forward(s.model,d)
  vel.append([*(d.xmat[1].reshape(3,3).T@d.qvel[:3])[:2],d.qvel[5]])
  peak=max(peak,s.tilt_deg())
  if peak>58:break
 b=np.array(vel)[110:260];stop=np.abs(vel[-50:]).mean(0)
 return [name,deg,*req,*b.mean(0),*np.abs(b-req).mean(0),*stop,peak]
if __name__=='__main__':
 cmds=[(.4,0,0),(-.3,0,0),(0,.2,0),(0,-.2,0),(0,0,.4),(0,0,-.4),(.4,.15,.3),(.4,-.15,-.3),(.4,.2,0),(.4,-.2,0),(.4,0,.4),(.4,0,-.4),(0,0,0)]
 w=csv.writer(sys.stdout);w.writerow('name deg vx vy wz x y w ex ey ew sx sy sw peak'.split())
 with mp.Pool(8) as p:
  for row in p.imap(trial,itertools.product(sys.argv[1:],[0,5,-5,10,-10],cmds)):w.writerow(row);sys.stdout.flush()


