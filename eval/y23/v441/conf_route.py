from pathlib import Path
import sys, numpy as np, mujoco as mj, onnxruntime as ort, hashlib, csv
import multicap_eval_mj as M
from functools import lru_cache
home=Path.home()
records=[];collect=False
@lru_cache(None)
def session(name):
 p=Path('flat.onnx' if name=='flat' else 'stair/policy.onnx' if name=='L4' else name)
 opt=ort.SessionOptions();opt.intra_op_num_threads=1
 return ort.InferenceSession(str(p),opt,providers=['CPUExecutionProvider'])
ratio=np.array([.5,1,1]*4+[.5]*4,np.float32)
def trial(mode,h,yaw=0,v=.3,start=0,profile="mixed"):
 import xml.etree.ElementTree as ET
 src=Path(M.build_real_course(1,''))
 tree=ET.parse(src)
 tree.find('compiler').set('meshdir',str(src.parent/'assets'))
 course=tree.find(".//body[@name='real_course']")
 for g in list(course):course.remove(g)
 def box(x,z,sx,sz,angle=0):
  ET.SubElement(course,'geom',type='box',size=f'{sx} 1 {sz}',pos=f'{x} 0 {z}',euler=f'0 {angle} 0',friction='1 .005 .0001',contype='1',conaffinity='15',condim='4',solref='.007 1')
 for j,z in enumerate([.007,.014,.006,.018,.011,.005]):box(.42+.083*j,z/2,.0415,z/2)
 for j in range(4):
  half=.15 if j<3 else .775
  z=(j+1)*h/200
  box(1.3+.3*j+half,z,half,z)
 ang=np.arctan(4*h/250)
 box(5-.05*np.sin(ang),h/50-.05*np.cos(ang),1.25/np.cos(ang),.05,ang)
 for a in tree.findall('.//velocity'):
  if a.get('joint') in M.WHEELS:a.set('kv','1');a.set('ctrlrange','-98.47 98.47')
 import tempfile
 with tempfile.NamedTemporaryFile(suffix='.xml') as tmp:
  tree.write(tmp.name)
  s=M.StrictMujoco(tmp.name,servo=True)
 mem=np.zeros((1,4),np.float32)
 s.wheel_feedback=True
 m,d=s.model,s.data
 d.qpos[0]=start
 t=np.deg2rad(yaw)/2;d.qpos[3:7]=[np.cos(t),0,0,np.sin(t)]
 mj.mj_forward(m,d)
 stable=0;active=False;age=0;trigger_x=-1;arrival=-1;prev=np.zeros(3);mix=0;first=-1;count=hold=peak=0;errors=[];trace=[]
 park=0;end=-1;err=0;top=0;side=0
 for k in range(-50,1750):
  t=k*.02
  req=np.array([v,0,0]) if h or profile=="straight" else np.sin(t*np.array([1.1,1.7,1.35]))*np.array([1.6,.6,1.6])
  if profile in ("vx","vy","wz","zero"):req*=np.array([profile==a for a in ("vx","vy","wz")])
  if d.qpos[0]>3.35:req[0]=.64
  if k<0 or 0<=arrival and k<=arrival+75 or end>=0:req[:]=0
  rate=np.where((prev*req>=0)&(abs(req)>abs(prev)),[4,3,6],[5,3,6])
  cmd=prev+np.clip(req-prev,-rate*.02,rate*.02);prev=cmd
  obs=s.build_obs(cmd).reshape(6,57)
  obs[:,41:]*=ratio
  f=obs[:1].copy();f[0,6:9]=cmd;f[:,41:]/=ratio
  if mode.endswith('_kd1.onnx'):
   obs[:,6:9]/=[2,2,.25];obs[:,41:]/=ratio
   raw,mem=session(mode).run(None,{'obs':obs.reshape(1,-1),'memory':mem})
   a=raw[0]*ratio
  else:a=session('flat').run(None,{'obs':f})[0][0]*ratio
  if mode!='flat' and not mode.endswith('_kd1.onnx'):
   b=session(mode.split(':')[-1]).run(None,{'obs':obs.reshape(1,-1)})[0][0]
   if mode.startswith('gate'):
    slow=obs[:3,37:39].mean()<.05*cmd[0]/.086*.55
    straight=.18<cmd[0]<.51 and abs(cmd[1])<.05 and abs(cmd[2])<.10
    stable=stable+1 if straight else 0
    count=count+1 if slow and stable>30 else 0
    if count>=4 and not active:
     active=True;age=0
     if first<0:first=k;trigger_x=d.qpos[0]
    age+=1
    if not straight or age>350:active=False
    mix=np.clip(mix+(.2 if active else -.2),0,1)

   else:mix=1
   if mix:a=(a*(1-mix)+b*mix).astype(np.float32)
  if collect:records.append(np.r_[obs.flatten(),a,mix].astype('f'))
  s.apply(a);s.step(4);s.last_action[:]=a/ratio;mj.mj_forward(m,d)
  peak=max(peak,s.tilt_deg())
  wheels=d.xanchor[[s.jid[n] for n in M.WHEELS]]
  side=max(side,abs(d.qpos[1]))
  if arrival<0 and d.qpos[0]>2.41:
   arrival=k;top=int(wheels[:,2].min()>4*h/100+.055 and abs(wheels[:,1]).max()<1)
  speed=np.linalg.norm(d.qvel[:2])
  if arrival>=0 and 55<=k-arrival<=74 and speed<.08 and 2.4<d.qpos[0]<3.4:park+=1
  if end<0 and d.qpos[0]>=6.7:end=k
  if end>=0 and k-end>=75:err+=speed/26
  if peak>58 or side>1 or (end>=0 and k-end>=100):break
 return [mode,h,v,yaw,arrival,top,park,end,peak,side,err,int(top and park>=15 and end>=0 and k-end>=100 and err<.08 and peak<58 and side<1)]
w=csv.writer(sys.stdout)
w.writerow('mode h v yaw arrival top park end peak side err ok'.split())
for h in [8,10,12,14,16]:
 for yaw in [0,3,-3]:
  for v in [.34,.42]:
   w.writerow(trial(sys.argv[1],h,yaw,v));sys.stdout.flush()

