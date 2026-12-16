from smooth396 import GravityBias
from gyro391 import estimate_static_z
from heading_assist import HeadingAssist
import sys,os,itertools,multiprocessing as mp
sys.path.insert(0,'mj')
from pathlib import Path
exec(Path('conf_route.py').read_text().split(' for j,z')[0].replace('{sx} 1 {sz}','{sx} 4 {sz}').replace('profile="mixed"','rough=0,steps=4,turn=0')+"""
 # straight course, flat approaches. Four risers per flight, separate ramps.
 for base,height,angle in [(0,.12,5),(20,.14,10),(40,.16,15)]:
  for j,rise in enumerate([.01,.025,.012,.018]):box(base+1+.18*j,rise/2,.08,rise/2)
  for j in range(3):
   z=height*(j+1)/2
   for x in [base+3.15+.3*j,base+8.85-.3*j]:box(x,z,.15,z)
  box(base+6,height*2,2.1,height*2)
  for direction in [-1,1]:
   ang=np.deg2rad(angle)*direction
   box(base+14.5+direction*1.75-.05*np.sin(ang),1.75*np.tan(abs(ang))-.05*np.cos(ang),1.75/np.cos(ang),.05,ang)
"""+Path('conf_route.py').read_text().split('ang)\n for a in tree')[-1].split(' stable=')[0].replace("findall('.//velocity'):","findall('.//velocity'):").join([" for a in tree",""]).replace("with tempfile.NamedTemporaryFile(suffix='.xml') as tmp:","with tempfile.TemporaryDirectory() as work:\n  tmp=type('T',(),{'name':work+'/s.xml'})")+"""
 variant,code=divmod(h,100);profile,ctrl=divmod(code,10);age=0
 heading=np.deg2rad(yaw) if ctrl in (3,4,7,9) else 0.;ref=0.;base_y=ref_y=side_ref=0.;cmd=np.zeros(3);peak=side=0;log=[];last=0
 assist=HeadingAssist(np.deg2rad(yaw),False)
 bias=.001 if variant%2 else -.001
 rng=np.random.default_rng(15730+code+yaw)
 sigma=.002 if variant>=5 else 0.
 samples=[];warm=[]
 initial=np.random.default_rng(37700+code+yaw)
 measurement=d.qvel[3:6]+[0,0,bias]+initial.normal(0,sigma,3)
 gravity=-d.xmat[1,6:9]+initial.normal(0,.001,3)
 hist=None
 def sensed(cmd):
  nonlocal hist
  o=s.build_obs(cmd).reshape(6,57).copy()
  o[:,6:9]/=[2,2,.25]
  fr=o[0].copy()
  fr[:3]=measurement*.25
  fr[3:6]=gravity
  hist=np.tile(fr,(6,1)) if hist is None else np.vstack((fr,hist[:5]))
  return hist.copy()
 for j in range(350):
  idle=sensed(cmd)
  act,mem=policy(mode,idle,mem)
  s.apply(act*ratio);s.last_action[:]=act
  for _ in range(4):
   s.step(1);mj.mj_forward(m,d)
   measurement=d.qvel[3:6]+np.array([0,0,bias])+rng.normal(0,sigma,3)
   gravity=-d.xmat[1,6:9]+initial.normal(0,.001,3)
   warm.append((gravity[1],gravity[2],measurement[1],measurement[2]))
   if j>=150:samples.append(measurement)
 estimate=estimate_static_z(samples)
 if variant>=3:assist.bias=estimate
 for packet in warm:assist.imu(*packet)
 start_heading=np.arctan2(d.xmat[1,3],d.xmat[1,0])
 sensor=np.random.default_rng(18630+code+yaw+variant*100)
 tracker=GravityBias(gravity,estimate)
 for k in range(-50,9300):
  sec=k*.02
  goal=np.zeros(3)
  if 0<=sec<180:
   goal[0]=.40+.045*np.sin(.5*sec)
   if 24<=sec%47<39:
    phase=(sec%47-24)*np.pi*2/5
    goal[1]=.1*np.sin(phase);goal[2]=.12*np.sin(phase)
    if profile:goal[2]=.12*np.cos(phase)
   if 156<=sec<166:goal[0]=.85
   if 170<=sec<172:goal[:]=0
  cmd+=np.clip(goal-cmd,-np.array([.1,.06,.12]),[.08,.06,.12])
  obs=sensed(cmd)
  adjust=assist.command(cmd,mem[0])
  obs=obs.copy();obs[0,8]+=adjust
  act,mem=policy(mode,obs,mem)
  state=2 if abs(mem[0,1])>100 else 3 if mem[0,0]>60 else int(np.sign(mem[0,0]))
  delta=(act-obs[0,41:])*ratio
  s.apply(act*ratio);s.last_action[:]=act
  for _ in range(4):
   s.step(1);mj.mj_forward(m,d)
   gy,gz=-d.xmat[1,7],-d.xmat[1,8]
   measured=d.qvel[5]+bias+rng.normal(0,sigma)+(.001*max(sec,0.)/180 if variant in (7,8) else -.001*max(sec,0.)/180 if variant in (9,10) else 0.)
   gx,gy,gz=-d.xmat[1,6:9]+sensor.normal(0,.001,3)
   wx,wy=d.qvel[3:5]+sensor.normal(0,.002,2)
   measurement=np.array([wx,wy,measured]);gravity=np.array([gx,gy,gz])
   assist.imu(gy,gz,wy,measured)
   change,online=tracker.update((gx,gy,gz),(wx,wy,measured))
   assist.heading-=change
  assist.finish(cmd)
  heading,ref,ref_y=assist.heading,assist.ref,assist.ref_y
  side_ref=max(side_ref,abs(ref_y))
  peak=max(peak,s.tilt_deg());side=max(side,abs(d.qpos[1]))
  vel=d.xmat[1].reshape(3,3).T@d.qvel[:3]
  log.append([sec,*d.qpos[:3],*cmd,*vel[:2],d.qvel[5],state,last,s.tilt_deg(),max(abs(delta[:12]))*.25,max(abs(delta[12:]))*10,heading,ref,adjust,ref_y,np.arctan2(d.xmat[1,3],d.xmat[1,0]),*obs[0,37:41],*mem[0],online])
  last=state
  if peak>58 or side>3.5:break
 a=np.array(log)
 np.savetxt(f'shared{h}_{mode}_{yaw}.csv',a,delimiter=',',header='sec,x,y,z,vx,vy,wz,actual_x,actual_y,actual_w,state,last,tilt,leg_delta,wheel_delta,heading,ref,adjust,ref_y,true_yaw,fl,fr,rl,rr,ttl,cool,err,area,online',comments='')
 stop=max(abs(a[-50:,7:10]).mean(0))
 return [mode,h,bias,estimate,start_heading,side_ref,yaw,sec,*d.qpos[:2],peak,side,stop,int((a[:,10]!=a[:,11]).sum()),int(k==9299 and peak<58 and side<1 and stop<.08 and d.qpos[0]>59)]
""")
def policy(mode,o,m):
 if mode=='teacher':
  return session('y22_kd1.onnx').run(None,{'obs':o.reshape(1,-1),'memory':np.array([[0,0,0,-81]],'f')})[0][0],m
 a,m=session(mode+'.onnx').run(None,{'obs':o.reshape(1,-1),'memory':m})
 return a[0],m
def run(x):return trial(*x)
if __name__=='__main__':
 w=csv.writer(sys.stdout);w.writerow('model profile bias estimate start_heading ref_peak yaw sec end y peak side stop changes ok'.split())
 with mp.Pool(4) as p:
  for r in p.imap_unordered(run,itertools.product(sys.argv[1:],[709,717,909,917],[1,-1,3,-3])):w.writerow(r);sys.stdout.flush()


