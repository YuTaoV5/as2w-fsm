import sys,os,itertools,multiprocessing as mp
sys.path.insert(0,'mj')
from pathlib import Path
exec(Path('conf_route.py').read_text().split(' for j,z')[0].replace('{sx} 1 {sz}','{sx} 4 {sz}').replace('profile="mixed"','rough=0,steps=4,turn=0')+"""
 if rough:
  for j,z in enumerate([.007,.014,.006,.018,.011,.005]):box(.42+.083*j,z/2,.0415,z/2)
 for j in range(steps):
  half=.15 if j<steps-1 else 6.
  z=(j+1)*h/200
  box(1.3+.3*j+half,z,half,z)
"""+Path('conf_route.py').read_text().split('ang)\n for a in tree')[-1].split(' stable=')[0].replace("findall('.//velocity'):","findall('.//velocity'):").join([" for a in tree",""]).replace("with tempfile.NamedTemporaryFile(suffix='.xml') as tmp:","with tempfile.TemporaryDirectory() as work:\n  tmp=type('T',(),{'name':work+'/s.xml'})")+"""
 far=0;climbPeak=0;approach=[];entry=-1;startX=0.;finishX=0.;origin=None;drift=0;rates=[];history=[];old=0;early=0;begin=9999;angles=[];logs=[];prev=0;peak=0;top=-1;side=0;edge=1.3+.3*(steps-1)
 for k in range(-50,750):
  prev+=np.clip((v if 0<=k<650 else 0)-prev,-.1,.08)
  if begin==9999 and mem[0,0]>0 and obs[0,3]<-.12:begin=k+1
  cmd=np.array([prev,0.,turn if begin<=k<begin+65 else 0.])
  obs=s.build_obs(cmd).reshape(6,57);obs[:,6:9]/=[2,2,.25]
  if d.qpos[0]<.85 and mem[0,0]>0:early+=1
  act,mem=policy(mode,obs,mem)
  state=2 if abs(mem[0,1])>100 else 3 if mem[0,0]>60 else int(np.sign(mem[0,0]))
  if origin is None and state==1:origin=d.qpos[1]
  if origin is not None and top<0:drift=max(drift,abs(d.qpos[1]-origin))

  jump=(act-obs[0,41:])*ratio
  before=d.actuator_force.copy()
  if .45<=d.qpos[0]<.8:approach.append(d.qvel[0])
  if entry<0 and d.qpos[0]>=.8:entry=k;startX=d.qpos[0]
  pose=d.qpos.copy()
  angles.append(np.arctan2(d.xmat[1,3],d.xmat[1,0]))
  logs.append(np.r_[k,*d.qpos[:3],*mem,*obs[0]])
  s.apply(act*ratio);s.step(4);s.last_action[:]=act;mj.mj_forward(m,d)
  if begin<=k<begin+65:rates.append((state,d.qvel[5]))
  peak=max(peak,s.tilt_deg());side=max(side,abs(d.qpos[1]*np.cos(2*t)-d.qpos[0]*np.sin(2*t)))
  history.append([k,state,old,pose[0],pose[1],angles[-1],obs[0,37],obs[0,38],max(abs(jump[:12]))*.25,max(abs(jump[12:]))*10,max(abs(d.actuator_force-before)),s.tilt_deg(),max(abs(d.actuator_force))])
  old=state
  wheels=d.xanchor[[s.jid[n] for n in M.WHEELS]]
  far=max(far,d.qpos[0]);climbPeak=max(climbPeak,wheels[:,2].min())
  if top<0 and wheels[:,0].min()>edge and wheels[:,2].min()>steps*h/100+.06:top=k;finishX=d.qpos[0]
  if peak>58 or top>=0 and k>top+85:break
 t=np.array(logs)
 if os.getenv('SAVE'):np.save('_'.join(map(str,[mode,h,yaw,v,start,rough,steps])),t)
 a=np.array(history)
 changes=np.where(a[:,1]!=a[:,2])[0]
 windows=np.unique(np.concatenate([np.arange(max(0,j-5),min(len(a),j+11)) for j in changes])) if len(changes) else []
 if len(changes):
  np.savetxt('grid441/'+str(steps)+'_'+str(v)+'_'+mode+'_'+str(h)+'_'+str(yaw)+'_'+str(rough)+'_'+str(turn)+'_post.csv',a[windows],delimiter=',',header='frame,state,prior,x,y,yaw,fl,fr,leg_rad,wheel_rad_s,torque_change,tilt_deg,torque_abs',comments='')
 maxima=a[changes,8:11].max(0) if len(changes) else [0]*3
 cause='fall' if peak>58 else 'no_top' if top<0 else 'side' if side>=1 else 'exit' if mem[0,0]!=0 else 'progress' if d.qpos[0]<=edge+.6 or k<=top+85 else 'pass'
 valid=len(rates)==65 and all(q[0]==1 for q in rates)
 response=np.mean([q[1] for q in rates]) if rates else float('nan')
 return [far,climbPeak,np.mean(approach) if approach else np.nan,(finishX-startX)/(.02*(top-entry+1)) if top>=entry>=0 else np.nan,entry,mode,h,drift,int(valid),response,int(valid and turn!=0 and .7<=response/turn<=1.3),cause,len(changes),*maxima,early,turn,np.unwrap(angles)[min(begin+115,len(angles)-1)]-angles[begin+50] if len(angles)>begin+50 else 0,sum(t[begin+50:begin+115,4]>0),yaw,v,start,rough,steps,top,peak,side,d.qpos[0],*mem[0],int(top>=0 and k>top+85 and d.qpos[0]>edge+.6 and peak<58 and side<1 and mem[0,0]==0)]
""")
def policy(mode,o,m):
 if mode=='teacher':
  return session('y22_kd1.onnx').run(None,{'obs':o.reshape(1,-1),'memory':np.array([[0,0,0,-81]],'f')})[0][0],m
 a,m=session(mode+'.onnx').run(None,{'obs':o.reshape(1,-1),'memory':m})
 return a[0],m
def run(x):return trial(*x)
if __name__=='__main__':
 w=csv.writer(sys.stdout);w.writerow('far height approach climb entry model h stairs_dy full_window mean_w rate_ok cause changes leg wheel torque early turn angle active yaw v start rough steps top peak side end timer age count aux ok'.split())
 with mp.Pool(4) as p:
  for r in p.imap(run,itertools.product(sys.argv[1:],[14,18,20],[0,10,-10,15,-15],[.85,1.],[0],[0,1],[4,8],[0])):w.writerow(r);sys.stdout.flush()



