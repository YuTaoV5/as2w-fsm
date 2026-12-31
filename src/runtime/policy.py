"""Sensor-only policy adapters. All public vectors are FL FR RL RR triplets, then wheels."""
import math
from dataclasses import dataclass
import numpy as np
import yaml
from net import AS,verify

CONTRACT=verify()
def cfg(path):
    return yaml.safe_load((AS/path).read_text(encoding='utf8'))
C=cfg('flat/params/deploy.yaml')
R=cfg('risev64m23000/deploy.yaml')
L=cfg('landmode2/deploy.yaml')
G=cfg('mode2glide5000/deploy.yaml')
D=cfg('dr199/deploy.yaml')
SLOTS=np.array(C['joint_ids_map'])
ORDER=np.array([0,4,8,1,5,9,2,6,10,3,7,11,12,13,14,15])
SWAP=np.array([3,4,5,0,1,2,9,10,11,6,7,8,13,12,15,14])
STAND=np.array(D['default_joint_pos'])[ORDER][:12]
TAPE=np.loadtxt(AS/'dr199/backflip-reference-policy.csv',delimiter=',')
LO=np.array(D['leg_target_low'])[ORDER[:12]]
HI=np.array(D['leg_target_high'])[ORDER[:12]]
if (not np.array_equal(SLOTS,SWAP) or not np.array_equal(SLOTS,CONTRACT['actual_runtime_flags']['joint_ids_map'])
    or TAPE.shape!=(120,16) or not np.isfinite(TAPE).all() or D['damping'][12:]!=[1.]*4):
    raise ValueError('invalid control contract')
if [r.split()[1:] for r in (AS/'unitree58_measured.map').read_text().splitlines()]!=[[str(n),'1','0'] for n in SLOTS]:
    raise ValueError('sign or slot mismatch')

def rot(q):
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
        [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
        [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
@dataclass
class Frame:
    q:np.ndarray
    dq:np.ndarray
    quat:np.ndarray
    gyro:np.ndarray
    def __post_init__(self):
        for k,n in [('q',16),('dq',16),('quat',4),('gyro',3)]:
            x=np.array(getattr(self,k),dtype=float)
            if x.shape!=(n,) or not np.isfinite(x).all():raise ValueError('invalid '+k)
            setattr(self,k,x)
        if abs(np.linalg.norm(self.quat)-1)>.025:raise ValueError('imu norm')
        self.quat/=np.linalg.norm(self.quat)
        self.g=-rot(self.quat)[2]
        self.up=-self.g[2]

@dataclass
class Plan:
    target:np.ndarray
    kp:np.ndarray
    kd:np.ndarray
    hold:object=None
    def __post_init__(self):
        for v in (self.target,self.kp,self.kd):
            if v.shape!=(16,) or not np.isfinite(v).all():raise ValueError('bad plan')
    def torque(self,x):
        e=self.target.copy()
        e[:12]-=x.q[:12]
        tau=self.kp*e-self.kd*x.dq
        tau[12:]+=self.kd[12:]*self.target[12:]
        if self.hold is not None:
            tau[12:]+=C['actions']['JointVelocityAction']['brake_hold_kp']*((self.hold-x.q[12:]+np.pi)%(2*np.pi)-np.pi)
        return tau

def stand(q=STAND,kp=200.,kd=4.,wheel=.5):
    return Plan(np.r_[q,np.zeros(4)],np.r_[np.full(12,kp),np.zeros(4)],np.r_[np.full(12,kd),np.full(4,wheel)])
def from_config(cfg,target):
    return Plan(target,np.array(cfg['stiffness'])[ORDER],np.array(cfg['damping'])[ORDER])

# 1225 trajectory stored by joint type in a historical hip frame.
# Convert only the trajectory. Both the SDK sensor and target map remain +1.
TAPE_STAND=np.loadtxt(AS/'stand_trajectory_official.csv',delimiter=',')
if TAPE_STAND.shape!=(131,12) or not np.isfinite(TAPE_STAND).all():raise ValueError('stand CSV')
FACTORY=TAPE_STAND.reshape(131,3,4).transpose(0,2,1).copy()
FACTORY[:,:,0]*=-1
FACTORY=FACTORY.reshape(131,12)
if not np.allclose(FACTORY[-1],STAND,atol=.003):raise ValueError('factory frame')
def factory_plan(start,k):
    if not 1<=k<=131:raise ValueError('factory index')
    q=start+(FACTORY[min(k,130)]-start)*min(1.,k/25.)
    return stand(q,200.,4.,.5)

class Flat:
    def __init__(self,net):
        self.net=net
        self.last=np.zeros(16,np.float32)
        self.history=None
        self.phase=0.
        self.idle=0
        self.hold=None
        cmd=C['commands']['base_velocity']
        self.dead=cmd['zero_threshold']
        self.bounds=np.array([cmd['ranges'][n] for n in ('lin_vel_x','lin_vel_y','ang_vel_z')]).T
        self.clock=C['observations']['gait_phase']['params']
        l,self.b=[C['actions'][i] for i in ('JointPositionAction','JointVelocityAction')]
        self.scale=np.array(l['scale']+self.b['scale'],np.float32)
        self.offset=np.array(l['offset']+self.b['offset'])
    def step(self,x,u):
        cmd=np.clip(u,*self.bounds)
        if np.linalg.norm(cmd)<=self.dead: cmd.fill(0)
        m=rot(x.quat);yaw=math.atan2(m[1,0],m[0,0])
        vx,vy,wz=cmd
        g=self.clock
        if self.history is None:self.heading=yaw
        else:
            self.heading+=wz*.02
            speed=max(math.hypot(vx-wz*b,vy+wz*a) for a,b in g['foot_xy'])
            self.phase=(self.phase+.02*max(1.,speed/g['ref_speed'])/g['period'])%1.
        limit=C['observations']['heading_error']['params']['max_error']
        err=np.clip((self.heading-yaw+np.pi)%(2*np.pi)-np.pi,-limit,limit)
        self.heading=yaw+err
        clock=[0.,0.] if abs(vy)<=np.float32(g['drivable_max_lin_vel_y']) and abs(wz)<=np.float32(g['drivable_max_ang_vel_z']) else [math.sin(2*np.pi*self.phase),math.cos(2*np.pi*self.phase)]
        # Native H3D observation only. No external yaw correction.
        vals=[x.gyro,x.g,cmd,x.q[:12]-C['default_joint_pos'][:12],x.dq,self.last,[err],clock]
        if self.history is None:self.history=[np.tile(np.float32(v),(10,1)) for v in vals]
        else:
            for h,v in zip(self.history,vals):h[:-1]=h[1:].copy();h[-1]=v
        self.obs=np.concatenate([h.ravel() for h in self.history])
        self.last=self.net(self.obs)
        target=self.offset+self.scale*self.last
        b=self.b
        idle=abs(vx)<=np.float32(b['brake_max_forward'])
        self.idle=self.idle+1 if idle else 0
        wide=self.hold is not None or self.idle*.02>=b['brake_after_s']-.01
        thresh=b['brake_below_speed']*(b['brake_release_ratio'] if wide else 1.)
        if idle and b['zero_when_command_zero'] and max(abs(x.dq[12:]))<thresh:
            target[12:]=0
            if self.hold is None:self.hold=x.q[12:].copy()
        else:self.hold=None
        return Plan(target,np.array(C['stiffness'])[SLOTS],np.array(C['damping'])[SLOTS],self.hold)

TASK=rot(np.array([.7058267388612773,4.936907467804278e-5,.7083845070661923,4.919081746296822e-5]))
CENTER=np.array(L['observation_joint_center_policy_rad'])
BIAS=np.array(L['default_joint_pos'])[ORDER][SWAP][:12]
class Mode2:
    def __init__(self,net,key):
        self.key,self.net=key,net
        self.prev=np.zeros(16,np.float32)
        self.hist=None
        self.level=self.fall=self.k=0
        self.latched=False
        self.seeded=False
    def seed_land(self,last):
        if self.key!='land' or self.k or self.seeded:raise ValueError('LAND history lifecycle')
        a=last.target[SWAP]
        h=np.r_[(a[:12]-BIAS)/L['leg_scale'],a[12:]/L['wheel_scale']]
        self.prev=np.clip(h,-L['action_clip'],L['action_clip']).astype(np.float32)
        self.seeded=True
    def step(self,x,cmd):
        if self.key=='land' and not self.seeded:raise ValueError('LAND missing last target')
        q=x.q[SWAP][:12]
        dq=x.dq[SWAP]
        if self.key=='glide':
            obs=np.float32(np.r_[TASK.T@x.gyro*.25,TASK.T@x.g,q-CENTER,.05*dq,self.prev])
            if self.hist is None:self.hist=np.tile(obs,(10,1))
            else:self.hist[:-1]=self.hist[1:].copy();self.hist[-1]=obs
            # Joystick intent only. Excludes external parking, heading and hand control.
            drive=np.clip(cmd,[-G['vx_limit'],0,-G['wz_limit']],[G['vx_limit'],0,G['wz_limit']])
            action=self.net(obs,self.hist,drive).copy()
            action[G['masked_action_indices']]=0
            action[12:]=np.clip(action[12:],-G['wheel_action_clip'],G['wheel_action_clip'])
            bias=np.array(G['default_joint_pos'])[ORDER][SWAP][:12]
            c=G
        else:
            c=R if self.key=='rise' else L
            parent=np.array([0.,.65,-1.3]*4)
            obs=np.clip(np.r_[.25*x.gyro,x.g,[0]*3,q-parent,.05*dq,self.prev],-100,100)
            if self.key=='land':obs[9:21]-=CENTER-parent
            action=np.clip(self.net(obs),-100.,100.)
            if self.key=='rise':
                action[R['masked_action_indices']]=0
                if self.k*.02>=R['posture_guard_delay_s'] and (x.g[0]>R['reared_gravity_x'] or abs(x.g[1])>R['max_roll_gravity_y']):raise ValueError('rise posture')
            else:
                self.level=self.level+1 if x.g[2]<=L['landed_gravity_z'] else 0
                self.latched|=self.level>=L['landed_dwell_frames']
                if not self.latched:action[12:14]=np.clip(action[12:14],-L['front_raw_clip'],L['front_raw_clip'])
                self.fall=self.fall+1 if x.g[2]>.5 or abs(x.g[1])>.6 else 0
                if self.fall>=10:raise ValueError('land posture')
            bias=BIAS
        self.k+=1
        self.prev=action.copy()
        return from_config(c,np.r_[bias+c['leg_scale']*action[:12],np.clip(c['wheel_scale']*action[12:],-c['wheel_target_clip'],c['wheel_target_clip'])][SWAP])

class Flip:
    def __init__(self,net):
        self.net=net
        self.k=0
        self.last=np.zeros(16,np.float32)
    def step(self,x):
        k=self.k
        self.k+=1
        if k>=60:
            if k==60:
                if x.up<.97:raise ValueError('DR199 landing entry')
                self.start=self.prev=x.q[:12].copy()
            if x.up<.9:raise ValueError('DR199 landing tilt')
            smooth=lambda t:t**3*(10-15*t+6*t*t)
            f=smooth(min(1.,(k-60)/40))
            u=smooth(min(1.,max(0.,(k-160)/25)))
            q=self.start+(STAND-self.start)*f
            self.prev=np.clip(self.prev+np.clip(q-self.prev,-.16,.16),LO+.008,HI-.008)
            return stand(self.prev,200-145*u,4-2*u)
        a=k/(len(TAPE)-1)
        obs=np.r_[x.gyro*.25,x.g,a,np.sin(2*np.pi*a),np.cos(2*np.pi*a),x.q[:12]-STAND,np.zeros(4),x.dq*.05,self.last]
        self.last=np.clip(self.net(obs),-100,100)
        scale=np.array([D['hip_scale'],D['leg_scale'],D['leg_scale']]*4+[D['wheel_scale']]*4)
        cap=np.array([D['residual_clip_leg']]*12+[D['residual_clip_wheel']]*4)
        v=TAPE[k]+np.clip(scale*self.last,-cap,cap)
        v[:12]=np.clip(v[:12],LO+.008,HI-.008)
        v[12:]=np.clip(v[12:],-65.,65.)
        return from_config(D,v)
