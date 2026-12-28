"""Isaac Lab GPU PhysX collection and paired holdout, all targets in student units."""
import os,sys,math,itertools
import warp as wp
wp.config.enable_backward=False
import robot_lab.tasks
from isaaclab_rl.entrypoints import simple_agents as app
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.assets import AssetBaseCfg
import isaaclab.sim as sim
from i01 import UnifiedCfg
from models import *
from dataclasses import dataclass,asdict
@dataclass
class Lane:
    name:str
    y:float=0.
    angle:float=0.
    h:float=0.
    start:float=0.
    end:float=0.
    exit:float=0.
    def info(self):return asdict(self)
lanes=[Lane('flat')]
for a in [10,15,20,-10,-15,-20]:
    rise=3*math.tan(math.radians(a))
    lanes.append(Lane(f'ramp{a:+}',0,a,0,.25+max(0,-rise),.25+max(0,rise),4.6))
for h in [10,15,18,20,-10,-15,-18,-20]:
    lanes.append(Lane(f'stair{h:+}',0,0,h/100,max(0,-h/20),max(0,h/20),2.8))
for i,l in enumerate(lanes):
    if i:l.y=(i if i<=7 else i-15)*5.
def course(cfg):
    cfg.scene.env_spacing=76.
    cfg.rewards={}
    idx=0
    def box(center,size,tilt=0.):
        nonlocal idx
        idx+=1
        name=f'box{idx}'
        spawn=sim.CuboidCfg(size=tuple(float(v) for v in size),collision_props=sim.CollisionPropertiesCfg(collision_enabled=True))
        a=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/'+name,spawn=spawn,init_state=AssetBaseCfg.InitialStateCfg(
            pos=tuple(float(v) for v in center),rot=(0.,-math.sin(tilt/2),0.,math.cos(tilt/2))))
        setattr(cfg.scene,name,a)
    for l in lanes[1:]:
        def slab(x1,x2,h):
            box(((x1+x2)*.5,l.y,h*.5),(x2-x1,4.,h))
        if l.angle:
            angle=math.radians(l.angle)
            slab(-4.,1.3,l.start);slab(4.3,12.,l.end)
            box((2.8+.06*math.sin(angle),l.y,(l.start+l.end)*.5-.06*math.cos(angle)),(3./math.cos(angle),4.,.12),angle)
        else:
            for i in range(5):
                x=1.3+.3*i
                if l.h>0:slab(x,x+.3 if i!=4 else 12.,(i+1)*l.h)
                else:slab(x-.3 if i else -4.,x,(5-i)*(-l.h))
    assert idx==58
def launch(n,fn):
    task='AS2W-HIM-P9500-D01-v0'
    app.gym.register(id=task,entry_point=ManagerBasedRLEnv,disable_env_checker=True,kwargs={'env_cfg_entry_point':UnifiedCfg})
    args=app._parse_args(['--task',task,'--num_envs',str(n),'--device',F['device'],'physics='+F['engine']],'zero')
    cfg,_=app.resolve_task_config(task,'')
    app.apply_env_overrides(args,cfg)
    cfg.seed=9301;args.device=cfg.sim.device;args.visualizer=[]
    course(cfg)
    assert type(cfg.sim.physics).__name__=='PhysxCfg' and not cfg.sim.use_newton_actuators and cfg.sim.dt==.005
    with app.launch_simulation(cfg,args):
        env=app.gym.make(task,cfg=cfg)
        try:fn(env.unwrapped)
        finally:env.close()
def gpu(x):return torch.as_tensor(x,device=F['device'],dtype=torch.float32)
def check(e):
    r=e.scene['robot'];d=r.data;j=e.i01_j
    scene=e.sim.stage.GetPrimAtPath(e.cfg.sim.physics_prim_path)
    assert scene.GetAttribute('physxScene:enableGPUDynamics').Get() is True and scene.GetAttribute('physxScene:broadphaseType').Get()=='GPU'
    assert type(r).__module__.startswith('isaaclab_physx') and str(d.joint_pos.torch.device)=='cuda:0'
    for a,b in [(d.joint_stiffness.torch,[55]*12+[0]*4),(d.joint_damping.torch,[2]*16),(d.default_joint_pos.torch,F['q0'])]:
        torch.testing.assert_close(a[:,j],gpu(b).expand(e.num_envs,-1))
    assert [r.joint_names[i] for i in j]==U['order'] and e.step_dt==.02
    assert torch.allclose(d.body_mass.torch.sum(1),gpu(26.).expand(e.num_envs))
    from pxr import Usd,UsdPhysics
    wheel={n:[] for n in U['order'][12:]}
    root=e.sim.stage.GetPrimAtPath('/World/envs/env_0/Robot')
    for p in Usd.PrimRange(root,Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            for n in wheel:
                if n in str(p.GetPath()).split('/'):
                    wheel[n].append(str(p.GetTypeName())+':'+str(p.GetAttribute('physics:approximation').Get()))
    assert all(v==['Mesh:convexHull'] for v in wheel.values())
    print('GPU_PHYSX',e.num_envs,wheel,flush=True)
prefix=[[0.,0.,0.],[.3,0.,0.],[-.3,0.,0.],[0.,.15,0.],[0.,0.,.4],[.2,0.,-.3]]
cases=list(itertools.product([-.8,0.,.8],[-.4,0.,.4],[-1.,0.,1.]))
NE=len(prefix)*len(cases)+8*(len(lanes)-1)
def schedule(n,seed,steps,test):
    rng=np.random.default_rng(seed)
    cmds=np.zeros((steps+1,n,3),np.float32)
    if test:
        assert n>=NE
        ids=np.r_[np.zeros(162,int),np.repeat(np.arange(1,15),8),np.zeros(n-NE,int)]
        cmds[:50,:162]=np.tile(prefix,(27,1))
        cmds[50:550,:162]=np.repeat(cases,6,axis=0)
        cmds[50:,162:NE,0]=.60
    else:
        ids=rng.integers(1,15,n);ids[:n//2]=0
        for t in range(25,steps,112):
            z=rng.uniform(-1,1,(n,3))
            z=np.sign(z)*(.20+.80*np.abs(z))*np.array([.80,.40,1.])
            m=rng.choice(8,n,p=[.10,.15,.13,.13,.28,.07,.06,.08])
            z*=np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1],[1,0,1],[1,1,0],[0,1,1],[1,1,1]])[m]
            cmds[t:t+112]=z
        cmds[:,ids>0]=0
        cmds[30:,ids>0,0]=rng.uniform(.38,.80,(ids>0).sum())
    pose=np.zeros((n,7),np.float32)
    pose[:,6]=1
    for i,k in enumerate(ids):
        l=lanes[k]
        jitter=(np.random.default_rng(85100+(i-162)%8) if test else rng).uniform(-1,1,3) if k else [0,0,0]
        yaw=jitter[2]*math.radians(3 if test else 5)
        pose[i]=[.08*jitter[0],l.y+.04*jitter[1],.45+l.start,0,0,math.sin(yaw/2),math.cos(yaw/2)]
    return ids,gpu(pose),gpu(cmds)
class Oracle:
    def __init__(self,n):
        self.m=Teacher().cuda().eval()
        self.last=torch.zeros((n,16),device='cuda')
        self.clock=self.last[:,0].clone()
        self.hist=None
        self.g=V['observations']['gait_phase']['params']
        self.xy=gpu(self.g['foot_xy'])
        self.tq=gpu(V['default_joint_pos'])
        self.sq=gpu(F['q0'])
        a,b=V['actions'].values()
        assert [k.replace('_wheel_joint','_foot').removesuffix('_joint') for k in a['joint_names']+b['joint_names']]==U['order']
        self.scale=gpu(a['scale']+b['scale'])
        self.lo,self.hi=gpu(a['clip']+b['clip']).unbind(1)
        self.kp,self.kd=[gpu([V[k][i] for i in V['joint_ids_map']]) for k in ['stiffness','damping']]
        self.cmdscale=gpu(U['cmd_scale'])
        self.lscale=gpu(U['leg_scale'])
        self.tick=0
    def label(self,x,reset):
        f=x[:,:57]
        q=f[:,9:25]+self.sq
        dq=f[:,25:41]/.05
        cmd=f[:,6:9]/self.cmdscale
        vx,vy,wz=cmd.unbind(1)
        speed=torch.hypot(vx[:,None]-wz[:,None]*self.xy[:,1],vy[:,None]+wz[:,None]*self.xy[:,0]).amax(1)
        self.clock=torch.where(reset,0.,(self.clock+.02*(speed/self.g['ref_speed']).clamp_min(1.)/self.g['period'])%1.)
        drive=(vy.abs()<=self.g['drivable_max_lin_vel_y'])&(wz.abs()<=self.g['drivable_max_ang_vel_z'])
        sc=torch.stack([torch.sin(math.tau*self.clock),torch.cos(math.tau*self.clock)],1)*(~drive[:,None])
        parts=[f[:,:3]*4,f[:,3:6],cmd,q[:,:12]-self.tq[:12],dq,torch.where(reset[:,None],0.,self.last),vx[:,None]*0.,sc]
        if self.hist is None:self.hist=[z[:,None].repeat(1,10,1) for z in parts]
        else:self.hist=[torch.where(reset[:,None,None],z[:,None],torch.cat([h[:,1:],z[:,None]],1)) for z,h in zip(parts,self.hist)]
        self.last=self.m(torch.cat([h.flatten(1) for h in self.hist],1))
        target=(self.tq+self.scale*self.last).clip(self.lo,self.hi)
        # Convert at the same measured state. No conversion runs on the student at inference.
        tau=(target[:,:12]-q[:,:12])*self.kp[:12]-self.kd[:12]*dq[:,:12]
        tq=q[:,:12]+(tau+U['kd_leg']*dq[:,:12])/U['kp_leg']
        tw=self.kd[12:]*(target[:,12:]-dq[:,12:])
        w=dq[:,12:]+tw/U['kd_wheel']
        label=torch.cat([(tq-self.sq[:12])/self.lscale,w/U['vel_scale']],1)
        if self.tick<16:
            torch.testing.assert_close((self.sq[:12]+label[:,:12]*self.lscale-q[:,:12])*55-2*dq[:,:12],tau,rtol=2e-5,atol=3e-5)
            torch.testing.assert_close(2*(label[:,12:]*10-dq[:,12:]),tw,rtol=2e-5,atol=3e-5)
        self.tick+=1
        return label
def latest(o):
    return o['policy'].view(-1,6,57).flip(1).reshape(-1,342)
def setup(e,seed,steps,test):
    n=e.num_envs
    ids,pose,cmds=schedule(n,seed,steps,test)
    r=e.scene['robot'];d=r.data;term=e.command_manager.get_term('base_velocity')
    term.fixed=cmds[0]
    d.default_root_pose.torch[:]=pose
    x=latest(e.reset()[0])
    orig=e.scene.env_origins.clone()
    torch.testing.assert_close(d.root_link_pos_w.torch-orig,pose[:,:3],atol=2e-4,rtol=0)
    torch.testing.assert_close(x,x[:,:57].repeat(1,6))
    return ids,cmds,term,d,x,orig
def step(e,term,cmds,t,x,act):
    term.fixed=cmds[t+1]
    a=act.clip(-U['actor_clip'],U['actor_clip'])
    obs,_,done,time,_=e.step(a)
    y=latest(obs)
    assert not time.any() and torch.isfinite(y).all() and torch.isfinite(a).all()
    if t<12:
        live=~done
        torch.testing.assert_close(y[live,41:57],a[live])
        torch.testing.assert_close(y[live,57:],x[live,:-57])
        torch.testing.assert_close(y[:,6:9],cmds[t+1]*gpu(U['cmd_scale']))
        d=e.scene['robot'].data;j=e.i01_j
        torch.testing.assert_close(d.joint_pos_target.torch[live][:,j[:12]],gpu(F['q0'][:12])+.25*a[live,:12])
        torch.testing.assert_close(d.joint_vel_target.torch[live][:,j[12:]],10*a[live,12:])
    return y,done.clone()
@torch.no_grad()
def dry(e):
    check(e)
    ids,cmds,term,d,x,o=setup(e,2,90,True)
    oracle=Oracle(len(x));reset=torch.ones(len(x),device=e.device,dtype=torch.bool)
    for t in range(90):
        y=oracle.label(x,reset)
        x,reset=step(e,term,cmds,t,x,y)
    print('SMOKE',x.shape,float(x.abs().max()),float(y.abs().max()),flush=True)
if __name__=='__main__':launch(NE,dry)
