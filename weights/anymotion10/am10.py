"""AS2-W AnyMotion trajectory adapter for host integration and file replay only.
No SDK, network, DDS command builder or publisher. Output vectors are diagnostics.
"""
import hashlib
import json
from pathlib import Path
import numpy as np
import onnxruntime as ort
import yaml

ROOT = Path(__file__).resolve().parent
IDS = (94,95,96,97,98,100,101,102,103,104)
MANIFEST = "bf4167d43c50637e5d6252dca401973ecc0a1ccb72b9d6bed757e607ad25742a"
CONTRACT = "606f10b2512a40855d8e895ad7579208a9a5f4d196e32b931bc618267bea4bc3"
SLOTS = np.array([3,4,5,13,0,1,2,12,9,10,11,15,6,7,8,14])
HOLD = dict(sim_only=True,hardware_enabled=False,promotable=False,release_status='HOLD')

def require(ok, label):
    if not ok:
        raise ValueError(label)

def checked(path, digest):
    require(path.resolve().is_relative_to(ROOT) and path.is_file() and not path.is_symlink(),str(path))
    data=path.read_bytes()
    require(hashlib.sha256(data).hexdigest()==digest,'SHA256 mismatch '+str(path))
    return data

def held(obj):
    require(all(obj.get(k)==v and type(obj.get(k)) is type(v) for k,v in HOLD.items()),"Invalid release status")

def inventory():
    index=json.loads(checked(ROOT/'manifest.json',MANIFEST))
    contract=json.loads(checked(ROOT/'contract.json',CONTRACT))
    held(contract)
    held(index)
    spec=json.loads(checked(ROOT/'config/release_v010.json',contract['release_sha256']))
    bank=json.loads(checked(ROOT/'evidence/source_bank.json',contract['source_manifest_sha256']))
    require(bank['scope']=='SIM_ONLY' and bank['promotable'] is False,'Bank status')
    for group in (bank['policies'],index['models']):
        require(tuple(m['clip'] for m in group)==IDS,'Incomplete or reordered bank')
    require(len({m['sha'] for m in bank['policies']})==10,'Duplicate actor')
    text=checked(ROOT/'config/unitree58_measured.map',contract['map_sha256']).decode('ascii')
    axes={}
    for line in text.splitlines():
        name,slot,sign,zero=line.split()
        require(int(sign)==1 and float(zero)==0 and name not in axes,'Map sign/zero')
        axes[name]=int(slot)
    require(len(axes)==16 and [axes[n] for n in contract['deploy_order']]==SLOTS.tolist(),'DDS map')
    for field in ('dds_state_sign','dds_command_sign'):
        require(contract[field]==[1]*16,field)
    require(contract['dds_slot_by_policy_index']==SLOTS.tolist(),'Slots')
    return contract,spec,{r['clip']:(r,m) for r,m in zip(index['models'],bank['policies'])}

def rotation(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])

def smooth(x):
    t=min(max(x,0.),1.)
    return t*t*(3-2*t)

def raw(v):
    out=np.empty(16)
    out[SLOTS]=v
    return out

def state_from_record(record, *, base_height_m):
    """Adapt a decoded HG LowState-like record. Height needs an independent aligned source."""
    motors=record.motor_state
    require(len(motors)>=16,'Insufficient motor states')
    imu=record.imu_state
    require(len(imu.quaternion)==4 and len(imu.gyroscope)==3,'Invalid IMU')
    values=np.array([motors[j].q for j in range(16)]+[motors[j].dq for j in range(16)]
                    +list(imu.quaternion)+list(imu.gyroscope)+[base_height_m],dtype=float)
    require(values.shape==(40,) and np.isfinite(values).all(),'Missing state or height')
    require(abs(np.linalg.norm(values[32:36])-1.)<1e-5,'Quaternion')
    return values

class Motion:
    """One instance per trial starting after settle. No restart or fallback inside a clip."""
    def __init__(self,k):
        contract,spec,models=inventory()
        require(type(k) is int and k in IDS,"Unknown clip")
        info,m=models[k]
        held(info)
        self.info=info
        directory=ROOT/info['folder']
        cfg=yaml.safe_load(checked(directory/'deploy.yaml',info['deploy_sha256']))
        self.cfg=cfg
        held(cfg)
        require(cfg['policy_id']==m['policy_id']==info['policy_id'] and cfg['clip_id']==k and
                cfg['motion']==m['name']==list(spec['reference']['clips'])[k-1],"Clip identity")
        require(m['sim_only'] and not m['promotable'] and m['parent']==contract['parent_onnx_sha256'],"Parent")
        selected=json.loads((directory/'selected.json').read_bytes())
        require(set(selected)=={'clip','name','policy_id','sha','epoch','parent','reference','sim_only','promotable'}
                and all(m[key]==v for key,v in selected.items()),"Selection record")
        for key in ('timing','action','termination'):
            require(cfg[key]==spec[key],key)
        for key in ('dds_slot_by_policy_index','dds_state_sign','dds_command_sign','actual_runtime_flags','map_sha256'):
            require(cfg[key]==contract[key],key)
        require(cfg['joint_names']==contract['deploy_order'] and cfg['zero_dds']==[0]*16,'Joint order')
        require(cfg['reference_sha256']==m['reference'] and cfg['model_sha256']==m['sha'],"Asset binding")
        n=spec['reference']['clips'][m['name']]['frames']
        require(cfg['reference_frames']==n and cfg['policy_ticks']==n-1,"Frame count")
        self.n=n-1
        ref=checked(directory/cfg['reference'],m['reference'])
        self.ref=np.frombuffer(ref,dtype='<f4').reshape(n,515).astype(np.float64)
        require(np.isfinite(self.ref).all(),"Reference")
        q=self.ref[:,473:477]
        norms=np.linalg.norm(q,axis=1)
        require(np.all(np.abs(norms-1)<.001),'Reference quaternion')
        self.rot=np.stack([rotation(x) for x in q/norms[:,None]])
        options=ort.SessionOptions()
        options.intra_op_num_threads=options.inter_op_num_threads=1
        options.execution_mode=ort.ExecutionMode.ORT_SEQUENTIAL
        options.log_severity_level=3
        self.session=ort.InferenceSession(checked(directory/cfg['model'],m['sha']),options,providers=['CPUExecutionProvider'])
        for nodes,key in ((self.session.get_inputs(),'inputs'),(self.session.get_outputs(),'outputs')):
            require(all(x.type=='tensor(float)' for x in nodes) and
                    {x.name:x.shape for x in nodes}==cfg[key],"Model interface")
        act=cfg['action']
        self.q0,self.scale,self.kp,self.kd,self.limit,self.speed=[
            np.array(act[key],float) for key in ('default_q','action_scale','kp','kd','effort_limit','joint_velocity_limit')]
        self.wheels=np.array([n in cfg['velocity_joints'] for n in spec['joints']['names']])
        self.hips=np.array([n.endswith('_hip') for n in cfg['joint_names']])
        self.cap=np.array([np.inf if v is None else v for v in act['velocity_limit']])
        self.slope=1-act['motor_knee']
        require(act['pmsm_clip'] and self.slope>0,"PMSM")
        self.t=contract['transition']
        self.stand,self.sk,self.sd=[np.array(self.t[s]) for s in ('stand','stand_kp','stand_kd')]
        self.pre,self.ret=self.t['prepare_ticks'],self.t['return_ticks']
        self.dec=cfg['timing']['decimation']
        self.steps=(self.pre+self.n+self.ret)*self.dec
        self.i=0
        self.prev=np.zeros(16)
        self.history=None
        self.failed=False

    def _track(self,f,q,dq,R,omega,z):
        if f==0:
            delta=R@self.rot[0].T
            yaw=np.arctan2(delta[1,0]-delta[0,1],delta[0,0]+delta[1,1])
            c,s=np.cos(yaw),np.sin(yaw)
            self.aligned=np.array([[c,-s,0],[s,c,0],[0,0,1.]])@self.rot
        ref=self.aligned[f]
        rel=R.T@ref
        if f:
            guard=self.cfg['termination']
            require(abs(z-self.ref[f,472])<=guard['height_m'],'Height guard')
            require(abs(ref[2,2]-R[2,2])<=guard['tilt'],'Tilt guard')
            angle=np.arccos(np.clip((np.trace(rel)-1)/2,-1+1e-6,1-1e-6))
            require(guard['ori_rad']<=0 or angle<=guard['ori_rad'],'Orientation guard')
        if f==self.n:
            return
        q=q.copy()
        q[self.wheels]=0.
        obs=np.concatenate([q-self.q0,dq,omega,-R[2],self.prev,rel[:,:2].reshape(6)])
        self.history=(np.repeat(obs[None],10,axis=0) if f==0 else
                      np.concatenate([self.history[1:],obs[None]]))
        action=self.session.run(['action'],dict(obs_hist=self.history.astype('f')[None],
                                               goal=self.ref[f:f+1,:470].astype('f')))[0][0]
        require(np.isfinite(action).all(),'Nonfinite action')
        self.prev=action.astype(float)
        y=self.prev*self.scale
        self.des=np.where(self.wheels,np.clip(y,-self.cap,self.cap),self.q0+y)

    def _frame(self,tick,q,dq,R,gyro,z):
        t=self.t
        if tick<self.pre:
            self.phase=0
            if tick==0:
                self.start=q.copy()
                self.init=self.ref[0,483:499].copy()
                self.start[self.wheels]=self.init[self.wheels]=0.
            if tick: require(R[2,2]>=.9,'Prepare guard')
            j=tick+1
            self.des=self.start+smooth(j/t['prepare_blend_ticks'])*(self.init-self.start)
            return min(1.,(self.pre-j)/t['prepare_gain_ticks'])
        f=tick-self.pre
        if f==0:require(R[2,2]>=.9,'Prepare guard')
        if f<=self.n:
            self._track(f,q,dq,R,gyro,z)
        if f<self.n:
            self.phase=1
            return 0.
        self.phase=2
        j=f-self.n+1
        if j==1:self.last=self.des.copy()
        else:require(R[2,2]>=.8,'Return guard')
        mid=t['return_blend_ticks']
        self.des=self.last+smooth(j/mid)*(self.stand-self.last)
        self.des[self.wheels]=self.last[self.wheels]*max(0.,1-j/t['wheel_stop_ticks'])
        if j==mid:
            bound=np.abs(self.stand[self.hips])
            self.offset=.5*np.clip(self.stand[self.hips]-q[self.hips],-bound,bound)
        if mid<=j<mid+t['hip_pulse_ticks']:
            self.des[self.hips]+=self.offset*np.sin(np.pi*(j-mid)/t['hip_pulse_ticks'])**2
        return min(1.,j/t['stand_gain_ticks'])

    def sample(self,i,state):
        """One ordered 5 ms offline snapshot. Returns target, kp, kd in DDS slot order."""
        require(not self.failed,'Trial invalidated')
        self.failed=True
        require(i==self.i and i<self.steps,'Missing, repeated or extra sample')
        x=np.asarray(state,dtype=np.float64)
        require(x.shape==(40,) and np.isfinite(x).all(),'State shape/finite')
        require(abs(np.linalg.norm(x[32:36])-1.)<1e-5,'Quaternion')
        q=x[:16][SLOTS]
        dq=x[16:32][SLOTS]
        if i%self.dec==0:
            b=self._frame(i//self.dec,q,dq,rotation(x[32:36]),x[36:39],x[39])
            self.k=self.kp+b*(self.sk-self.kp)
            self.d=self.kd+b*(self.sd-self.kd)
        bounds=[]
        for sign in (-1.,1.):
            tau=self.limit*np.clip((sign-dq/self.speed)/self.slope,-1.,1.)
            bounds.append(np.where(self.wheels,dq+tau/np.maximum(self.d,1e-6),
                                   q+(tau+self.d*dq)/np.maximum(self.k,1e-6)))
        out=np.stack([raw(np.clip(self.des,*bounds)),raw(self.k),raw(self.d)])
        require(np.isfinite(out).all(),'Nonfinite output')
        self.i+=1
        self.failed=False
        return out
