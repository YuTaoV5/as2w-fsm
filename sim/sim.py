"""Independent offline integration test on wide.xml. No DDS."""
import json,sys
import mujoco as mj
from net import ROOT,load
from policy import Frame,LO,HI,STAND,np
from fsm import Machine,A,B,X,Y,L1,R1,FLIP,REAR
from pathlib import Path

def model():
    p=ROOT/'plant'
    m=mj.MjModel.from_xml_string((p/'wide.xml').read_text(),assets={f.name:f.read_bytes() for f in (p/'meshes').glob('*.STL')})
    m.opt.timestep=.00125
    m.actuator_gainprm[:]=0
    m.actuator_biasprm[:]=0
    m.actuator_ctrllimited[:]=False
    if m.nu!=16 or m.nq!=23:raise ValueError('plant')
    return m

class Sim:
    def __init__(self,nets,seed):
        self.f=Machine(nets)
        self.m=m=model()
        self.d=d=mj.MjData(m)
        j=m.actuator_trnid[:,0]
        self.J=m.jnt_qposadr[j]
        self.V=m.jnt_dofadr[j]
        if not np.array_equal(m.jnt_range[j[:12]],np.stack([LO,HI],1)):raise ValueError('limits')
        rng=np.random.default_rng(seed)
        d.qpos[:7]=[0,0,.09,1,0,0,0]
        self.replay=[]
        snap=json.loads((ROOT/'rx02.json').read_text())['observed']
        d.qpos[self.J]=snap['q']
        d.qpos[self.J[:12]]+=rng.uniform(-.003,.003,12)
        d.qpos[3:7]=snap['quat']
        d.qvel[self.V]=snap['dq']
        d.qvel[3:6]=snap['gyro']
        for _ in range(60):
            mj.mj_forward(m,d)
            if any(1 in pair for pair in d.contact.geom):break
            d.qpos[2]-=.001
        else:raise ValueError('no floor')
        self.t=0;self.plan=None;self.lag=None
        self.rows=[]
        self.by_state={}
        self.pre_land=[]
    def sense(self):
        d=self.d
        return Frame(d.qpos[self.J],d.qvel[self.V],d.qpos[3:7],d.qvel[3:6])
    def step(self,key=0,stick=(0,0,0)):
        x=self.sense();d=self.d;m=self.m;fsm=self.f
        axes=np.r_[stick,0.,0.]
        data=np.r_[x.q,x.dq,x.quat,x.gyro,key,axes]
        if fsm.state=='GLIDE':
            self.pre_land.append((float(np.linalg.norm(d.qvel[:2])),abs(float(np.dot(x.g,x.gyro)))))
        import struct
        raw=struct.pack('<2sH5f16x',b'\x55\x51',key,-axes[1],-axes[2],0.,0.,axes[0])
        ret=fsm.remote_tick(x,raw,self.t*.02)
        if fsm.state=='LAND' and fsm.count==0:
            # Report-only, never pass simulated base velocities to the FSM.
            self.entry=np.max(self.pre_land[-25:],axis=0).tolist()
        if ret is None:vals=np.zeros(48)
        else:vals=np.r_[ret.target,ret.kp,ret.kd]
        self.replay.append((data,vals,fsm.state))
        self.t+=1
        self.rows.append((self.t,fsm.state,round(float(d.qpos[2]),5),round(float(x.up),5),round(float(max(abs(x.dq[12:]))),3)))
        if fsm.state in ('WAIT','STOP'):return
        info=self.by_state.setdefault(fsm.state,dict(first_x=float(d.qpos[0]),dx=0.,peak_leg=0.,peak_wheel=0.,min_up=1.,max_gyro=0.,peak_calf=0.,peak_leg_nm=0.))
        if 'xy0' not in info:
            info.update(xy0=d.qpos[:2].tolist(),travel=0.,over_effort=0,peak_request_ratio=0.)
        info['travel']=float(np.linalg.norm(d.qpos[:2]-info['xy0']))
        info['peak_calf']=max(info['peak_calf'],float(max(abs(x.dq[2:12:3]))))
        info.update(dx=float(d.qpos[0])-info['first_x'],peak_leg=max(info['peak_leg'],float(max(abs(x.dq[:12])))),
                    peak_wheel=max(info['peak_wheel'],float(max(abs(x.dq[12:])))),min_up=min(info['min_up'],float(x.up)),
                    max_gyro=max(info['max_gyro'],float(np.linalg.norm(x.gyro))))
        info['peak_target_wheel']=max(info.get('peak_target_wheel',0.),float(max(abs(ret.target[12:]))))
        for _ in range(16):
            xx=self.sense()
            info['peak_leg']=max(info['peak_leg'],float(max(abs(xx.dq[:12]))))
            info['peak_wheel']=max(info['peak_wheel'],float(max(abs(xx.dq[12:]))))
            tau=ret.torque(xx)
            info['peak_calf']=max(info['peak_calf'],float(max(abs(xx.dq[2:12:3]))))
            info['peak_leg_nm']=max(info['peak_leg_nm'],float(max(abs(tau[:12]))))
            cap=np.array([60.,60.,90.]*4+[15.]*4)
            ratio=float(max(abs(tau[:12])/cap[:12]))
            info['over_effort']+=int(ratio>1)
            info['peak_request_ratio']=max(info['peak_request_ratio'],ratio)
            d.qfrc_applied[self.V]=np.clip(tau,-cap,cap)
            mj.mj_step(m,d)
        mj.mj_forward(m,d)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():raise ValueError('nonfinite plant')
    def until(self,phase,n):
        for _ in range(n):
            if self.f.state in (phase,'STOP'):break
            self.step()
        return self.f.state==phase
    def wait(self,n,cmd=(0,0,0)):
        for _ in range(n):
            if self.f.state=='STOP':break
            self.step(0,cmd)

def replay(nets,seed,key):
    w=Sim(nets,seed);w.wait(20);w.step(A)
    if w.until('STAND',1050):
        w.wait(60)
        if key=='flat':
            w.step(B);w.wait(100);w.wait(100,(.1,0,0));w.wait(100);w.step(Y);w.wait(80)
        if key=='rear':
            w.step(L1);w.step(REAR)
            if w.until('GLIDE',505):
                w.wait(75);w.wait(100,(.4,0,0));w.wait(250);w.step(Y);w.wait(560)
        if key=='flip':
            w.step(L1|R1)
            for _ in range(50):w.step(FLIP)
            w.wait(250)
    expected={'flat':'FLAT','rear':'LAND','flip':'FLIP','getup':'GETUP'}[key]
    ok=w.f.state=='STAND' and any(e[1]==expected for e in w.f.events) and w.sense().up>.97
    if key=='rear':
        ok=ok and hasattr(w,'entry') and w.entry[0]<=.02 and w.entry[1]<=.03 and w.by_state['GLIDE']['travel']>.20
    if key=='flat':ok=ok and w.by_state['FLAT']['travel']>.30
    if key=='flip':ok=ok and w.by_state['FLIP']['min_up']<-.95
    return dict(case=key,seed=seed,ok=bool(ok),events=w.f.events,last=w.rows[-1],fault=w.f.fault,peak_dq=w.by_state.get('GETUP',{}).get('peak_leg'),min_up=min(r[3] for r in w.rows)),w
if __name__=='__main__':
    nets=load()
    for i in range(101,101+int(sys.argv[1])):
        for key in ['flat','rear','flip']:
            r,w=replay(nets,i,key)
            if i==101:
                a,b,c=zip(*w.replay)
                np.savez_compressed('frames_'+key+'.npz',frames=np.array(a),plans=np.array(b),states=np.array(c))
            print(json.dumps(dict(r,by_state=w.by_state,land_entry=getattr(w,'entry',None)),allow_nan=False),flush=True)
