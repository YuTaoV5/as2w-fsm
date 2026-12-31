"""Offline FSM03-AM7 replay. Exercise remote selection, both clocks and return."""
import sys,json,struct,io,argparse
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
ROOT=Path(__file__).resolve().parents[1]
DEPLOY=ROOT.parents[2]
sys.path[:0]=[str(ROOT/'field'),str(DEPLOY/'local/windows-sdk'),str(DEPLOY/'sim')]
import numpy as np
import am7 as a
from am7 import Seven,Height,MENU,Reserve,check,sha,PROFILE
from fsm import A,B,X,FLIP
from policy import Frame,SLOTS,STAND
from anymotion_preview import from_raw, BANK, resting, AM_PHASES
import net
F160=DEPLOY/'local/f160'
F160_SHA='60649aff20f5a0b2dfcad1dd78798e82561bf82c9b13a3c70d1e9a04f187f1ee'
R04=DEPLOY/'sim'
WIDE_SHA='e832e7c6edd6e5837e4904c19e6b8d085581c385042acb6c69acc3c7813fa5e7'
def rc(key=0,vx=0.):
    return struct.pack('<2sH5f16x',b'\x55\x51',key,0.,0.,0.,0.,vx)

class Harness:
    """One path for inert records, R04 and F160."""
    def __init__(self,bank,k,kind,seed=101,flat=False,reserve=None,show=False):
        self.k,self.kind,self.seed,self.show=k,kind,seed,show
        self.bank=bank
        self.f=Seven(net.load() if flat else {},reserve or Reserve(bank,[k]),
                     'golden' if kind=='recorded' else 'mujoco')
        self.flat=flat
        self.now=self.edge=0
        self.oldkey=None
        self.peak=0.
        self.count=0
        self.cap=np.r_[[60.,60.,90.]*4,[15.]*4]
        if kind=='recorded':
            data=bank.checked(BANK/'evidence'/'golden'/f'{k}.npz',bank.inventory()[2][k][0]['golden_sha256'])
            with np.load(io.BytesIO(data),allow_pickle=False) as z:
                self.rows,self.ph,self.obs,self.act=[z[n] for n in ('samples','phase','obs','actions')]
            self.record=self.rows[0]
            self.f.enter('STAND',self.read()[0])
        elif kind=='wide':
            import sim
            sim.ROOT=R04
            check(sha(R04/'plant/wide.xml')==WIDE_SHA,'wide plant')
            w=sim.Sim({},seed)
            self.m,self.d,self.Q,self.V=w.m,w.d,w.J,w.V
        elif kind=='f160':
            import mujoco as mj
            xml=F160/'world_f160.xml'
            check(sha(xml)==F160_SHA,'F160 plant')
            m=self.m=mj.MjModel.from_xml_string(xml.read_text(encoding='utf8'),
                   assets={p.name:p.read_bytes() for p in (F160/'meshes').glob('*.STL')})
            j=m.actuator_trnid[:,0]
            names=[leg+'_'+part for leg in ['FL','FR','RL','RR'] for part in ['hip','thigh','calf']]
            names+=[s+'_foot' for s in ['FL','FR','RL','RR']]
            check(m.opt.timestep==.005 and [m.joint(i).name for i in j]==names,'F160 axes')
            m.actuator_forcerange[:]=m.jnt_actfrcrange[j]
            m.actuator_forcelimited[:]=True
            m.actuator_ctrllimited[:]=False
            self.Q,self.V=m.jnt_qposadr[j],m.jnt_dofadr[j]
            self.d=d=mj.MjData(m)
            d.qpos[:7]=[4.8,-8.,.45593,1.,0.,0.,0.]
            d.qpos[self.Q[:12]]=STAND+np.random.default_rng(seed).uniform(-.003,.003,12)
            self.f.enter('STAND',self.read()[0])
        else:raise ValueError('plant')

    def read(self):
        if self.kind=='recorded':return from_raw(self.record[:40]),float(self.record[39])
        d=self.d
        return Frame(d.qpos[self.Q],d.qvel[self.V],d.qpos[3:7],d.qvel[3:6]),float(d.qpos[2])

    def apply(self,p,x,dt,active):
        if self.kind=='recorded' or p is None:return
        import mujoco as mj
        d,m=self.d,self.m
        if self.kind=='wide':
            check(dt%1250000==0,'R04 clock')
            for _ in range(dt//1250000):
                tau=p.torque(self.read()[0])
                if active:self.peak=max(self.peak,float(np.max(np.abs(tau)/self.cap)))
                d.qfrc_applied[self.V]=np.clip(tau,-self.cap,self.cap)
                mj.mj_step(m,d)
            mj.mj_forward(m,d)
        else:
            check(dt%a.STEP==0,'F160 clock')
            if active:self.peak=max(self.peak,float(np.max(np.abs(p.torque(x))/self.cap)))
            m.actuator_gainprm[:,0]=np.where(p.kp>0,p.kp,p.kd)
            m.actuator_biasprm[:,1]=-p.kp
            m.actuator_biasprm[:,2]=-p.kd
            d.ctrl[:]=p.target
            mj.mj_step(m,d,nstep=dt//a.STEP)
        check(not d.warning.number.any() and np.isfinite(d.qpos).all(),'physical warning')

    def one(self,key=0,vx=0.,*,dz=0.,delay=0,extra=0,finish=False):
        x,z=self.read()
        f=self.f
        self.edge+=int(self.oldkey!=key or vx!=0)+extra
        self.oldkey=key
        old=f.state,f.menu
        p=f.advance(self.now,x,rc(key,vx),Height(self.now+delay,z+dz,f.source),finish=finish,edge=self.edge)
        active=old[0] in AM_PHASES
        dt=f.next_ns-self.now
        check(dt==(5000000 if active else 20000000),'clock')
        if self.show and old!=(f.state,f.menu):
            print('%6.3fs  %-13s   %s'%(self.now/1e9,f.state,f.menu),flush=True)
        if active:self.count+=1
        self.apply(p,x,dt,active)
        self.now=f.next_ns
        return p

    def wait(self,n,key=0,vx=0.):
        for _ in range(n):self.one(key,vx)

    def before(self):
        if self.kind=='wide':
            self.wait(20);self.one(A)
            for _ in range(280):
                if self.f.state=='STAND':break
                self.one()
        self.wait(60)
        check(self.f.state=='STAND','initial stand')
        if self.flat:
            self.one(B);self.wait(85,vx=.16)
            check(self.f.state=='FLAT','flat entry')
            self.initial_speed=float(np.linalg.norm(self.d.qvel[:2]))

    def choose(self):
        mask=MENU[self.k][0]
        self.wait(3,mask&3)
        self.wait(50,mask)
        check(self.f.menu=='WAIT_STAND','selection '+str(self.f.trace))
        for _ in range(105):
            if self.f.menu=='CONFIRM':break
            self.one()
        check(self.f.menu=='CONFIRM' and self.f.state=='STAND','return '+str(self.f.trace))
        self.one(A);self.wait(15)
        check(self.f.state=='AM_ENTRY' and self.f.selected==self.k,'wrong motion')
        self.wait(20)
        check(self.f.state=='AM_PREPARE' and self.f.begin_ns==self.now,'bridge clock')

    def trial(self):
        self.before();self.choose()
        f=self.f
        m=f.motion
        self.cap=self.bank.raw(m.limit)[SLOTS]
        if self.kind=='f160':
            check(np.array_equal(np.c_[-self.cap,self.cap],self.m.actuator_forcerange),'torque bounds')
        rec=self.kind=='recorded'
        if rec:check(len(self.rows)==m.steps and m.n==len(self.act)==len(self.obs),'record size')
        obs=[];act=[];targets=[]
        for i in range(m.steps):
            if rec:self.record=self.rows[i]
            p=self.one()
            if rec:
                check(m.phase==self.ph[i],'phase mismatch')
                targets.append(np.r_[p.target[SLOTS],p.kp[SLOTS],p.kd[SLOTS]])
                if m.phase==1 and i%4==0:
                    obs.append(m.history[-1].copy())
                    act.append(m.prev.copy())
        check(f.state=='AM_RECOVER' and self.count==m.steps,'return bridge')
        self.wait(95)
        x,z=self.read()
        check(f.done and f.state=='STAND' and not f.fault and f.motion is None and
              f.menu=='IDLE' and resting(x) and f.stable>=15 and f.quiet>=15,'final stand')
        stages=[e[1] for e in f.events]
        check(stages[-7:]==['AM_ENTRY','AM_PREPARE','AM_TRACK','AM_RETURN','AM_RECOVER','SETTLE','STAND']
              and stages.count('AM_TRACK')==1 and 'FLIP' not in stages,'exclusive motion')
        if self.flat:check(stages[stages.index('FLAT'):][:4]==['FLAT','RETURN','STAND','AM_ENTRY'],'Y path')
        r=dict(clip=self.k,seed=self.seed if not rec else None,plant=self.kind,ok=True,
               start='FLAT' if self.flat else 'STAND',steps=m.steps,frames=m.n,events=f.events,menu=f.trace,
               peak_request_ratio=self.peak if not rec else None,final_up=float(x.up),final_z=z)
        if self.flat:r['initial_speed']=self.initial_speed
        if rec:
            diff=np.abs(np.array(targets)-self.rows[:,40:])
            errors=dict(obs=float(np.max(abs(np.asarray(obs)-self.obs))),
                        action=float(np.max(abs(np.asarray(act)-self.act))),
                        raw_leg=float(diff[:,:12].max()),raw_wheel=float(diff[:,12:16].max()),
                        gains=float(diff[:,16:].max()))
            for k,limit in dict(obs=1e-4,action=1e-4,raw_leg=5e-5,raw_wheel=2e-3,gains=1e-10).items():
                check(np.isfinite(errors[k]) and errors[k]<=limit,k+' mismatch')
            r['errors']=errors
        return r

bank=None
def run(job):
    global bank
    k,kind,seed,flat,show=job
    if bank is None:bank=a.verified_bank()
    h=Harness(bank,k,kind,seed,flat,show=show)
    try:return h.trial()
    except Exception as e:
        return dict(clip=k,plant=kind,seed=seed,ok=False,reason=repr(e),steps=h.count,
                    events=h.f.events,menu=h.f.trace,peak_request_ratio=h.peak)

def main(args):
    p=argparse.ArgumentParser()
    p.add_argument('--matrix',choices=['wide','recorded','f160','flat'])
    p.add_argument('--clip',type=int,choices=tuple(MENU))
    cfg=p.parse_args(args)
    if not cfg.matrix and not cfg.clip:p.error('select an action or matrix')
    field=ROOT/'field'
    pins={str(path.relative_to(ROOT)):sha(path) for path in
          (field/'am7.py',field/'anymotion_preview.py',field/'orin_release.json',Path(__file__))}
    kind=cfg.matrix or 'wide'
    jobs=[(k,'wide' if kind=='flat' else kind,s,kind=='flat',bool(cfg.clip)) for k in
          ([cfg.clip] if cfg.clip else MENU) for s in ([101] if cfg.clip or kind=='recorded' else range(101,107))]
    if cfg.clip or kind=='recorded':rows=[run(j) for j in jobs]
    else:
        with ProcessPoolExecutor(max_workers=4) as pool:rows=list(pool.map(run,jobs))
    for r in rows:print(r['clip'],r['seed'],'STAND' if r['ok'] else r['reason'],r['steps'],r['peak_request_ratio'])
    if not cfg.clip:
        check(all(sha(ROOT/name)==digest for name,digest in pins.items()),'changed during run')
        summary=dict(profile=PROFILE,hardware_enabled=False,pins=pins,scope=kind,
                     bank_sha=sha(BANK/'SHA256SUMS'),wide_sha=WIDE_SHA,f160_sha=F160_SHA,
                     sim_sha=sha(R04/'sim.py'),rx_sha=sha(R04/'rx02.json'),
                     completed=sum(int(r['ok']) for r in rows),runs=rows)
        (ROOT/('am7_'+kind+'.json')).write_text(json.dumps(summary,allow_nan=False,indent=2),encoding='utf8')
    return 0 if all(r['ok'] for r in rows) else 1
if __name__=='__main__':sys.exit(main(sys.argv[1:]))
