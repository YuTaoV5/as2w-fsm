"""No DDS. Independent R04 plant and native RC bytes. Report-only world measurements."""
import json,sys,math,struct
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
base=Path(__file__).resolve().parent
control='--original' in sys.argv
source=base.parent/'sim03/field' if control else base/'field'
sys.path[:0]=[str(source),str(base.parents[2]/'sim')]
import sim, net, fsm, policy, numpy as np, mujoco as mj
from release_check import validate,sha
sim.ROOT=base.parents[2]/'sim'
cases={'idle':(0.,0.),'forward':(1.,0.),'reverse':(-1.,0.),'left':(0.,1.),'right':(0.,-1.),'arc':(.7,-.7)}
def run(job):
    seed,name=job
    if control:
        parent=json.loads((base/'parent.json').read_bytes())
        for k in ('fsm.py','policy.py','glide_d.onnx'):
            if sha(source/k)!=parent['runtime'][k]:raise ValueError(k)
    else:validate(base/'field')
    vx,wz=cases[name]
    w=sim.Sim(net.load(),seed)
    d,m,f=w.d,w.m,w.f
    cap=np.array([60.,60.,90.]*4+[15.]*4)
    history=[]
    row=dict(case=name,seed=seed,land=False)
    def tick(key=0,v=0.,z=0.):
        x=w.sense()
        before=f.state
        if before=='GLIDE':
            history.append([float(np.linalg.norm(d.qvel[:2])),abs(float(x.g@x.gyro))])
        plan=f.remote_tick(x,struct.pack('<2sH5f16x',b'\x55\x51',key,0.,-z,0.,0.,v),w.t*.02)
        w.t+=1
        if before=='RISE' and f.state=='GLIDE':
            row.update(rise_s=round(f.last-f.rise_start,3),speed_at_glide=float(np.linalg.norm(d.qvel[:2])))
        if before=='GLIDE' and f.state=='LAND':
            row.update(land=True,entry=np.max(history[-25:],axis=0).tolist(),delay_s=round((w.t-request)*.02,3))
        if plan is None:return
        assert plan.hold is None
        for _ in range(16):
            tau=plan.kp*plan.target-plan.kd*d.qvel[w.V]
            tau[:12]-=plan.kp[:12]*d.qpos[w.J[:12]]
            tau[12:]+=plan.kd[12:]*plan.target[12:]
            d.qfrc_applied[w.V]=np.clip(tau,-cap,cap)
            mj.mj_step(m,d)
        mj.mj_forward(m,d)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():raise ValueError('plant')
    for _ in range(20):tick()
    tick(fsm.A)
    for _ in range(350):
        if f.state in ('STAND','STOP'):break
        tick()
    for _ in range(60):tick()
    tick(fsm.REAR)
    for _ in range(510):
        if f.state in ('GLIDE','STOP'):break
        # Stick already deflected when the policy switches. No release to unlock.
        tick(0,vx if f.state=='RISE' else 0.,wz if f.state=='RISE' else 0.)
    if f.state=='GLIDE':
        start=d.qpos[:2].copy()
        forward=(policy.rot(d.qpos[3:7])@policy.TASK)[:2,0]
        yaw=0.
        # Avoid 6 effectively identical starts after the long stand convergence.
        # Sample six Y timings, including just after first handoff.
        duration=300 if name=='idle' else [100,20,49,77,117,153][seed%6]
        row['held_ticks']=duration
        peak=0.
        for i in range(duration):
            tick(0,vx,wz)
            peak=max(peak,float(np.linalg.norm(d.qpos[:2]-start)))
            x=w.sense()
            yaw-=float(x.g@x.gyro)*.02
            if f.state!='GLIDE':break
        row.update(peak=peak,along=float(forward@(d.qpos[:2]-start)),yaw=yaw,delta=float(np.linalg.norm(d.qpos[:2]-start)))
        request=w.t
        tick(fsm.Y,vx,wz)
        for i in range(790):
            if f.state in ('STOP','STAND'):break
            tick()
            if f.state=='GLIDE' and i==490:row['blocked']=getattr(f,'glide_info',None)
            if control and f.state=='GLIDE' and i>=500:break
        if f.state=='STAND':
            for _ in range(50):tick()
    row.update(events=f.events,fault=f.fault,end=f.state,up=float(w.sense().up))
    row['pass']=bool(row['land'] and f.state=='STAND' and not f.fault and row['up']>.97
                     and row['entry'][0]<=.02 and row['entry'][1]<=.03
                     and (not vx or vx*row['along']>0) and (not wz or wz*row['yaw']>0))
    return row
if __name__=='__main__':
    n=int(sys.argv[1]) if len(sys.argv)>1 else 6
    with ProcessPoolExecutor(max_workers=6) as pool:
        rows=list(pool.map(run,[(s,name) for s in range(n) for name in cases]))
    for r in rows:
        print(r['case'],r['seed'],r['pass'],r['end'],r.get('delay_s'),r.get('entry'),r.get('along'),r.get('yaw'),r['fault'])
    prefix='control' if control else 'closed_loop'
    (base/f'{prefix}_{n}.json').write_text(json.dumps(dict(sha=sha(source/'orin_release.json'),
        plant=sha(sim.ROOT/'plant/wide.xml'),rows=rows),indent=2,allow_nan=False))
    sys.exit(0 if all(r['pass'] for r in rows) else 1)
