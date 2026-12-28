"""Matched DR0 screening. Each policy uses its own rollout, with identical initial poses."""
from world import *
def streak(v,n=30):return bool(len(v)>=n and (np.convolve(v.astype(int),np.ones(n),mode='valid')>=n).any())
def score(ids,data):
    require=data.shape==(650,NE,43) and np.isfinite(data).all()
    assert require,data.shape
    rows=[]
    for i,lidx in enumerate(ids[:NE]):
        lane=lanes[lidx]
        T=650 if lidx==0 else 600
        v=data[:T,i]
        term=np.flatnonzero(v[:,9])
        end=int(term[0]) if len(term) else T
        s=v[:end]
        r=dict(idx=i,lane=lane.name,early=bool(len(term)),end=end)
        if lidx==0:
            r.update(cmd=cases[i//6],trial=i%6)
            if end==T:
                a=v[100:550]
                r.update(velocity=a[:,:3].mean(0).tolist(),mae=np.abs(a[:,:3]-r['cmd']).mean(0).tolist(),
                  roll=float(np.rad2deg(a[:,3].mean())),tilt95=float(np.rad2deg(np.percentile(a[:,4],95))),
                  contact=a[:,5:9].mean(0).tolist(),stop_abs=np.abs(v[-50:,:3]).mean(0).tolist(),
                  hip_ptp=np.ptp(a[:,25:37:3],axis=0).tolist())
        else:
            feet=s[:,13:25].reshape(end,4,3)
            xyz=feet[:,:,0],feet[:,:,1]-lane.y,feet[:,:,2]
            x,y,z=xyz
            support=s[:,5:9]>0
            geom=(x>=lane.exit)&(np.abs(z-lane.end-.086)<.05)&(np.abs(y)<=2)
            outside=bool((np.abs(y)>2).any())
            exposed=True if not lane.angle else bool(np.all((((x>=1.3)&(x<4.3))&support).sum(0)>=10))
            clean=not outside and end==T and exposed
            transit=(s[:,10]>=1.)&(s[:,10]<lane.exit)
            r.update(trial=(i-162)%8,exposed=exposed,outside=outside,
                reached=bool(clean and streak(geom.all(1))),
                supported=bool(clean and streak((geom&support).all(1))),
                max_x=float(s[:,10].max()) if end else 0.,
                single=int(((support.sum(1)==1)&transit).sum()),air=int(((support.sum(1)==0)&transit).sum()),
                nonwheel_force=float(s[transit,37:41].max()) if transit.any() else None)
        rows.append(r)
    assert len(rows)==len({(z['lane'],tuple(z.get('cmd',[])),z['trial']) for z in rows})==NE
    flat=[z for z in rows[:162] if not z['early']]
    out=dict(early=sum(z['early'] for z in rows),flat_early=162-len(flat),
      flat_mae=np.mean([z['mae'] for z in flat],0).tolist() if flat else None,
      cases={l.name:[sum(z[k] for z in rows if z['lane']==l.name) for k in ('early','reached','supported')] for l in lanes[1:]})
    for k in ('ramp','stair'):
        out[k]=np.sum([v for name,v in out['cases'].items() if name.startswith(k)],axis=0).tolist()
    return dict(summary=out,rows=rows)

@torch.no_grad()
def evaluate(e,tag,net):
    n=e.num_envs
    ids,cmds,term,d,x,o=setup(e,1302,650,True)
    reset=torch.ones(n,dtype=torch.bool,device=e.device)
    if net is None:teacher=Oracle(n)
    trace=[];records=[]
    sensor=e.scene['contact_forces']
    calf=[sensor.body_names.index(z) for z in U['order'][2:12:3]]
    for i in range(650):
        if not i%20:records.append(x[:NE].clone())
        a=teacher.label(x,reset) if net is None else net(x)
        x,reset=step(e,term,cmds,i,x,a)
        g=d.projected_gravity_b.torch
        roll=torch.atan2(-g[:,1],-g[:,2])
        tilt=(-g[:,2]).clamp(-1,1).acos()
        forces=sensor.data.net_forces_w.torch
        contact=forces[:,e.i01_s,2].abs()>5
        foot=d.body_com_pos_w.torch[:,e.i01_b]-o[:,None,:]
        fields=[d.root_lin_vel_b.torch[:,:2],d.root_ang_vel_b.torch[:,2:3],roll[:,None],tilt[:,None],contact.float(),reset[:,None],
          d.root_link_pos_w.torch-o,foot.flatten(1),d.joint_pos.torch[:,e.i01_j[:12]],forces[:,calf].norm(dim=2),a.abs().amax(1,keepdim=True),a[:,12:].abs().amax(1,keepdim=True)]
        trace.append(torch.cat(fields,1)[:NE])
    data=torch.stack(trace).cpu().numpy()
    assert data[:,:,41].max()<100
    report=score(ids,data)
    np.savez_compressed(tag+'.npz',data=data)
    report.update(tag=tag,trace=sha(tag+'.npz'),sim_only=True,continue_training=False,promotable=False,
         model=sha(T if net is None else P) if tag in ('teacher','parent') else sha(tag+'.pt'))
    write(tag+'.json',report)
    print('REPLAY',tag,report['summary'],flush=True)
    return torch.cat(records,0).cpu().numpy()
def run(e):
    check(e)
    preflight()
    a=evaluate(e,'parent',Student().cuda().eval())
    assert parity(Student(),B/'export/policy.onnx',a[::6])<1e-5
    evaluate(e,'teacher',None)
if __name__=='__main__':launch(NE,run)
