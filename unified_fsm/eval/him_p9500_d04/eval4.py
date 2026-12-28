"""Frozen DR0 high posture and transfer probes. This is not a release gate."""
from setup4 import *
CMDS=[(0.,0.,0.)]+[(v,0.,0.)for v in (.3,.4,.6,.8,-.4,-.6,-.8)]+[(0.,s*.4,0.)for s in (-1,1)]+[(0.,0.,s*1.)for s in (-1,1)]+[(v,0.,s*w)for v,w in [(.5,.55),(.7,.9),(.8,1.)]for s in (-1,1)]+[(.5,.25*s,.65*s) for s in (-1,1)]
def layout(length):
    a=[];poses=[];cmds=np.zeros((length+1,N4,3),np.float32)
    def add(kind,k,cmd,r,end,push=0.,tilt=0.):
        seed=884310+r
        poses.append(spawn(k,seed,math.radians(tilt)))
        cmds[50:end,len(a)]=cmd
        a.append(dict(kind=kind,k=k,cmd=cmd,r=r,seed=seed,end=end,push=push,tilt=tilt))
    for name in ('student','flat57'):
        for cmd in CMDS:
            for r in range(8):add(name,0,cmd,r,length-100)
    for i in range(1,19):
        for v in (.40,.60,.75):
            end=50+round(50*(lanes[i].exit+3.5)/v)
            for r in range(8):add('terrain',i,(v,0.,0.),r,end)
    for w in (-1.25,-.90,-.45,.45,.90,1.25):
        for r in range(8):add('push',0,CMDS[0],r,250,w)
    for theta in (-16.,0.,16.):
        for r in range(8):add('tilt',0,CMDS[0],r,250,0.,theta)
    assert len(a)==824
    return a,gpu(poses+[spawn(0,0)]*(N4-len(poses))),gpu(cmds)
def med(x):return float(np.median(x))
def assess(a,trace):
    assert trace.shape[1:]==(824,50) and len(a)==824 and np.isfinite(trace).all()
    rows=[]
    for i,d in enumerate(a):
        r=d.copy();k=r['k'];m=r['kind'];l=lanes[k]
        x=trace[:r['end']+100,i]
        fail=np.flatnonzero(x[:,0]);last=int(fail[0])if len(fail) else len(x)
        r.update(early=bool(len(fail)),frames=last,passed=False)
        v=x[:last]
        if k:
            on=(v[:,1]>=1.)&(v[:,1]<l.exit)
            approach=(v[:,1]>.30)&(v[:,1]<.83)
            feet=v[:,4:16].reshape(-1,4,3)
            ox,oy,oz=feet[:,:,0],feet[:,:,1]-l.y,feet[:,:,2]
            loaded=v[:,16:20]>0
            inbounds=not bool((abs(oy)>2).any())
            exposed=not l.angle or bool((((ox>=1.30)&(ox<4.30)&loaded).sum(0)>=10).all())
            arrive=(ox>=l.exit)&(abs(oz-l.end-.086)<.05)
            ok=bool(not len(fail) and inbounds and exposed and streak((arrive&loaded).all(1)))
            heights=v[:,3]-l.start
            entry=med(heights[approach]) if approach.sum()>=6 else None
            after=med(v[-50:,3]-l.end)if ok else None
            r.update(passed=ok,approach=entry,exit_height=after,exposed=exposed,inbounds=inbounds,
                 entry_high=bool(entry is not None and .42<=entry<=.47 and not len(fail)),
                 top_high=bool(ok and .42<=after<=.47))
            if on.any():
                z=(v[:,3,None]-oz+.086)[on[:,None]&loaded]
                r.update(root_rel=med(z) if len(z) else None,deep_by_leg=(v[on,22:32:3]<-1.9).mean(0).tolist(),
                    no_support=int((~loaded[on].any(1)).sum()),pitch95=float(np.percentile(abs(v[on,37]),95)),
                    rolling=np.median(abs(v[on,38:42]),0).tolist(),nonwheel_peak=float(v[on,49].max()))
        elif m in ('tilt','push'):
            t=100 if m=='push' else 0
            stable=(np.linalg.norm(v[:,32:34],axis=1)<.10)&(v[:,36]<5)&(v[:,16:20].sum(1)>=3)
            starts=np.flatnonzero(np.convolve(stable[t:].astype(int),np.ones(25),mode='valid')>=25) if last>=t+25 else []
            r.update(passed=bool(not len(fail) and len(starts) and starts[0]<=100 and stable[-25:].all()),ms=int(starts[0]*20) if len(starts) else None,
                recovered_high=bool(not len(fail) and med(v[-50:,3])>=.42))
        else:
            r.update(high=False,track=False,hip_ok=False)
            if not len(fail):
                y=v[150:r['end']];h=y[:,3];hip=y[:,20:32:3]
                cmd=np.asarray(r['cmd']);simple=not cmd[1:].any()
                hh=np.median(hip,axis=0)
                err=abs(y[:,32:35].mean(0)-cmd)
                height=med(h)
                floor=float(np.percentile(h,5))
                high=bool((.43 if simple else .42)<=height<=.465 and floor>=(.42 if simple else .40) and not streak(h<.40,10))
                zok=.42<=med(v[-40:,3])<=.465
                hip_ok=bool((abs(hh-[-.15,.15,-.15,.15])<=.075).all()) if simple else True
                track=bool((err<=[.06,.06,.12]).all())
                r.update(height=height,p05=floor,low=float((h<.40).mean()),hip=hh.tolist(),hip_ok=hip_ok,calf=med(y[:,22:32:3]),
                   vel=y[:,32:35].mean(0).tolist(),err=err.tolist(),track=track,high=bool(high and zok),stop_high=bool(zok),passed=bool(high and zok and track and hip_ok),
                   fk=med(y[:,35]),tilt95=float(np.percentile(y[:,36],95)))
                if cmd[0]*cmd[2]!=0:
                    r.update(knee_pair=float(((y[:,42:44]*np.sign(cmd[0]*cmd[2]))>.025).all(1).mean()),
                      offset_cm_p95=np.percentile(abs(y[:,44:47])*100,95,axis=0).tolist())
        rows.append(r)
    assert len(rows)==len(set((r['kind'],r['k'],tuple(r['cmd']),r['r'],r['push'],r['tilt']) for r in rows))==824
    s={}
    for name in ['student','flat57','push','tilt','up','down','long_up','long_down','incline','decline']:
        ids={'up':[7,8,9,10],'down':[11,12,13,14],'long_up':[15,16],'long_down':[17,18],'incline':[1,2,3],'decline':[4,5,6]}
        g=[v for v in rows if v['k'] in ids[name]] if name in ids else [v for v in rows if v['kind']==name]
        assert len(g)>=8
        s[name]=dict(n=len(g),early=sum(v['early']for v in g),passed=sum(v['passed']for v in g))
        for f in ['high','track','hip_ok','entry_high','top_high','recovered_high']:
            if f in g[0]:s[name][f]=sum(v[f] for v in g)
        if name in ['student','flat57']:
            for f,c in [('zero',CMDS[0]),('fwd',CMDS[4]),('rev',CMDS[7])]:
                group=[v['height'] for v in g if v['cmd']==c and 'height'in v]
                s[name][f]=med(group) if len(group)==8 else None
    return s,rows
@torch.no_grad()
def screen(e,tag,path,net,fs,arc,length=1800):
    verify4();s=sources();a,p,c=layout(length)
    term,d,x,o=begin(e,p,c)
    sess=session(path)
    sensor=e.scene['contact_forces']
    calf=[sensor.body_names.index(n)for n in U['order'][2:12:3]]
    kick=[(torch.tensor([j for j,r in enumerate(a)if r['push']==s],device=e.device),s) for s in (-1.25,-.9,-.45,.45,.9,1.25)]
    parity_vals=[];trace=[]
    for t in range(length):
        if t%100==0:verify4()
        if t==100:
            for idx,w in kick:native_push(e,idx,w)
        b=x.cpu().numpy()
        action=gpu(sess.run(None,{sess.get_inputs()[0].name:b})[0])
        if t%100==0:
            aerr=float((net(x)-action).abs().max());assert aerr<1e-5,aerr
            parity_vals.append([aerr,fs.test(x),arc.test(x)])
        action[160:320]=fs(x[160:320])
        x,done=step(e,term,c,t,x,action)
        forces=sensor.data.net_forces_w.torch
        support=forces[:,e.i01_s,2].abs()>5
        foot=d.body_com_pos_w.torch[:,e.i01_b]-o[:,None,:]
        q=d.joint_pos.torch[:,e.i01_j[:12]]
        g=d.projected_gravity_b.torch
        shape,xx,yy=geometry(e,o)
        beta=math.pi-q[:,2::3].abs()
        rec=[done[:,None],d.root_link_pos_w.torch-o,foot.flatten(1),support,q,d.root_lin_vel_b.torch[:,:2],
            d.root_ang_vel_b.torch[:,2:3],formation(q)[:,None],torch.rad2deg((-g[:,2:3]).clamp(-1,1).acos()),
            torch.rad2deg(g[:,:1].clamp(-1,1).asin()),d.joint_vel.torch[:,e.i01_j[12:]],beta[:,[1,3]]-beta[:,[0,2]],shape[:,:5],
            forces[:,calf].norm(dim=2).amax(1,keepdim=True)]
        trace.append(torch.cat(rec,1)[:len(a)].cpu())
    data=torch.stack(trace).numpy()
    summary,rows=assess(a,data)
    f=Path(tag+'.npz');assert not f.exists()
    np.savez(f,data=data)
    high=summary['student']['high']==160 and summary['student']['hip_ok']==160
    full=all(z['passed']==z['n'] for k,z in summary.items() if k!='flat57')
    transition=all(z.get('top_high',z['n'])==z['n'] and z.get('entry_high',z['n'])==z['n'] and z.get('recovered_high',z['n'])==z['n'] for z in summary.values())
    r=dict(tag=tag,sources=s,onnx=sha(path),trace=sha(f),contract=verify4(),summary=summary,rows=rows,parity_max=np.max(parity_vals,0).tolist(),
          high_posture=high,transition_high=transition,complete_screen=bool(high and full and transition),continue_training=False,promotable=False,sim_only=True)
    write(tag+'.json',r);print('VALIDATED',tag,summary,flush=True)
    return r
def run(e):
    torch.manual_seed(9401)
    write('zero_protocol.json',dict(core=verify4(),sources=sources(),flags=U,policy_id='D04-zero-D03-100',n=N4,steps=1800,sim_only=True,promotable=False))
    r=screen(e,'zero',PON,Student(PP).eval().cuda(),Flat57(FM),Flat57(AM))
    assert not r['high_posture'] and r['summary']['flat57']['early']==0 and r['summary']['flat57']['fwd']>.43
    print('ZERO_AUDIT_OK',flush=True)
if __name__=='__main__':boot(run)
