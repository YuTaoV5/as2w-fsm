"""Independent, held-out, exported ONNX only. Verify both approach speeds and longer running."""
from replay import *
from distill import complete
tags=['parent','dag1','dag2']
speeds=[.4,.75]
flat_test=[(.70,0.,.90),(.70,0.,-.90),(.80,0.,0.),(-.80,0.,0.),(0.,0.,1.),(0.,0.,-1.),(.5,.25,.65),(.5,-.25,-.65)]
matrix=[(0,cmd,trial) for cmd in flat_test for trial in range(8)]+[(k,(v,0.,0.),trial) for v in speeds for k in range(1,len(lanes)) for trial in range(8)]
N=len(matrix);TICKS=1450
@torch.no_grad()
def run(e):
    check(e)
    assert N==288 and e.num_envs==N*3
    assert set(read(ROOTD/'eval02/summary.json')['students'])=={'bc','dag1','dag2'}
    files=[B/'export/policy.onnx']+[ROOTD/'fit01'/(k+'.onnx') for k in tags[1:]]
    for k,f in zip(tags[1:],files[1:]):
        m=read(f.with_suffix('.manifest.json'))
        assert m['tag']==k and m['lock']==complete() and m['onnx']==sha(f) and m['actual_runtime_flags']==U
    models=[session(f) for f in files]
    names=[m.get_inputs()[0].name for m in models]
    poses=np.zeros((N,7),np.float32)
    cmds=np.zeros((TICKS+1,N,3),np.float32)
    stops=[]
    for i,(k,cmd,r) in enumerate(matrix):
        rng=np.random.default_rng(639107+r)
        l=lanes[k]
        dx,dy,yaw=rng.uniform(-1,1,3)*np.array([.075,.05,math.pi/48])
        poses[i]=[dx,l.y+dy,.45+l.start,0.,0.,math.sin(yaw*.5),math.cos(yaw*.5)]
        stop=1350 if not k else 50+int(50*7.2/cmd[0])
        cmds[50:stop,i]=cmd;stops.append(stop)
    write('protocol.json',dict(lock=complete(),script=sha(__file__),eval_onnx={k:sha(f) for k,f in zip(tags,files)},
        ids=matrix,stops=stops,poses=poses.tolist(),steps=TICKS,sim_only=True,promotable=False,continue_training=False))
    d=e.scene['robot'].data
    term=e.command_manager.get_term('base_velocity')
    cmds=gpu(cmds).repeat(1,len(tags),1)
    term.fixed=cmds[0]
    p=gpu(poses).repeat(len(tags),1)
    d.default_root_pose.torch[:]=p
    x=latest(e.reset()[0])
    o=e.scene.env_origins.clone()
    torch.testing.assert_close(d.root_link_pos_w.torch-o,p[:,:3],atol=2e-4,rtol=0)
    a=[]
    for t in range(TICKS):
        inputs=x.cpu().numpy().reshape(3,N,-1)
        actions=gpu(np.vstack([s.run(None,{k:v})[0] for s,k,v in zip(models,names,inputs)]))
        x,done=step(e,term,cmds,t,x,actions)
        g=d.projected_gravity_b.torch
        roll=torch.atan2(-g[:,1],-g[:,2])
        tilt=(-g[:,2]).clamp(-1,1).acos()
        foot=d.body_com_pos_w.torch[:,e.i01_b]-o[:,None,:]
        f=e.scene['contact_forces'].data.net_forces_w.torch[:,e.i01_s,2].abs()
        a.append(torch.cat([d.root_lin_vel_b.torch[:,:2],d.root_ang_vel_b.torch[:,2:3],roll[:,None],tilt[:,None],
            (f>5).float(),done[:,None],d.root_link_pos_w.torch-o,foot.flatten(1),d.joint_pos.torch[:,e.i01_j[:12]]],1))
        if t%300==0:print('HOLDOUT',t,flush=True)
    data=torch.stack(a).cpu().numpy()
    assert data.shape==(TICKS,len(tags)*N,37) and np.isfinite(data).all()
    np.savez_compressed('trace.npz',data=data)
    rows=[]
    for m,tag in enumerate(tags):
        for i,(k,cmd,r) in enumerate(matrix):
            lane=lanes[k]
            n=stops[i];v=data[:n+100,m*N+i]
            bad=np.flatnonzero(v[:,9])
            end=int(bad[0]) if len(bad) else len(v)
            z=dict(tag=tag,lane=lane.name,cmd=cmd,trial=r,early=bool(len(bad)),end=end)
            if k:
                s=v[:end]
                feet=s[:,13:25].reshape(end,4,3)
                x,y,h=feet[:,:,0],feet[:,:,1]-lane.y,feet[:,:,2]
                fm=(x>=lane.exit)&(np.abs(h-.086-lane.end)<=.05)&(np.abs(y)<=2)
                support=s[:,5:9]>.5
                touch=not lane.angle or bool(np.all(((x>1.3)&(x<4.3)&support).sum(0)>=10))
                valid=not len(bad) and touch and not (np.abs(y)>2.).any()
                on=(s[:,10]>=1.)&(s[:,10]<lane.exit)
                z.update(reached=bool(valid and streak(fm.all(1))),supported=bool(valid and streak((fm&support).all(1))),
                    single=int(((support.sum(1)==1)&on).sum()),air=int(((support.sum(1)==0)&on).sum()))
            elif not len(bad):
                t=v[150:n]
                z.update(velocity=t[:,:3].mean(0).tolist(),roll=float(np.rad2deg(t[:,3].mean())),tilt95=float(np.rad2deg(np.percentile(t[:,4],95))),
                    contact=t[:,5:9].mean(0).tolist(),stop_abs=np.abs(v[-50:,:3]).mean(0).tolist())
            rows.append(z)
    assert len(set((z['tag'],z['lane'],tuple(z['cmd']),z['trial']) for z in rows))==N*len(tags)
    write('more.json',dict(protocol=sha('protocol.json'),npz=sha('trace.npz'),rows=rows))
    for tag in tags:
        for lane in ['flat','stair','ramp']:
            for speed in (speeds if lane!='flat' else [None]):
                g=[z for z in rows if z['tag']==tag and z['lane'].startswith(lane) and (not speed or z['cmd'][0]==speed)]
                print('EXT',tag,lane,speed,len(g),sum(z['early'] for z in g),sum(z.get('reached',0)for z in g),sum(z.get('supported',0)for z in g),flush=True)
if __name__=='__main__':launch(N*3,run)
