"""SIM_ONLY. Bounded supervised fit with teacher-query aggregation. No PPO."""
from world import *
from torch.utils.tensorboard import SummaryWriter
import time
def complete():
    lock=ROOTD/'LOCK.sha256'
    assert lock.is_file() and not (ROOTD/'STOP').exists()
    for line in lock.read_text().splitlines():
        h,p=line.split('  ',1)
        assert h==sha(ROOTD/p),p
    return sha(lock)
def validate_replay(folder,tag,weight):
    r=read(folder/(tag+'.json'))
    assert r['model']==sha(weight) and r['tag']==tag and r['trace']==sha(folder/(tag+'.npz'))
    assert r['promotable'] is r['continue_training'] is False
    assert len(r['rows'])==len({v['idx'] for v in r['rows']})==NE
    for lane in lanes:
        assert sum(v['lane']==lane.name for v in r['rows'])==(162 if not lane.y else 8)
    return r['summary']
@torch.no_grad()
def collect(e,model,idx,rate,steps):
    ids,cmds,term,d,x,o=setup(e,30899+idx,steps,False)
    reset=torch.ones(len(x),dtype=torch.bool,device=e.device)
    oracle=Oracle(len(x))
    xs=[];ys=[];ms=[];deads=[];positions=[]
    start=time.time()
    for t in range(steps):
        if t%50==0:complete()
        label=oracle.label(x,reset)
        act=label if idx==0 else (1-rate)*model(x)+rate*label
        ok=(x[:,5]<-.65)&(label.abs().amax(1)<10.)&(x[:,25:41].abs().amax(1)<3.5)
        xs.append(x);ys.append(label);ms.append(ok)
        x,reset=step(e,term,cmds,t,x,act)
        deads.append(reset)
        positions.append(d.root_link_pos_w.torch[:,0]-o[:,0])
    mx=torch.stack(positions).amax(0)
    deaths=torch.stack(deads)
    mask=torch.stack(ms)
    # Remove the last 12 frames leading to a terminal condition.
    mask&=~fun.max_pool1d(fun.pad(deaths.float().T[:,None],(0,11)),12,stride=1).squeeze(1).bool().T
    if idx==0:mask&=(~deaths.any(0))[None,:]
    keep=mask.flatten()
    x=torch.stack(xs).reshape(-1,342)[keep]
    y=torch.stack(ys).reshape(-1,16)[keep]
    assert torch.isfinite(x).all() and torch.isfinite(y).all() and len(x)>steps*len(ids)*.4
    stats={}
    for k,lane in enumerate(lanes):
        m=gpu(ids)==k
        stats[lane.name]=dict(n=int(m.sum()),usable=int(mask[:,m].sum()),early=int(deaths[:,m].any(0).sum()),median_progress=float(mx[m].median()))
    item=dict(idx=idx,beta=rate,seed=30899+idx,n=len(x),steps=steps,stats=stats,seconds=time.time()-start)
    write(f'collection_{idx}.json',item)
    print('DATA',idx,len(x),'early',int(deaths.any(0).sum()),flush=True)
    return x,y
def save(model,tag,stage,data,step,loss):
    lock=complete()
    parent=load(P)['model_state_dict']
    changed=[k for k,v in model.state_dict().items() if not torch.equal(v.cpu(),parent[k])]
    assert changed and all(k.startswith(('him.actor.','head.f.')) for k in changed)
    name='HIM-P9500-D01-'+tag
    pt=Path(tag+'.pt')
    assert not pt.exists()
    torch.save(dict(model_state_dict=model.state_dict(),arm=tag,iter=step,parent=sha(P),contract=lock,
        policy_id=name,critic_status='parent_only_no_ppo',sim_only=True),pt)
    recovered=Student(pt).eval()
    x=data[::max(1,len(data)//732)][:700].cpu().numpy()
    with torch.no_grad():
        torch.onnx.export(recovered,(torch.from_numpy(x[:1]),),tag+'.onnx',input_names=['obs'],output_names=['actions'],
          opset_version=17,dynamic_axes={'obs':{0:'batch'},'actions':{0:'batch'}},dynamo=False)
    delta=parity(recovered,tag+'.onnx',x)
    assert len(x)>=512 and delta<1.e-5
    write(tag+'.manifest.json',dict(tag=tag,policy_id=name,student=sha(P),teacher=sha(T),pt=sha(pt),onnx=sha(tag+'.onnx'),
        stage=stage,loss=loss,lock=lock,parity=delta,n=len(x),updates=step,changed=changed,actual_runtime_flags=U,
        encoder_cmd_blind=True,history='newest_first',obs=342,actions=16,sim_only=True,continue_training=False,promotable=False))
    print('SAVED',tag,step,delta,sha(pt),flush=True)
def run(e):
    complete()
    check(e)
    par=preflight()
    base=validate_replay(ROOTD/'baselines','parent',P)
    teacher=validate_replay(ROOTD/'baselines','teacher',T)
    assert teacher['early']<base['early'] and teacher['stair'][2]>base['stair'][2]
    torch.manual_seed(9301)
    net=Student().cuda().eval()
    net.him.actor.requires_grad_(True)
    net.head.f.requires_grad_(True)
    ps=[v for v in net.parameters() if v.requires_grad]
    opt=torch.optim.AdamW(ps,lr=.00035,weight_decay=0.,fused=True)
    batches=[];stepid=0
    board=SummaryWriter('tb',flush_secs=3)
    for stage,(name,beta,steps,epochs,lr) in enumerate(stages):
        complete()
        x,y=collect(e,net,stage,beta,steps)
        batches.append((x,y))
        if stage==0:allx,ally=x,y
        else:allx,ally=(torch.cat(t,0) for t in zip(*batches))
        batch=2048
        for ep in range(epochs):
            complete()
            order=torch.randperm(len(allx),device='cuda')
            losses=[]
            for group in opt.param_groups:group['lr']=lr*(.12+.88*(1+math.cos(math.pi*ep/epochs))*.5)
            for i in order.split(batch):
                pred=net(allx[i])
                mse=(pred-ally[i]).square().mean(0)
                loss=mse[:12].mean()+.45*mse[12:].mean()
                opt.zero_grad(set_to_none=True);loss.backward()
                torch.nn.utils.clip_grad_norm_(ps,2.,foreach=True)
                opt.step()
                losses.append(mse.detach());stepid+=1
            err=torch.stack(losses).mean(0).sqrt()
            assert torch.isfinite(err).all()
            leg=float(err[:12].mean());wheel=float(err[12:].mean())
            board.add_scalar('imitation/leg_rmse_rad',leg*.25,stepid)
            board.add_scalar('imitation/wheel_rmse_rad_s',wheel*10.,stepid)
            board.add_scalar('data/frames',len(allx),stepid)
            board.add_scalar('data/teacher_mix',beta,stepid)
            if ep%4==0 or ep==epochs-1:print('FIT',name,ep+1,epochs,stepid,leg,wheel,flush=True)
        save(net,name,stage,x,stepid,[leg,wheel])
    board.close()
    write('finished.json',dict(lock=complete(),stages=stages,steps=stepid,preflight=par))
stages=[('bc',1.,600,24,.00035),('dag1',.55,500,10,.00016),('dag2',.15,500,8,.000095)]
if __name__=='__main__':
    assert len(sys.argv)==1
    write('protocol.json',dict(policy_id='HIM-P9500-D01',actual_runtime_flags=U,teacher_pt=sha(T),student_pt=sha(P),teacher_yaml=sha(W/'package/params/deploy.yaml'),
       teacher_flags=dict(heading_error=0,command_phase=True,brake_hold=False),mapping='instantaneous unsaturated PD torque at measured state',
       terrains=[l.info() for l in lanes],stages=stages,sim_only=True,seed=9301,envs=1024,hold=True,promotable=False,continue_training=False,lock=complete()))
    launch(1024,run)
