"""D04 single-student, simultaneous replay; the student forward pass remains frozen structurally."""
from samples4 import *
from eval4 import screen
from flat_style import FlatStyle
STAGES=(1,4,8,16,24,32,40,48,56,64)
TOTAL=64
UPDATES=1400
def integrity():
    verify4();verify4('SAMPLE.sha256')
    return verify4('TRAIN.sha256')
def ensure(q):
    for a in q:
        assert a.dtype==torch.float32 and a.isfinite().all()
def config():
    return dict(id='HIM-P9500-D04-'+Path.cwd().name,contract=integrity(),parent_sha=sha(PP),source=sources(),
        teacher_order=['fsall16','P9500','D03_100','entry_and_exit','align_v1_gap_and_push'],runtime=U,actual_runtime_flags=U,
        envs=N4,steps=H4,groups=GROUPS,batch=COUNTS,max_rounds=TOTAL,stages=STAGES,updates_per_round=UPDATES,
        student='HIM342+Head24',learn=['him.actor','head.f'],fresh_critic_required=True,seed=9401,
        replay='initial expert bank 25 percent, latest collection 75 percent. Round 1 all demonstrator.',
        direct_teacher_fraction='whole episodes. round 0 teacher. DAgger student .18 to .75',
        opt='AdamW 0 decay, grad clip 1.5; imitation 1.8e-4 then cosine per round',
        routing='training only. approach fsall16, 10-tick onset and 32-tick reextension, no router in student',
        sim_only=True,hold=True,continue_training=False,promotable=False,dr=False)
def criterion(pred,b,q0,style):
    teacher=b[:,342:358]
    error=pred-teacher
    per=fun.smooth_l1_loss(pred,teacher,reduction='none',beta=.32)
    legs=per[:,:12].mean(1)
    wheels=per[:,12:].mean(1)
    # Actual high-pose state is judged only in closed loop. A train-only reference on
    # straight and stop commands penalizes leg targets that would encourage crouching.
    pose=q0+pred[:,:12]*.25
    moving=b[:,6].abs()>.05
    mode=moving.long()+(b[:,6]<-.05).long()
    pos=style.distance(pose,mode)
    signed=pose[:,[5,11]]-pose[:,[2,8]]
    diff=fun.smooth_l1_loss(signed,b[:,362:364],beta=.08,reduction='none').mean(1)
    stable=b[:,360];arc=b[:,361]
    total=legs+.48*wheels+.165*stable*pos+.32*arc*diff
    stats=torch.stack([total.mean(),legs.mean(),wheels.mean(),(stable*pos).sum()/stable.sum().clamp_min(1),
        (arc*diff).sum()/arc.sum().clamp_min(1),error[:,:12].square().mean().sqrt()*.25,error[:,12:].square().mean().sqrt()*10])
    return total.mean(),stats.detach()
def eligible(bank):
    kept=[]
    for i,p in enumerate(bank):
        gap=((p[:,342:354]-p[:,41:53])*.25).abs().amax(1)
        limit=(.22,.38,.38,.22,.22)[i]
        q=p[gap<=limit]
        assert len(q)>=600 and q[:,359].eq(1.).all() and q[:,358].eq(i).all()
        kept.append(q)
    return kept
def fit(net,opt,ps,origin,pools,rnd,board,style,offset):
    count=0
    q0=gpu(F['q0'][:12])
    bank=[v.cuda() for v in eligible(pools)]
    anchor=bank if rnd==1 else [v.cuda() for v in eligible(origin)]
    lr=.00018 if rnd==1 else .000025+.00009*(.5+.5*math.cos(math.pi*(rnd-2)/(TOTAL-2)))
    samples=[]
    for u in range(UPDATES):
        if u%200==0:integrity()
        for pg in opt.param_groups:pg['lr']=lr*(.36+.64*(1.+math.cos(math.pi*u/UPDATES))*.5)
        mix=[]
        for k,n in enumerate(COUNTS):
            for block,w in [(anchor[k],n//4),(bank[k],n-n//4)]:
                mix.append(block[torch.randint(len(block),(w,),device=block.device)])
        b=torch.cat(mix)
        if u==0:
            assert torch.isfinite(b).all()
            assert torch.bincount(b[:,358].long(),minlength=5).tolist()==list(COUNTS)
        pred=net(b[:,:342])
        loss,st=criterion(pred,b,q0,style)
        opt.zero_grad(set_to_none=True);loss.backward()
        grad=nn.utils.clip_grad_norm_(ps,1.5,error_if_nonfinite=True)
        opt.step();samples.append(st);count+=1
        if count%200==0:
            out=torch.stack(samples[-200:]).mean(0).tolist()
            assert np.isfinite(out).all()
            for j,k in enumerate(['total','leg','wheel','pose','bend','leg_rms_rad','wheel_rms_rad_s']):
                board.add_scalar('fit/'+k,out[j],offset+count)
            board.add_scalar('fit/lr',opt.param_groups[0]['lr'],offset+count)
            board.flush()
            if count in [200,UPDATES]:print('FIT',rnd,count,'loss',np.round(out,5),flush=True)
    ensure(ps)
    return torch.stack(samples).mean(0).tolist()
def export4(net,tag,round_id,seed_input,source_ids):
    pt=Path(tag+'.pt');op=Path(tag+'.onnx')
    assert not pt.exists() and not op.exists()
    original=load(PP)['model_state_dict']
    changes=[k for k,v in net.state_dict().items()if not torch.equal(v.cpu(),original[k])]
    assert changes and all(k.startswith(('him.actor.','head.f.')) for k in changes)
    name='HIM-P9500-D04-'+Path.cwd().name+'-'+tag
    spec=integrity()
    atomic_save(pt,dict(model_state_dict=net.state_dict(),policy_id=name,parent=sha(PP),sim_only=True,round=round_id,training_contract=spec,
                        critic_status='stale; recalibrate before PPO',sources=source_ids))
    restore=Student(pt).eval()
    torch.onnx.export(restore,(torch.from_numpy(seed_input[:1]),),str(op),input_names=['obs'],output_names=['actions'],
      dynamic_axes={'obs':{0:'batch'},'actions':{0:'batch'}},opset_version=17,dynamo=False)
    gap=parity(restore,op,seed_input)
    assert len(seed_input)>=512 and gap<1e-5
    m=read(PP.with_suffix('.runtime.json'))
    m.update(policy_id=name,ckpt=str(pt.resolve()),model_sha=sha(pt),onnx_sha256=sha(op),onnx_bytes=op.stat().st_size,
      parity_max_abs_err=gap,parity_frames=len(seed_input),parent_pt=sha(PP),parent_onnx=sha(PON),mode='dagger'if not source_ids else 'average',
      training_contract=spec,averaged_sources=source_ids,critic='stale; recalibrate before PPO',teacher_sources=sources(),
      sim_only=True,promotable=False,continue_training=False,hold=True,teacher_at_inference=False,phase_at_inference=False)
    write(tag+'.runtime.json',m)
    assert m['actual_runtime_flags']==U
    return op
def compare(e,net,fs,bank,tag,rnd,probe,board,parents=None):
    path=export4(net,tag,rnd,probe,parents)
    r=screen(e,tag+'_screen',path,net,fs,bank,3200 if rnd==TOTAL else 1800)
    ext='avg' if parents else 'test'
    s=r['summary']
    for group,sub in s.items():
        for metric,value in sub.items():
            if value is not None:board.add_scalar(ext+'/'+group+'/'+metric,value,rnd)
    for key in ['high_posture','transition_high','complete_screen']:board.add_scalar(ext+'/gate/'+key,int(r[key]),rnd)
    board.flush()
    rates=[s[g]['passed']/s[g]['n']for g in ['up','down','long_up','long_down','incline','decline','push']]
    rates.append(s['student']['high']/s['student']['n'])
    # Preserve the original flat+terrain matrix in addition to the extended independent matrix.
    sess=session(path)
    def run(x):return gpu(sess.run(None,{'obs':x.cpu().numpy()})[0])
    p=evaluate(e,tag,run)
    old=read(tag+'.json')
    assert len(old['rows'])==274 and old['model']==sha(tag+'.pt') and old['trace']==sha(tag+'.npz')
    assert parity(Student(Path(tag+'.pt')),path,p[::6])<1.e-5
    g=old['summary'];counts={pref:sum(val[2]for k,val in g['cases'].items()if k.startswith(pref))for pref in ('ramp+','ramp-','stair+','stair-')}
    floor=g['flat_early']<=3 and counts['ramp+']>=7 and counts['ramp-']==24 and counts['stair+']==counts['stair-']==32
    return dict(tag=tag,model=sha(tag+'.pt'),onnx=sha(path),summary=s,high=r['high_posture'],complete_screen=r['complete_screen'],
           spread=max(rates)-min(rates),fixed_flat_early=g['flat_early'],fixed_counts=counts,fixed_floor=floor,sim_only=True,
           screen_sha=sha(tag+'_screen.json'),fixed_sha=sha(tag+'.json'),continue_training=False,promotable=False)
def run(e):
    torch.manual_seed(9401)
    conf=config();write('contract.json',conf)
    teacher=R4/'demo01'
    receipt=read(teacher/'data.json')
    assert receipt['sha']==sha(teacher/'teacher.pt') and receipt['sample_lock']==verify4('SAMPLE.sha256')
    origin=load(teacher/'teacher.pt')
    assert origin['sources']==conf['source'] and origin['core']==verify4()
    first=origin['pools'];ensure(first)
    net=Student(PP).cuda().eval();base=Student(PP).cuda().eval()
    fs=Flat57(FM);bank=Flat57(AM);style=FlatStyle(Z/'posture_data/targets.json','cuda')
    net.him.actor.requires_grad_(True);net.head.f.requires_grad_(True)
    ps=[v for v in net.parameters()if v.requires_grad]
    opt=torch.optim.AdamW(ps,lr=.00018,weight_decay=0.,fused=True)
    out=R4/'tb'/Path.cwd().name
    out.mkdir(exist_ok=False)
    board=SummaryWriter(str(out),flush_secs=5)
    anchor=None
    prior=read(R4/'zero01/zero.json')['summary']
    for kind,group in prior.items():
        for key,v in group.items():
            if v is not None:board.add_scalar('test/'+kind+'/'+key,v,0)
    board.flush();print('LONG_START',conf['id'],conf['contract'],flush=True)
    steps=0
    for rnd in range(1,TOTAL+1):
        now=time.time();integrity()
        if rnd==1:pools,meta=first,origin['meta']
        else:pools,meta=collect(e,net,base,fs,bank,rnd-1)
        meta=dict(meta,eligible=[len(v)for v in eligible(pools)])
        write(f'collect_{rnd:03}.json',meta)
        assert sum(v['episodes'] for v in meta['by'].values())==N4 and min(v['episodes'] for v in meta['by'].values())>=6
        board.add_scalar('data/early',meta['early'],rnd)
        for k,v in meta['groups'].items():
            board.add_scalar('data/'+k+'_frames',v['frames'],rnd)
            board.add_scalar('data/'+k+'_student',v['student'],rnd)
        loss=fit(net,opt,ps,first,pools,rnd,board,style,steps)
        steps+=UPDATES
        name=f'student_{rnd:03}'
        if rnd%4==0 or rnd==1:
            atomic_save(f'resume_{rnd:03}.pt',dict(model_state_dict=net.state_dict(),optimizer=opt.state_dict(),round=rnd,
                 rng=torch.cuda.get_rng_state(),contract=conf,updates=steps,sim_only=True))
        info=dict(round=rnd,updates=steps,raw_environment_steps=rnd*N4*H4,fit=loss,sim_only=True,continue_training=rnd<TOTAL,promotable=False)
        if rnd in STAGES:
            probe=torch.cat([v[:160,:342] for v in pools]).contiguous().numpy()
            status=compare(e,net,fs,bank,name,rnd,probe,board);info['original']=status
            if rnd>=8 and status['spread']>.20 and anchor:
                # One predeclared equal-weight diagnostic. Never overwrite the live student.
                prev=Student(Path(anchor+'.pt'));sd=prev.state_dict()
                with torch.no_grad():
                    for k,v in net.state_dict().items():
                        if k.startswith(('him.actor.','head.f.')):sd[k].lerp_(v.cpu(),.5)
                        else:assert torch.equal(sd[k],v.cpu())
                    prev.load_state_dict(sd)
                info['average']=compare(e,prev.cuda(),fs,bank,f'avg_{rnd:03}',rnd,probe,board,[sha(anchor+'.pt'),status['model']])
                del prev
            anchor=name
        info.update(seconds=time.time()-now,contract=integrity())
        write(f'round_{rnd:03}.json',info);board.add_scalar('data/seconds',info['seconds'],rnd);board.flush()
        print('ROUND_DONE',rnd,steps,round(info['seconds'],1),flush=True)
    board.close()
    write('END.json',dict(rounds=TOTAL,complete_training=True,updates=steps,sim_only=True,continue_training=False,promotable=False))
if __name__=='__main__':boot(run)
