"""Read-only audit of the stage reports and closed-loop data. No training imports."""
from pathlib import Path
import json,sys,hashlib,numpy as np,torch
root=Path(__file__).resolve().parent
def read(p):
    v=json.loads(p.read_bytes());json.dumps(v,allow_nan=False)
    return v
def sha(p):
    with p.open('rb')as f:return hashlib.file_digest(f,'sha256').hexdigest()
def check(folder,n,which):
    q=root/folder;contract=read(q/'contract.json')
    assert sha(root/'TRAIN.sha256')==contract['contract']
    report=read(q/f'round_{n:03}.json')
    assert report['round']==n and report['updates']==1400*n and not report['promotable']
    phase=report[which];key=phase['tag']
    assert (key==('student_' if which=='original'else 'avg_')+f'{n:03}')
    meta=read(q/(key+'.runtime.json'))
    assert meta['sim_only'] and not meta['promotable'] and not meta['teacher_at_inference']
    assert meta['actual_runtime_flags']==contract['runtime']==contract['actual_runtime_flags']
    assert meta['state_sign']==meta['target_sign']==[1]*16
    assert phase['model']==meta['model_sha']==sha(q/(key+'.pt'))
    assert phase['onnx']==meta['onnx_sha256']==sha(q/(key+'.onnx'))
    assert meta['parent_pt']==contract['parent_sha']
    par,=[Path(f)for f,h in contract['source'].items() if h==meta['parent_pt']]
    assert sha(par)==contract['parent_sha'] and sha(par.with_suffix('.onnx'))==meta['parent_onnx']
    def load(f):return torch.load(f,weights_only=True,map_location='cpu')['model_state_dict']
    p,b=load(par),load(q/(key+'.pt'))
    assert set(p)==set(b) and all(v.isfinite().all() for v in b.values())
    changed=[k for k in p if not torch.equal(p[k],b[k])]
    assert changed and all(k.startswith(('head.f.','him.actor.')) for k in changed)
    counts={}
    for suffix,h,count in [('_screen','screen_sha',824),('','fixed_sha',274)]:
        file=q/(key+suffix+'.json');a=read(file)
        assert sha(file)==phase[h] and len(a['rows'])==count and sha(file.with_suffix('.npz'))==a['trace']
        if suffix:screen=a
        else:fixed=a
    assert min(meta['parity_frames'],len(screen['rows']))>=512
    assert max([meta['parity_max_abs_err']]+screen['parity_max'])<1e-5
    x=np.load(q/(key+'_screen.npz'))['data']
    assert np.isfinite(x).all() and x.shape==((3200 if n==64 else 1800),824,50)
    for i,r in enumerate(screen['rows']):
        trial=x[:r['end']+100,i]
        assert bool(trial[:,0].any())==r['early']
        if r['kind'] not in ['student','flat57']:continue
        c=tuple(r['cmd']);unit=r['kind']+str(c)
        u=counts.setdefault(unit,dict(n=0,high=0,early=0,hip_ok=0,tracks=0,z=[]))
        u['n']+=1
        if r['early']:
            u['early']+=1;assert not r['high'];continue
        body=trial[150:-100,3]
        levels=np.percentile(body,[5,50])
        moving=(abs(c[1])+abs(c[2]))>0
        low=np.lib.stride_tricks.sliding_window_view(body<.4,10).all(1).any()
        high=bool((.42 if moving else .43)<=levels[1]<=.465 and levels[0]>=(.40 if moving else .42)
                 and not low and .42<=np.median(trial[-40:,3])<=.465)
        assert high==r['high'] and abs(levels[1]-r['height'])<1e-6
        u['high']+=int(high);u['hip_ok']+=int(r['hip_ok']);u['tracks']+=int(r['track']);u['z'].append(r['height'])
    assert len(counts)==40 and all(z['n']==8 for z in counts.values())
    for name in ['student','flat57']:
        assert sum(z['high']for k,z in counts.items() if k.startswith(name))==phase['summary'][name]['high']
    return dict(tag=key,sha=phase['onnx'],changed=changed,cmds=counts,summary=phase['summary'],high_posture=phase['high'],
          screen_pass=phase['complete_screen'],fixed_floor=phase['fixed_floor'],old_pass=phase['fixed_counts'],fixed_bad=phase['fixed_flat_early'],
          sim_only=True,promotable=False,continue_training=False)
if __name__=='__main__':
    print(json.dumps(check(sys.argv[1],int(sys.argv[2]),sys.argv[3] if len(sys.argv)>3 else 'original'),allow_nan=False,indent=2))
