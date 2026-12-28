"""Generate D05 schedule diff in an isolated directory and compare all CPU command tensors. No trainer launched."""
from pathlib import Path
import numpy as np,math,hashlib,ast,json,difflib
from dataclasses import dataclass
from types import SimpleNamespace
if not __debug__:raise RuntimeError('assertions required')
home=Path('/home/robot')
d4=home/'as2w-him-p9500-d04-20261228'
d3=home/'as2w-him-p9500-d03-20261228'
d1=home/'as2w-him-p9500-distill-20261228'
target=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
inputs={d4/'samples4.py':'74394ca43bbddf7e8c1e32707d4813943076eba172dda36ab340e76a6ddc6a14',
        d4/'setup4.py':'e3e237bb691d8d3ea701224b0ca27a69271864af4ff8a1e9693cb3a2e49c765c',
        d1/'world.py':'584460f29a63e2ca366f820cbdcb9eb382774390bc70d702f48f0ca948a6f6b7',
        d3/'train_env.py':'626c3489a05ebadd07e23a1faf51478fdacbb24ca93d11d63d48f52d7b0a7404'}
for p,h in inputs.items():assert sha(p)==h,p
src=(d4/'samples4.py').read_text()
patch="""    # D05: course commands only. No actor inputs or controller changes.
    # Do not draw from the original RNG. Use equal plus/minus and retain straight descents.
    yrng=np.random.default_rng(620530+rnd)
    for lane,angle in [(4,-10),(5,-15),(6,-20)]:
        assert lanes[lane].angle==angle
        cand=yrng.permutation(np.flatnonzero(sweeps[order]==lane))
        for i,j in enumerate(cand[:12]):
            speed=float(cmds[50,j,0]); assert .379<speed<.801
            sign=1 if (i+rnd)%2==0 else -1
            level=yrng.uniform(.35,1.)
            # 4 equal windows, bounded 1:2:1 yaw pulses. Nominal timing only.
            start=50+round(50*(yrng.uniform(1.58,1.94)-poses[j][0])/speed)
            width=int(yrng.integers(12,25))
            pattern=np.repeat(np.array([1.,-1.,-1.,1.]),width)
            if (i//2)%2:pattern[width:2*width]=0.;pattern[-width:]=0.
            assert np.all(cmds[start:start+len(pattern),j,0]>0)
            cmds[start:start+len(pattern),j,2]=sign*level*pattern
"""
anchor='    # Whole episodes are assigned'
assert src.count(anchor)==1
new=src.replace(anchor,patch+anchor)
# Coverage in kept labels, not just requested commands. Do not silently drop a whole descending lane.
key='    flat=mat.reshape(-1,365)'
assert src.count(key)==1
new=new.replace(key,"""    down_curve={}
    for lane in [4,5,6]:
        eligible_yaw=keep&(ids[None,:]==lane)&(mat[:,:,358]==2)&(np.abs(mat[:,:,8])>.05)
        n=int(eligible_yaw.any(0).sum())
        down_curve[lanes[lane].name]=dict(episodes=n,frames=int(eligible_yaw.sum()))
        assert n>=6,('insufficient retained downhill-turn episodes',lane,n)
"""+key).replace('info=dict(rnd=rnd,seed=seed,steps=H4','info=dict(down_curve=down_curve,rnd=rnd,seed=seed,steps=H4')
compile(new,'samples4.py','exec')
diff=''.join(difflib.unified_diff(src.splitlines(True),new.splitlines(True),'a/samples4.py','b/samples4.py'))
(target/'schedule.patch').write_text(diff)
# Execute the pinned CPU generation functions without importing the GPU simulator.
world=(d1/'world.py').read_text()
exec(world[world.index('@dataclass'):world.index('def course(cfg):')])
for k,h in enumerate([15,18,-15,-18]):
    n=20;y=[40.,45.,-40.,-45.][k]
    lanes.append(Lane(f'long{h:+}',y,0,h/100,max(0.,-h*n/100),max(0.,h*n/100),7.3))
setup=(d4/'setup4.py').read_text()
exec(setup[setup.index('def spawn('):setup.index('def native_push(')])
N4=1024;H4=1800
gpu=np.asarray
torch=SimpleNamespace(as_tensor=lambda x,device:np.asarray(x))
def fn(code):
    x={}
    exec(code[code.index('def schedule4('):code.index('def phase(')],globals(),x)
    return x['schedule4']
base=fn(src);trial=fn(new)
report=[]
for rnd in range(64):
    a=base(rnd);b=trial(rnd)
    for i in (0,1,2,4,5,6):assert np.array_equal(a[i],b[i])
    x=a[3];y=b[3];down=np.isin(a[0],[4,5,6])
    assert x.shape==y.shape==(1801,1024,3) and np.isfinite(y).all()
    assert np.array_equal(x[:,:,:2],y[:,:,:2]) and np.array_equal(x[:,~down,2],y[:,~down,2])
    assert not x[:,down,2].any() and np.max(abs(y[:,:,2]))<=1
    changed=(y[:,:,2]!=x[:,:,2]).any(0)
    assert changed.sum()==36 and np.all(y[:,changed,2].sum(0,dtype=np.float64)==0)
    for lane in [4,5,6]:
        z=y[:,(a[0]==lane)&changed,2]
        sign=z[np.argmax(z!=0,axis=0),np.arange(z.shape[1])]
        assert sum(sign>0)==sum(sign<0)==6
    report.append(dict(rnd=rnd,down=int(down.sum()),yaw=int(changed.sum()),frames=int((y[:,changed,2]!=0).sum())))
result=dict(sim_only=True,training_started=False,promotable=False,physical_validation=False,
    input_hash={str(k):v for k,v in inputs.items()},patch=sha(target/'schedule.patch'),tested=report)
(target/'precheck.json').write_text(json.dumps(result,indent=1))
print('COMMAND_ONLY_PASS',len(report),'per round',report[0]['down'],report[0]['yaw'],result['patch'])
