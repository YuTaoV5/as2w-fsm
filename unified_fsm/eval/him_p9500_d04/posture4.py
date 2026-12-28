"""Per-command check on a signed D04 replay. Runs on CPU, no robot or Isaac imports."""
import json,sys,hashlib,collections
from pathlib import Path
import numpy as np
base=Path(__file__).resolve().parent
def sha(p):
    with p.open('rb')as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read(p):
    obj=json.loads(p.read_bytes());json.dumps(obj,allow_nan=False);return obj
def group(x,rows,i):
    g=rows[i:i+8];cmd=g[0]['cmd'];k=g[0]['kind']
    assert all(v['cmd']==cmd and v['kind']==k for v in g) and len(set(v['seed']for v in g))==8
    record=dict(command=cmd,high=sum(v['high']for v in g),hip_ok=sum(v['hip_ok']for v in g),
          early=sum(v['early']for v in g),track=sum(v['track']for v in g),passed=sum(v['passed']for v in g))
    if record['early']:return record
    end=g[0]['end'];a=x[:end+100,i:i+8];steady=a[150:end]
    def med(u):return np.median(np.median(u,0),0).tolist()
    drop=np.lib.stride_tricks.sliding_window_view(a[50:end,:,3]<.4,10,axis=0).all(-1)
    first=[round(np.flatnonzero(y)[0]/50,2)if y.any()else None for y in drop.T]
    # Joint measurements are read in model coordinates, state sign +1.
    record.update(hip=med(steady[:,:,20:32:3]),calf=med(steady[:,:,22:32:3]),speed=med(steady[:,:,32:35]),
      z_p05=round(float(np.median(np.percentile(steady[:,:,3],5,0)))*100,2),
      z_cm=round(med(steady[:,:,3])*100,2),stop_cm=round(med(a[-40:,:,3])*100,2),
      start_cm=[round(float(np.median(a[j,:,3]))*100,2)for j in (49,74,99,149,249)],
      first_200ms_low_s=first)
    if cmd[0]*cmd[2]!=0:
        record['both_axles_inner_bent_frac']=float(np.mean((steady[:,:,42:44]*np.sign(cmd[0]*cmd[2])>.025).all(-1)))
        record['offset_p95_cm']=np.percentile(abs(steady[:,:,44:47])*100,95,axis=(0,1)).tolist()
    return record
def measure(tag):
    q=base/'joint01';f=q/(tag+'_screen.json');p=f.with_suffix('.npz')
    data=read(f);assert sha(p)==data['trace']
    assert read(base/'audits'/(tag+'.json'))['sha']==data['onnx']==sha(q/(tag+'.onnx'))
    x=np.load(p)['data'];assert np.isfinite(x).all() and x.shape[1:]==(824,50)
    r=data['rows'];output=dict(sim_only=True,tag=tag,onnx=data['onnx'],screen_sha=sha(f),trace_sha=sha(p),
        order=['FL','FR','RL','RR'],start_cm_time_s=[0,.5,1,2,4],promotable=False,continue_training=False)
    for key,off in [('student',0),('flat57',160)]:
        output[key]=[group(x,r,j) for j in range(off,off+160,8)]
        assert sum(g['high']for g in output[key])==data['summary'][key]['high']
    fixed=read(q/(tag+'.json'))['rows']
    assert sum(v['lane']=='flat'for v in fixed)==162
    output['fixed_flat_early']=[dict(cmd=list(k),early=v)for k,v in collections.Counter(tuple(r['cmd'])for r in fixed if r['early']and r['lane']=='flat').items()]
    out={}
    for key,lanes in [('up',range(7,11)),('long_up',[15,16]),('down',range(11,15)),('long_down',[17,18]),('incline',[1,2,3]),('decline',[4,5,6])]:
        for j,speed in enumerate((.4,.6,.75)):
            a=[v for v in r if v['k']in lanes and v['cmd'][0]==speed]
            assert len(a)==8*len(lanes) and len(set((v['k'],v['seed'])for v in a))==len(a)
            z=[v['approach'] for v in a if v['approach']is not None]
            out[key+'_'+str(speed)]=dict(n=len(a),entry_measured=len(z),entry_cm=float(np.median(z)*100)if z else None,
                **{k:sum(v[k] for v in a) for k in ('early','entry_high','passed','top_high')})
    output['transfer']=out
    return output
if __name__=='__main__':
    print(json.dumps(measure(sys.argv[1]),allow_nan=False,indent=2))
