"""Verify the additional ONNX-only trials and report continuous metrics."""
from models import *
def main():
    x=ROOTD/'extra01'
    meta=read(x/'protocol.json')
    data=read(x/'more.json')
    assert meta['lock']==sha(ROOTD/'LOCK.sha256') and data['protocol']==sha(x/'protocol.json') and meta['script']==sha(ROOTD/'independent.py')
    assert data['npz']==sha(x/'trace.npz')
    a=np.load(x/'trace.npz',allow_pickle=False)['data']
    assert a.shape==(1450,864,37) and np.isfinite(a).all()
    t=data['rows'];assert len(t)==len(set((v['tag'],v['lane'],tuple(v['cmd']),v['trial']) for v in t))==864
    for i,r in enumerate(t):
        n=meta['stops'][i%288]+100
        idx=np.flatnonzero(a[:n,i,9]);end=int(idx[0]) if len(idx) else n
        assert r['early']==bool(len(idx)) and r['end']==end and r['cmd']==meta['ids'][i%288][1]
    result={}
    for k in ('parent','dag1','dag2'):
        assert meta['eval_onnx'][k]==sha(B/'export/policy.onnx' if k=='parent' else ROOTD/'fit01'/(k+'.onnx'))
        sub=[r for r in t if r['tag']==k]
        d={}
        f=[r for r in sub if r['lane']=='flat']
        d['flat_early']=sum(r['early'] for r in f)
        assert len(f)==64
        for cmd in sorted({tuple(r['cmd']) for r in f}):
            rows=[r for r in f if tuple(r['cmd'])==cmd];assert len(rows)==8
            ok=[r for r in rows if not r['early']]
            d[str(cmd)]={'complete':len(ok)}
            if ok:
                for key in ['velocity','roll','tilt95','stop_abs','contact']:
                    d[str(cmd)][key]=np.mean([r[key] for r in ok],0).tolist()
        for kind in ['ramp','stair']:
            for sp in [.4,.75]:
                rows=[r for r in sub if r['lane'].startswith(kind) and r['cmd'][0]==sp]
                assert len(rows)==(48 if kind=='ramp' else 64)
                d[kind+str(sp)]=dict(n=len(rows),early=sum(r['early'] for r in rows),reached=sum(r['reached'] for r in rows),
                    supported=sum(r['supported'] for r in rows),by_lane={s:sum(r['supported'] for r in rows if r['lane']==s) for s in sorted(set(r['lane'] for r in rows))})
        result[k]=d
        print(k,d['flat_early'],[(g,d[g]['early'],d[g]['supported']) for g in d if g.startswith(('ramp','stair'))])
    if not (x/'extra_table.json').exists():write(x/'extra_table.json',result)
    assert read(x/'extra_table.json')==result
    print(sha(x/'extra_table.json'))
if __name__=='__main__':main()
