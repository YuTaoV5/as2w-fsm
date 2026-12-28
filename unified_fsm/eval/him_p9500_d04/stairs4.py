"""Post-hoc diagnostic on matched successful ascents. Does not change training or gates."""
from posture4 import base,read,sha,np,json,sys
def run(tag):
    group=[base/'zero01/zero',base/'joint01'/(tag+'_screen')]
    src=[read(p.with_suffix('.json')) for p in group]
    for d,p in zip(src,group):assert sha(p.with_suffix('.npz'))==d['trace'] and len(d['rows'])==824
    assert src[1]['onnx']==read(base/'audits'/(tag+'.json'))['sha']
    raw=[np.load(p.with_suffix('.npz'))['data'] for p in group]
    out=dict(tags=['D03_100',tag],traces=[s['trace'] for s in src],sim_only=True,promotable=False,order=['FL','FR','RL','RR'])
    for name,ids,exit in [('up',(7,8,9,10),2.8),('long_up',(15,16),7.3)]:
        paired=[]
        for j,(l,r)in enumerate(zip(src[0]['rows'],src[1]['rows'])):
            assert all(l[k]==r[k]for k in ['seed','cmd','kind','k'])
            if l['k']in ids and l['passed']and r['passed']:paired.append(j)
        assert len(paired)>=6
        rows=[]
        for m,x in enumerate(raw):
            diag=[]
            for j in paired:
                t=src[m]['rows'][j];y=x[:t['end']+100,j];y=y[(y[:,1]>=1.)&(y[:,1]<exit)]
                load=y[:,16:20]>0
                feet=y[:,4:16].reshape(-1,4,3);rel=(y[:,3,None]-feet[:,:,2]+.086)[load]
                assert len(y)>10 and abs(np.median(rel)-t['root_rel'])<1e-6
                calfs=y[:,22:32:3]
                support=(load.sum(1)>=3)|(load[:,0]&load[:,3])|(load[:,1]&load[:,2])
                diag.append(dict(root=float(np.median(rel)),low=float((rel<.34).mean()),
                   pitch95=t['pitch95'],deep_by_leg=(calfs<-1.9).mean(0).tolist(),
                   deep_any=float((calfs<-1.9).any(1).mean()),support=float(support.mean()),
                   airborne=float((load.sum(1)==0).mean()),wheel_abs=np.median(abs(y[:,38:42]),0).tolist()))
            rows.append({k:np.mean([n[k]for n in diag],0).tolist()for k in diag[0]})
        out[name]=dict(indices=paired,n=len(paired),per_episode_mean=rows)
    return out
if __name__=='__main__':print(json.dumps(run(sys.argv[1]),allow_nan=False,indent=2))
