from recover4 import *
import json
root=Path(__file__).resolve().parent
def run():
    bank=center_table(root/'demo01/teacher.pt')
    src=root.parent/'as2w-him-p9500-d02-20261228/sample01/train.pt'
    with src.open('rb') as f:assert hashlib.file_digest(f,'sha256').hexdigest()=='5377530dd7d702b75b67ac089427ddbf63370c06905e601a19a6e911c9cadeb7'
    data=torch.load(src,weights_only=True,map_location='cpu',mmap=True)
    x=data['x'][:,:57]
    keep=(data['lane']==0)&(x[:,7:9].abs().amax(1)<1e-5)&(x[:,6]>=.8)&(x[:,5]<-.97)
    x=x[keep];q0=x.new_tensor([-.15,.6,-1.2,.15,.6,-1.2]*2)
    h=fk(q0+x[:,9:21]);low=h<.408
    yes=torch.ones_like(low);no=~yes;g=no.long()
    ok=mask(x,yes,g,yes,h,60)
    for z in [mask(x,no,g,yes,h,60),mask(x,yes,g+1,yes,h,60),mask(x,yes,g,no,h,60),mask(x,yes,g,yes,h,0),
              mask(x,yes,g,yes,h*0+.45,60),mask(x,yes,g,yes,h*0+.29,60)]:assert not z.any()
    act,good=relabel(x,bank);old=x[:,41:57]
    assert torch.isfinite(act).all()
    delta=(act-old).abs().amax(0)
    assert delta[:12].max()*.25<.08001 and delta[12:].max()<.15001
    stats=[]
    for a,b in [(.4,.50),(.5,.65),(.65,.81)]:
        u=low&(x[:,6]>=a*2)&(x[:,6]<b*2)
        v=u&ok&good
        change=(fk(q0+.25*act[v,:12])-fk(q0+.25*old[v,:12]))*1000
        assert len(change)>100 and change.min()>.999
        stats.append(dict(low=int(u.sum()),kept=int(v.sum()),increase_mm=change.quantile(torch.tensor([.05,.5,.95])).tolist()))
    print(json.dumps(dict(sources=['D02 sample01','D04 teacher.pt'],simulation_only=True,promotable=False,
        diagnostics='Teacher target FK, historical states, not actual motion',counts=stats,actions=bank.tolist(),
        max_leg_step_rad=float(delta[:12].max()*.25),max_wheel_step_rad_s=float(delta[12:].max()*10)),indent=2,allow_nan=False))
if __name__=='__main__':run()
