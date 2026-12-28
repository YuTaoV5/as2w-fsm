"""Independent checks from the pinned scores. python report.py [evidence]"""
from pathlib import Path
from collections import Counter
from statistics import median
import csv,json,sys,hashlib,math
base=Path(__file__).resolve().parent
path=Path(sys.argv[1]) if len(sys.argv)>1 else base
if not __debug__:raise ValueError("do not disable checks")
hashfile=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def read(n):
    f=path/n/'results.json'
    if not f.is_file():f=path/(n+'.json')
    d=json.loads(f.read_text(encoding='utf8'))
    assert d['policy']==hashfile(base/'pp5.py') and d['sim_only'] and not d['promotable'] and not d['continue_training']
    json.dumps(d,allow_nan=False)
    return d
groups=dict(descend='a a0 b b0 turn chatter pulse slow slowturn brake mixed zero wideA wideB wideturn restart rbrake lowhigh highlow square widebrake',reverse='rev revturn',ascending='climb climbturn',stairs='up45 up60 up80 upturn upcurve upflip',chain_pair='chain chainB',stops='after afterB upstop',flat='flatstop flatback flatyaw flatturn flatvy flatarc flatstop2 flatpulse flatflip')
cases=sum([s.split()for s in groups.values()],[])
assert len(cases)==len(set(cases))==45
groups.update(traces='a b',no_wz='a0 b0',reversal='turn chatter pulse square',stairs_turn='upturn upcurve upflip',slow_only='slow slowturn',slope_stops='after afterB',stopB='afterB',top_stop='upstop',straight_stairs='up45 up60 up80',all=' '.join(cases))
def fstat(rr,k,scale=1,fn=median):
    x=[r[k]for r in rr if k in r and r[k]!=None]
    return round(float(fn(x))*scale,5) if x else None
def stats(rr):
    return dict(n=len(rr),ok=sum(i['ok']for i in rr),falls=sum(i['end']=='fall'for i in rr),edge=sum(i['end']=='edge'for i in rr),
        timeout=sum(i['end']=='timeout'for i in rr),other=sum(i['end']=='miss'for i in rr),
        wheel20=sum(i['fulltrip']for i in rr),ok_without_wheel20=sum(i['ok']and not i['fulltrip']for i in rr),
        n_window=sum('span'in i for i in rr),span_cm=fstat(rr,'span',100),height_cm=fstat(rr,'h',100),
        stop_tail_ok_cm=fstat([i for i in rr if i['ok']and i['stop_t']is not None],'tailh',100),tail_cm=fstat(rr,'tailh',100),
        min_tail_cm=fstat(rr,'tailh',100,min),stop_drift_max_cm=fstat(rr,'stop_abs_xy',100,max),
        last05_peak_vx=fstat(rr,'stop_v',1,max),max_tilt=fstat(rr,'tilt',1,max),max_mix_leg_step=fstat(rr,'mix_q',1,max),
        max_transition_leg_step=fstat(rr,'peak_during',1,max),max_transition_wheel_step=fstat(rr,'peak_wduring',1,max),
        max_leg_step=fstat(rr,'peak_step',1,max),max_wheel_step=fstat(rr,'peak_wstep',1,max),
        max_wheel_dq=fstat(rr,'full_dq',1,max),n_switch=sum(i['nblend']>0 for i in rr),max_switch=fstat(rr,'switches',1,max),
        yawerr=fstat(rr,'yawerr'),vxerr=fstat(rr,'vz'),filtered_cmd_error=fstat(rr,'yawcmd_mae'))
sheets=[];g={};rawsha='0a7eb83504e6b73931fd5341a6c07c129be17c956f0062a702c1a055827c0c82'
for world in ('mesh','gui'):
    d=read('final5'+world)
    assert d['models']['s032']==rawsha and d['probe']==hashfile(base/'verify_pp5.py') and d['full_suite']
    assert d['mesh']==(world=='mesh') and d['gui']==hashfile(base/'gui_prefix.csv')
    assert d['policy_id']=='HIM-D04-032-PP5-'+world.upper()
    r=d['rows']
    get={(i['mode'],i['case'],i['seed']):i for i in r}
    modes=['raw','hard','pp5']
    assert len(r)==len(get)==1080 and set(get)=={(m,c,i)for m in modes for c in cases for i in range(12041,12049)}
    for k in r:
        if k['mode']!='pp5':continue
        assert k['peak_during']<=.080001 and k['peak_wduring']<=3.500001 and k['weight_step']<=.100001
        assert k['posture_step']<=.080001
    g[world]={}
    for name,cs in list(groups.items())+[(c,c)for c in cases]:
        gr={}
        for m in modes:
            sub=[i for i in r if i['mode']==m and i['case'] in cs.split()]
            st=stats(sub)
            st['lost_vs_raw']=sum(not i['ok']and get['raw',i['case'],i['seed']]['ok']for i in sub)
            st['gained_vs_raw']=sum(i['ok']and not get['raw',i['case'],i['seed']]['ok']for i in sub)
            if name in groups:gr[m]=st
            else:sheets.append(dict(plant=world,case=name,mode=m,**st))
        if name in groups:g[world][name]=gr
    flat=[(get['raw',c,i],get['pp5',c,i]) for c in groups['flat'].split()for i in range(12041,12049)]
    g[world]['identical_flat_rows']=sum(all(x[k]==y[k] for k in x if k!='mode')for x,y in flat)
d=read('final5stairs')
assert d['probe']==hashfile(base/'field_pp5.py')and d['models'][0]==rawsha
assert len(d['rows'])==len({(r['mode'],r['t'],r['seed'],r['rec'])for r in d['rows']})==224
g['fields']={}
for m in ('raw','pp5'):
    r=[i for i in d['rows']if i['mode']==m]
    assert len(r)==112 and min(Counter((i['rec'],i['t'])for i in r).values())>=6
    g['fields'][m]=dict(loaded=sum(i['ok']for i in r),trip=sum(i['alarm']for i in r),clear=sum(i['ok'] and not i['alarm']for i in r),
        first_wheel=sum(any(q[1] for q in i['cause'])for i in r),peak_wheel=max(i['peak'][1]for i in r),
        peak_leg_step=max(i['peak'][6]for i in r),outsiders=sum(i['excess']>0 for i in r))
with (path/'pp5_per_case.csv').open('w',newline='',encoding='utf8')as f:
    w=csv.DictWriter(f,list(sheets[0]));w.writeheader();w.writerows(sheets)
(path/'pp5_summary.json').write_bytes((json.dumps(g,indent=2,allow_nan=False)+'\n').encode('utf8'))
for scene in ('mesh','gui'):
    print(scene,g[scene]['identical_flat_rows'],[(m,v['ok'],v['falls'],v['wheel20'],v['max_transition_leg_step'])for m,v in g[scene]['all'].items()])
print(g['fields'])
