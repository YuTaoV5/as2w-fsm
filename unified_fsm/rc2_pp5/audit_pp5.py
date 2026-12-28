"""Validate PP5 paired tests, generate immutable input manifest, & list unsuccessful cases. CPU offline."""
from pathlib import Path
import hashlib, json, csv, math, statistics
base=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256((base/p).read_bytes()).hexdigest()
if not __debug__:raise RuntimeError('verification requires asserts')
assert sha('pp5.py')=='19d95955c7dcf2e5de24cdc8b5d4ebaa8ed2b0f73085a38f94f783252d29817c'
inputs={}
def verify(n,runner):
    path=n+'.json'
    d=json.loads((base/path).read_bytes())
    json.dumps(d,allow_nan=False)
    assert d['policy']==sha('pp5.py') and d['probe']==sha(runner) and d['sim_only'] and not d['continue_training'] and not d['promotable']
    inputs[path]=sha(path)
    return d
risk=[]
extra={}
for f in ('mesh','gui'):
    d=verify('final5'+f,'verify_pp5.py')
    assert d['trial_seed_start']==12041 and d['full_suite'] and d['mesh']==(f=='mesh')
    if f=='mesh':ref=d
    assert all(ref[k]==d[k]for k in ('world','harness','wrapper','gui','policy','flags_source','runtime_shas','models'))
    baseline={(i['case'],i['seed']):i for i in d['rows']if i['mode']=='raw'}
    for i in d['rows']:
        if i['mode']!='pp5':continue
        if i['case'].startswith('flat'):
            assert all(i[k]==baseline[i['case'],i['seed']][k] for k in i if k!='mode')
        if i['ok'] and not i['fulltrip']:continue
        risk.append(dict(plant=f,**{k:i[k] for k in ('case','seed','ok','end','final_x','final_offset_y','fulltrip','full_dq','peak_step','peak_during','switches')},
             raw_ok=baseline[i['case'],i['seed']]['ok']))
    for k,runner in [('stops','stop_pp5.py'),('starts','resume_pp5.py'),('retest','verify_pp5.py')]:
        d=verify('check5'+k+f,runner)
        assert d['mesh']==(f=='mesh') and d['models']==ref['models'] and d['gui']==sha('gui_prefix.csv')
        ns,cases,modes=(range(11701,11717),['upturn','upcurve','upflip','climbturn'],['raw','pp5']) if k=='retest' else (range(12901,12909),['after','afterB','upstop','flatstop2'],['raw','pp4','pp5'])
        if k!='retest':assert d['control']==sha('pp4.py')
        rows=d['rows']
        keys={(r['mode'],r['case'],r['seed'])for r in rows}
        assert len(rows)==len(keys)and keys=={(m,c,i)for m in modes for c in cases for i in ns}
        for m in modes:
            sub=[i for i in rows if i['mode']==m]
            if m=='pp5':
                assert max(i['peak_during']for i in sub)<=.080001 and max(i['peak_wduring']for i in sub)<=3.500001
                if k=='starts':assert not any(i['end_hold']>0 for i in sub)
            ok=[i for i in sub if i['ok']]
            st=dict(n=len(sub),ok=len(ok),falls=sum(i['end']=='fall' for i in sub),
                    failed=[(i['case'],i['seed'],i['end']) for i in sub if not i['ok']],
                    max_leg_change_transition=max(i['peak_during']for i in sub),max_wheel_change_transition=max(i['peak_wduring']for i in sub))
            if k=='stops':
                st.update(max_final5s_xy_mm=1000*max(i['steady_xy']for i in ok),min_final5s_height_cm=100*min(i['steady_min']for i in ok),max_height_swing_mm=1000*max(i['steady_span']for i in ok),max_xy_after_stop_cm=100*max(i['stop_abs_xy']for i in ok),
                   tail_medians_cm={c:100*statistics.median(i['tailh']for i in ok if i['case']==c)for c in cases if any(i['case']==c for i in ok)})
            extra[f+'_'+k+'_'+m]=st
z=verify('final5stairs','field_pp5.py')
assert z['models']==[ref['models'][i] for i in ('s032','d03','dag')]
meta=dict(policy_id='HIM-D04-032-PP5',sim_only=True,promotable=False,continue_training=False,source=ref['models'],
       contract_sha=ref['runtime_shas'],source_flags=ref['flags_source'],processor_sha=sha('pp5.py'),
       policy_variants={'HIM-D04-032-PP5-MESH':'mesh, main sim2sim','HIM-D04-032-PP5-GUI':'mesh+cylinder diagnostic','HIM-D04-032-PP5-FOUR':'legacy 3.2.3 mesh replay, fp32 wheel conversion'},
       post=dict(heading_assist=False,wheel_target_speed_cap=None,sole_history='executed',down_pitch=4.5,on_ticks=2,release_ticks=16,dwell_ticks=24,slow_cmd_x=.51,weight_rise=.10,weight_fall=.045,
                 down_wz_gain=.78,down_wz_ema=.21,up_wz_gain=.40,up_wz_ema=.12,up_wz_hold=16,restore_leg_ratio=.44,
                 zero_wheel_weight=.90,zero_ticks=16,transition_leg_rad=.080,transition_wheel_delta_rad_s=3.5,conditional_leg_step_rad=.20),
       locked_code={s:sha(s)for s in ['pp5.py','pp4.py','report_pp5.py','verify_pp5.py','stop_pp5.py','resume_pp5.py','field_pp5.py','extended5.sh','replay_pp5.sh','audit_pp5.py','gui_prefix.csv']},locked_evidence=inputs)
for n,v in [('pp5_manifest',meta),('pp5_extended',extra)]:
    (base/(n+'.json')).write_bytes((json.dumps(v,indent=2,allow_nan=False)+'\n').encode())
with (base/'pp5_risks.csv').open('w',encoding='utf-8',newline='')as fp:
    out=csv.DictWriter(fp,list(risk[0]));out.writeheader();out.writerows(risk)
for k,v in extra.items():
    if k.endswith('pp5'):print(k,v['ok'],v['n'],v['failed'],round(v.get('max_final5s_xy_mm',0),2))
