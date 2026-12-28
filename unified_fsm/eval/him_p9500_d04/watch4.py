"""CPU only. Recompute D04 stage diagnostics from the sealed artifacts. Never promotes."""
from audit4 import check,root,sha,read,np,json,Path
import os,sys,time
F='joint01'
Q=root/F
A=root/'audits'
LOCK='3f8aef2a0e3ad549375d100fc848848115a8d283e8a04104195b6c12a47469db'
def atomic(p,raw):
    t=p.with_name('.'+p.name+'.'+str(os.getpid()))
    t.write_text(raw,encoding='utf-8');t.replace(p)
def fmt(x):
    return '—' if x is None else f'{100*x:.2f}'
def row(tag,s):
    flat=s['student']
    return '| '+' | '.join([tag,fmt(flat['zero']),fmt(flat['fwd']),fmt(flat['rev'])]+
            [str(flat[k])for k in ('high','early','track','passed')]+
            [str(s[k]['passed'])for k in ('up','long_up','down','long_down','incline','decline','push','tilt')])+' |'
def validate(n,which,s):
    key=s['tag']
    meta=read(Q/(key+'.runtime.json'))
    assert not meta['phase_at_inference'] and meta['hold'] and meta['training_contract']==sha(root/'TRAIN.sha256')
    if which=='average':
        ids=read(Q/'contract.json')['stages']
        assert meta['averaged_sources']==[sha(Q/f'student_{a:03}.pt') for a in (ids[ids.index(n)-1],n)]
    src=read(Q/(key+'_screen.json'))
    assert src['summary']==s['summary'] and src['onnx']==s['sha']
    z=np.load(Q/(key+'_screen.npz'))['data']
    bad=[]
    for i,r in enumerate(src['rows'][:160]):
        assert r['kind']=='student'
        if r['early']:continue
        y=z[150:r['end'],i];p=np.median(y[:,20:32:3],0)
        tight=not any(r['cmd'][1:])
        assert r['hip_ok']==(not tight or bool((np.abs(p-[-.15,.15,-.15,.15])<=.075).all()))
        if not r['high']:bad.append([r['cmd'],r['seed'],float(np.median(y[:100,3])),float(np.median(y[-100:,3]))])
    assert s['high_posture']==(s['summary']['student']['high']==160 and s['summary']['student']['hip_ok']==160)
    detail=dict(tag=key,non_early_low_first_last_2s=bad,sim_only=True,promotable=False)
    atomic(A/(key+'_drift.json'),json.dumps(detail,allow_nan=False))
def main():
    assert sha(Q/'contract.json')==LOCK
    conf=read(Q/'contract.json');A.mkdir(exist_ok=True)
    assert sha(root/'zero01/zero.json')=='75eb474070aab51f29ef2ad592e6aee01a75c84d6d7249ad9afec096a8209b52'
    header=['# D04 独立核验记录','',
      '仅限 Isaac Lab 仿真。每个平地命令 8 个配对样本。高度单位为 cm，任一样本提前终止则该命令高度不作汇总。提前终止按整局未通过处理。','',
      '| 模型 | 零速 | 前进 0.8 | 倒车 0.8 | 高姿态 /160 | 早停 /160 | 跟踪 /160 | 平地综合 /160 | 上 /96 | 长上 /48 | 下 /96 | 长下 /48 | 上坡 /72 | 下坡 /72 | 推扰 /48 | 初倾 /24 |',
      '|'+'---|'*16,row('D03-100',read(root/'zero01/zero.json')['summary'])]
    for n in conf['stages']:
        f=Q/f'round_{n:03}.json'
        while not f.exists():
            os.kill(int((root/(F+'.pid')).read_text()),0);time.sleep(15)
        r=read(f);assert sha(Q/'contract.json')==LOCK and r['contract']==conf['contract']
        assert ('average'in r)==(n>=8 and r['original']['spread']>.2)
        for which in ('original','average'):
            if which not in r: continue
            d=check(F,n,which);k=d['tag'];validate(n,which,d)
            p=A/(k+'.json')
            if p.exists():assert read(p)==d
            else:atomic(p,json.dumps(d,allow_nan=False,indent=2)+'\n')
            header.append(row(k,d['summary']))
            atomic(A/'STATUS.md','\n'.join(header+['','各阶段权重保留 HOLD。每个模型的文件指纹、平地分命令和旧回放计数见同名 JSON。','引用官方基准：楼梯相对根高约 0.39 m、前轮抬升 6.4–6.9 cm、后轮 4.1–4.8 cm、周期 0.43–0.57 s、轮速 6–11 rad/s，来自《官方楼梯步态基准》§2–§4。楼梯通过次数只表示越障结果。','']))
            print(k,'verified',sha(p),flush=True)
if __name__=='__main__': main()
