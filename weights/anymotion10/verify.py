"""Verify archive, run policy parity on stored snapshots, or report field status. No I/O with robot."""
import argparse,hashlib,io,json,sys,platform
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import onnxruntime as ort
import yaml
from am10 import ROOT,IDS,Motion,checked,inventory,raw,require,held,state_from_record

def check_files():
    files=set()
    for line in (ROOT/'SHA256SUMS').read_text(encoding='utf8').splitlines():
        digest,rel=line.split('  ',1)
        require(rel not in files,'Duplicate path')
        checked(ROOT/rel,digest)
        files.add(rel)
    disk={p.relative_to(ROOT).as_posix() for p in ROOT.rglob('*')
          if p.is_file() and '__pycache__' not in p.parts and p!=ROOT/'SHA256SUMS'}
    require(files==disk,'Unexpected or missing package files: '+str(files^disk))
    print('Checksum OK:',len(files))

def compare(x,y,tol,label):
    x,y=np.asarray(x),np.asarray(y)
    require(x.shape==y.shape and x.size and np.isfinite(x).all() and np.isfinite(y).all(),label)
    error=float(np.max(np.abs(x-y)))
    require(error<=tol,f'{label} max_abs={error} > {tol}')
    return error

def rejected(fn):
    try:fn()
    except (ValueError,TypeError,KeyError):return
    raise RuntimeError('Invalid input accepted')

def mock(x):
    return SimpleNamespace(motor_state=[SimpleNamespace(q=x[j],dq=x[16+j]) for j in range(16)],
        imu_state=SimpleNamespace(quaternion=x[32:36],gyroscope=x[36:39]))

def verify_clip(k):
    m=Motion(k)
    path=ROOT/'evidence/golden'/f'{k}.npz'
    with np.load(io.BytesIO(checked(path,m.info['golden_sha256'])),allow_pickle=False) as data:
        cases=data['samples']
        phases=data['phase']
        expected_obs=data['obs']
        expected_actions=data['actions']
        compare(m.stand,data['stand'],0.,'stand')
    require(cases.shape==(m.steps,88) and phases.shape==(m.steps,), 'Truncated replay')
    compare(raw(m.stand)[[3,0,9,6]],[-.15,.15,-.15,.15],0.,'Hip signs')
    targets=[]; actions=[]; obs=[]
    for i,row in enumerate(cases):
        x=state_from_record(mock(row),base_height_m=row[39])
        compare(x,row[:40],0.,'State adapter')
        targets.append(m.sample(i,x).reshape(48))
        require(m.phase==phases[i],'Phase')
        if m.phase==1 and i%m.dec==0:
            actions.append(m.prev)
            obs.append(m.history[-1])
    require(len(actions)==m.n,'Wrong policy length')
    out=np.asarray(targets)
    result=dict(clip=k,id=m.cfg["policy_id"],frames=len(actions),samples=len(targets),
        obs=compare(obs,expected_obs,1e-4,'obs'),action=compare(actions,expected_actions,1e-4,'action'),
        raw_leg_q=compare(out[:,:12],cases[:,40:52],5e-5,'leg target'),
        raw_wheel_dq=compare(out[:,12:16],cases[:,52:56],2e-3,'wheel target'),
        gains=compare(out[:,16:],cases[:,56:],1e-10,'gains'))
    compare(out[-1,[3,0,9,6]],[-.15,.15,-.15,.15],1e-6,'Returned hip target')
    rejected(lambda:m.sample(m.steps,cases[0,:40]))
    return result

def negative():
    x=np.zeros(40);x[32]=1.
    rejected(lambda:Motion(99))
    rejected(lambda:held(dict(sim_only=False,promotable=True,hardware_enabled=True,release_status='READY')))
    rejected(lambda:checked(ROOT/'models/100/policy.onnx',inventory()[2][101][1]['sha']))
    rejected(lambda:checked(ROOT/'models/100/reference.bin',inventory()[2][101][1]['reference']))
    rejected(lambda:state_from_record(mock(x),base_height_m=None))
    rejected(lambda:state_from_record(mock(np.zeros(40)),base_height_m=0.4))
    m=Motion(100)
    rejected(lambda:m.sample(1,x))
    rejected(lambda:m.sample(0,x))
    m=Motion(100)
    m.sample(0,x)
    rejected(lambda:m.sample(0,x))
    m=Motion(100)
    rejected(lambda:m.sample(0,x[:-1]))
    m=Motion(100)
    y=x.copy(); y[13]=np.nan
    rejected(lambda:m.sample(0,y))
    for field in ('height','orientation','tilt'):
        m=Motion(100)
        with np.load(ROOT/'evidence/golden/100.npz',allow_pickle=False) as g:
            rows=g['samples'][:224,:40]
        for i,v in enumerate(rows):m.sample(i,v)
        v=rows[-1].copy()
        if field=='height':v[39]+=1.
        elif field=='orientation':v[32:36]=[0.,0.,0.,1.]
        else:v[32:36]=[0.,1.,0.,0.]
        try:m.sample(224,v)
        except ValueError as ex:
            require(field in str(ex).lower(),str(ex))
        else:raise RuntimeError('Guard not triggered: '+field)
        rejected(lambda:m.sample(224,rows[-1]))
    print('Negative checks OK: id, status, actor/ref mismatch, height, quaternion, order, latch, shape, NaN and three tracking guards')

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--clip',type=int,choices=IDS)
    parser.add_argument('--status',action='store_true')
    parser.add_argument('--list',action='store_true')
    parser.add_argument('--negative',action='store_true')
    args=parser.parse_args()
    check_files()
    contract,spec,models=inventory()
    if args.status:
        print('HOLD: SIM_ONLY, no hardware publisher or field release')
        return 3
    if args.list:
        for k,(i,m) in models.items():print(k,m['name'],m['policy_id'],i['folder'])
        return 0
    print(platform.platform(),platform.machine(),sys.version.split()[0],'ORT',ort.__version__,'numpy',np.__version__,'PyYAML',yaml.__version__)
    results=[]
    for k in ([args.clip] if args.clip else IDS):
        result=verify_clip(k)
        results.append(result)
        print(json.dumps(result,allow_nan=False),flush=True)
    if args.negative:negative()
    print('OFFLINE PASS',len(results),'clips',sum(d['frames'] for d in results),'frames',
          sum(d['samples'] for d in results),'substeps. FIELD HOLD')
    return 0
if __name__=='__main__':
    try:sys.exit(main())
    except Exception as ex:
        print('ABORT:',ex,file=sys.stderr)
        sys.exit(2)
