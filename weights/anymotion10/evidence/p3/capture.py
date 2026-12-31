"""Run with the verified P3 experiment as CWD. Writes only to the chosen new output folder."""
from pathlib import Path
import os,sys,json,hashlib,subprocess
import numpy as np
import onnxruntime as ort
ort.set_default_logger_severity(3)
assert __debug__
root=Path.cwd()
target=Path(sys.argv[1]).resolve()
target.mkdir(parents=True,exist_ok=False)
sys.path.insert(0,str(root))
subprocess.run([sys.executable,'-B','verify_bundle.py'],check=True)
import play
play.install()
from unified_fsm import UnifiedFSM
from anymotion_single import SharedMotion
slots=np.array([3,4,5,13,0,1,2,12,9,10,11,15,6,7,8,14])
def raw(v):
    a=np.empty(16)
    a[slots]=v
    return a
for row in json.load(open('bank/manifest.json'))['policies']:
    k=row['clip']
    f=UnifiedFSM(lane="flat",model="h3d_2250")
    f.reset_lane('flat',quiet=True)
    f.start_motion(k)
    m=f.motion
    assert m.policy_id==row['policy_id']
    d=m.d
    hist=[]; actions=[]; samples=[]; ids=[]
    original=m.pre_step
    def trace():
        original()
        j={'prepare':0,'track':1,'stand':2}[m.phase]
        ids.append(j)
        if j==1 and (len(ids)-1)%4==0:
            hist.append(m.hist[-1].copy())
            actions.append(m.act.copy())
        samples.append(np.r_[raw(d.qpos[m.qadr]),raw(d.qvel[m.dadr]),d.qpos[3:7],d.qvel[3:6],d.qpos[2],raw(d.ctrl[m.aidx]),raw(m.kp),raw(m.kd)])
    m.pre_step=trace
    while f.state=='ANYMOTION':
        f.step()
    assert m.passed and f.state=="F160WALK" and m.requested==row['name']
    assert ids==[0]*220+[1]*((m.L-1)*4)+[2]*560
    assert len(hist)==len(actions)==m.L-1
    assert samples[0].shape==(88,)
    np.savez_compressed(target/f"{k}.npz",samples=np.asarray(samples),obs=np.asarray(hist),actions=np.asarray(actions),phase=np.array(ids,dtype='u1'),stand=m.stand,stand_kp=m.fk,stand_kd=m.fd)
    print('CAPTURE',k,m.policy_id,len(actions),len(samples),m.stand,m.fk,m.fd,flush=True)
