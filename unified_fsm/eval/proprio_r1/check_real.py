"""Offline static cross-check. Hip signs +/+ are authoritative; all four pairings reported."""
import csv, hashlib, json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

here = Path(__file__).resolve().parent
fsm = here.parents[1]
root = next(p for p in here.parents if (p/'05-实机数据与现场').is_dir())
session = root/'05-实机数据与现场/现场日志/楼梯/1222/2/logs/field_sessions/20261222-200756_v66glideland-fsall16-k1012-1222'
u = root/'01-参考项目/官方资料/unitree_ros_AS2W/资产/as2w.urdf'
m = fsm/'env/robot.xml'
d = session/'debug_lowcmd.csv'
l = session/'low_capture_fast.log'
mapfile = root/'04-部署/硬件合同与映射/unitree58_measured.map'
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
files = {f.name:sha(f) for f in [u,m,d,l,mapfile]}
assert files[mapfile.name]=='f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c'
ur = ET.parse(u)
mj = ET.parse(m)
xyz = lambda s:np.fromstring(s,sep=' ')
diff={}
for joint in ur.findall('joint'):
    name=joint.get('name')
    body=mj.find(".//body[@name='%s']"%name)
    if body is None: continue
    sim=body.find('joint')
    diff[name]=[float(max(abs(xyz(joint.find('origin').get('xyz'))-xyz(body.get('pos'))))),
                float(max(abs(xyz(joint.find('axis').get('xyz'))-xyz(sim.get('axis')))))]
assert len(diff)==16
mass=[sum(float(x.get('value')) for x in ur.findall('.//mass')),sum(float(x.get('mass')) for x in mj.findall('.//inertial'))]
slots=[3,4,5,0,1,2,9,10,11,6,7,8]
targets=[]
with d.open(errors='ignore') as f:
    for row in csv.reader(f):
        if len(row)<119 or row[0]!='DEBUG_LOWCMD' or row[3]!='2':continue
        t=int(row[2])
        if not 1944000<=t<1968000:continue
        cmds={int(row[i]):list(map(float,row[i+2:i+7])) for i in range(7,119,7)}
        assert all(cmds[i][1:]==[0,200,4,0] for i in slots)
        assert all(cmds[i]==[0,0,0,.5,0] for i in range(12,16))
        targets.append([cmds[i][0] for i in slots])
ss=json.loads((here/'stand_3.12.0.json').read_text())['factory']
assert len(targets)>11000
cmd_diff=float(np.max(abs(np.array(targets)-np.array(ss['cmd'][:12]))))
assert cmd_diff < 1e-6
# Six contiguous 4 s windows from the first long FixedStand hold, excluding transitions.
windows=[[] for _ in range(6)]
with l.open(errors='ignore') as f:
    for line in f:
        if not line.startswith('LOW_SAMPLE,'): continue
        row=line.split(',')
        if len(row)<110 or row[0]!='LOW_SAMPLE':continue
        j=(int(row[4])-1944000)//4000
        if 0<=j<6:windows[j].append([float(row[14+i*6]) for i in slots])
assert min(map(len,windows))>1800
real=np.array([np.median(a,axis=0) for a in windows])
sim=np.array(ss['q'])
def signs(k):
    return np.tile([k,1,1],4)
sensitivity={f'real{a:+}/sim{b:+}':float(np.abs((real*signs(a)-sim*signs(b))[:,::3]).mean()) for a in (1,-1) for b in (1,-1)}
out=dict(cmd_max_diff=cmd_diff,sha=files,mass_urdf_mj=mass,joint_origin_axis_max_diff=diff,n=list(map(len,windows)),hip_mae_sensitivity=sensitivity,real_median=real.tolist(),sim=sim.tolist(),mae_by_type_rad=abs(real-sim).reshape(-1,3).mean(0).tolist(),worst_rad=float(abs(real-sim).max()))
(here/'static.json').write_text(json.dumps(out,indent=2))
print(mass,np.max(list(diff.values()),axis=0),out['n'],sensitivity,out['mae_by_type_rad'],out['worst_rad'])
