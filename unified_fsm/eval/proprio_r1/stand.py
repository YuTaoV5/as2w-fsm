import sys,numpy as np,json,mujoco
from pathlib import Path
folder=Path(__file__).resolve().parent
sys.path.insert(0,str(folder.parents[1]))
import unified_fsm as u
f=u.UnifiedFSM(lane='flat')
res={}
for name in ['factory','w3']:
    f.reset_lane('flat',quiet=True)
    f._enter_walk('w3l_2000')
    if name=='factory':f.request('FACTORY_STAND')
    a=[]
    for i in range(500):
        t=f.step((0.,0.,0.))
        if i>=250:a.append(f.sim.get_q()[:12])
    res[name]=dict(q=np.median(a,axis=0).tolist(),height=t['z'],up=t['upright'],state=t['state'],cmd=f.sim.data.ctrl.tolist())
res['mujoco']=mujoco.__version__
print('SIM',res['factory']['q'],res['factory']['height'])
json.dump(res,open(folder/f'stand_{mujoco.__version__}.json','w'),indent=2)
