"""Offline actuator replay only. Historical flat mode 55/2, wheel kd=1. No policy."""
from pathlib import Path
import numpy as np, sys
folder=Path(__file__).resolve().parent
sys.path.insert(0,str(folder.parents[1]))
import unified_fsm as u
fsm=u.UnifiedFSM(lane="flat",model="v449")
fsm._enter_walk("v449")
fsm.request("FACTORY_STAND")
for _ in range(500):
    fsm.step((0,0,0))
s=fsm.sim
fsm._set_gains("v449")
assert all(s.model.actuator_gainprm[s.aid[n],0]==1 for n in u.H.WHEELS)
cmd=np.loadtxt(folder/'start_cmd.txt')
assert cmd.shape==(600,16)
out=[]
for a in cmd:
    s.apply_targets(np.r_[a[:12],np.zeros(4)],np.r_[np.zeros(12),a[12:]])
    s.step(1)
    out.append(np.r_[s.get_q()[:12],s.get_dq()[12:]])
print(s.root_xyz(),s.parts()[1])
np.savetxt(folder/'start_sim.txt',out)
