from build import *
import sys,csv
sys.path[:0]=[str(R),str(R/'env')]
import unified_fsm as U
assert sha(P)==json.loads((D/'manifest.json').read_text())['sha256']
fsm=U.UnifiedFSM(lane='flat',model='v449')
with open(D/'smoke.csv','w',newline='') as h:
 w=csv.writer(h);w.writerow('model lane vx up_ticks max_z final_z final_x tilt_stop'.split())
 for path in [P]:
  fsm.v449.policy=U.load_mem_policy(str(path))
  for lane in ['flat','flightB','flightC']:
   for v in [.3,.4,.5,.6,.7,.8]:
    fsm.reset_lane(lane,quiet=True);assert fsm._enter_walk('v449')
    count=0;peak=0
    for i in range(600):
     fsm.v449.step([v,0,0])
     x,y,z=fsm.sim.root_xyz();peak=max(z,peak)
     count+=int(fsm.v449.memory[0]>0)
     stop=fsm.sim.parts()[1][2]>-.5
     if stop or (lane=='flat' and i>=149):break
    w.writerow([path.stem,lane,v,count,peak,z,x,int(stop)]);h.flush()


