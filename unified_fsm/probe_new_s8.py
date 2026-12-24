import sys, math, numpy as np
import os as _os; _ROOT=_os.path.dirname(_os.path.abspath(__file__)); sys.path.insert(0,_ROOT); sys.path.insert(0,_os.path.join(_ROOT,'env'))
import unified_fsm as U

def run(f, max_s=25.0):
    phases=[]; last=None; ups=[]; zs=[]; t0=f.t
    for i in range(int(max_s/0.02)):
        tel=f.step((0,0,0))
        ph=tel.get('getup_phase','')
        if f.state=='GETUP' and ph!=last: phases.append((round(tel['t'],2), ph)); last=ph
        ups.append(tel['upright']); zs.append(tel['z'])
        if f.state!='GETUP': break
    return phases, (min(ups) if ups else None), (min(zs) if zs else None), f.state, f.telemetry()

# A) GETUP from READY standing
f=U.UnifiedFSM(lane='flat', model='v454'); f.handle_key('u')
ph,mn,mz,st,tel=run(f, 20.0)
print("S8-A READY: phases=%s min_up=%.2f min_z=%.3f end_state=%s end=(%.2f,%.2f,%.3f) up=%.3f" % (ph, mn or -9, mz or -9, st, tel['x'],tel['y'],tel['z'],tel['upright']), flush=True)
# let FACTORY_STAND settle 1 s
for _ in range(50): tel=f.step((0,0,0))
print("S8-A after FS 1s: state=%s up=%.3f z=%.3f" % (f.state, tel['upright'], tel['z']), flush=True)

# B) PASSIVE fall -> u
g=U.UnifiedFSM(lane='flat', model='v454'); g.handle_key('0')
for _ in range(int(2.2/0.02)): g.step((0,0,0))
print("S8-B passive 2.2s: state=%s up=%.3f z=%.3f" % (g.state, g._upright(), g.sim.root_xyz()[2]), flush=True)
g.handle_key('u')
ph,mn,mz,st,tel=run(g, 25.0)
print("S8-B PASSIVE: phases=%s min_up=%.2f min_z=%.3f end_state=%s end=(%.2f,%.2f,%.3f) up=%.3f" % (ph, mn or -9, mz or -9, st, tel['x'],tel['y'],tel['z'],tel['upright']), flush=True)
for _ in range(50): tel=g.step((0,0,0))
print("S8-B after FS 1s: state=%s up=%.3f z=%.3f" % (g.state, tel['upright'], tel['z']), flush=True)

# C) 8/O from PASSIVE
h=U.UnifiedFSM(lane='flat', model='v454'); h.handle_key('0')
for _ in range(int(2.2/0.02)): h.step((0,0,0))
h.handle_key('8')
ph,mn,mz,st,tel=run(h, 25.0)
print("S8-C PASSIVE->8: phases=%s end_state=%s up=%.3f z=%.3f" % (ph, st, tel['upright'], tel['z']), flush=True)
