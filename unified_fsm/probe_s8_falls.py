import sys, math, numpy as np
import os as _os; _ROOT=_os.path.dirname(_os.path.abspath(__file__)); sys.path.insert(0,_ROOT); sys.path.insert(0,_os.path.join(_ROOT,'env'))
import unified_fsm as U, mujoco

def roll_quat(deg):
    a=math.radians(deg)/2
    return np.array([math.cos(a), math.sin(a), 0.0, 0.0])   # wxyz, roll about x

def run(f, max_s=25.0):
    phases=[]; last=None; ups=[]; zs=[]; t0=f.t
    for _ in range(int(max_s/0.02)):
        tel=f.step((0,0,0))
        ph=tel.get('getup_phase','')
        if f.state=='GETUP' and ph and ph!=last: phases.append((round(tel['t']-t0,2), ph)); last=ph
        ups.append(tel['upright']); zs.append(tel['z'])
        if f.state!='GETUP': break
    return phases, min(ups) if ups else -9, min(zs) if zs else -9, f.state, f.telemetry()

for deg in (60, 90, 120, 150, 180):
    f=U.UnifiedFSM(lane='flat', model='v454'); f.request('v454')
    f.sim.data.qpos[2]=0.40
    f.sim.data.qpos[3:7]=roll_quat(deg)
    f.sim.data.qvel[:]=0
    mujoco.mj_forward(f.sim.model, f.sim.data)
    f.handle_key('0')
    for _ in range(int(1.5/0.02)): f.step((0,0,0))
    z0=float(f.sim.root_xyz()[2]); u0=f._upright()
    f.handle_key('u')
    ph,mn,mz,st,tel=run(f, 25.0)
    print("FALL roll=%3d -> passive 1.5s: up=%.2f z=%.3f | S8: phases=%s min_up=%.2f end=%s end_up=%.3f z=%.3f" % (deg,u0,z0,'>'.join(p[1] for p in ph)[:110],mn,st,tel['upright'],tel['z']), flush=True)
