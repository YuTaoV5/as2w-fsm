import sys, math, numpy as np
import os as _os; _ROOT=_os.path.dirname(_os.path.abspath(__file__)); sys.path.insert(0,_ROOT); sys.path.insert(0,_os.path.join(_ROOT,'env'))
import unified_fsm as U

def run_getup(f, max_s=22.0):
    phases=[]; last=None; ups=[]; t0=f.t
    for _ in range(int(max_s/0.02)):
        tel=f.step((0,0,0)); ph=tel.get('getup_phase','')
        if f.state=='GETUP' and ph and ph!=last: phases.append((round(tel['t']-t0,2),ph)); last=ph
        ups.append(tel['upright'])
        if f.state not in ('GETUP','PASSIVE'): break
        if f.state=='PASSIVE' and len(ups)>80: break
    return phases, (min(ups) if ups else -9), f.state, f.telemetry()

cases=[('v454','flat',(1.2,0,0.8),4.0),('v454','flat',(1.2,0,-0.8),4.0),('ctrl_200','flat',(1.2,0,0.8),4.0),('f160','lab',(1.2,0,0),6.0),('v454','lab',(1.2,0,0),6.0)]
for model,lane,stick,T in cases:
    f=U.UnifiedFSM(lane=lane, model=model)
    f.request(model if model!='f160' else 'f160')
    fell=False; t_fall=None
    for i in range(int(T/0.02)):
        tel=f.step(stick)
        if f.state in ('PASSIVE','GETUP'):
            fell=True; t_fall=tel['t']; break
    if not fell:
        print("WALK %-6s %-4s stick=%s T=%.1f -> no fall: state=%s up=%.2f z=%.2f pos=(%.1f,%.1f)" % (model,lane,stick,T,f.state,tel['upright'],tel['z'],tel['x'],tel['y']), flush=True)
        continue
    up0=f._upright(); z0=float(f.sim.root_xyz()[2])
    print("WALK %-6s %-4s stick=%s -> FELL at t=%.2f: state=%s up=%.2f z=%.3f q=%s" % (model,lane,stick,t_fall,f.state,up0,z0,np.round(f.sim.get_q(),2).tolist()), flush=True)
    if f.state=='PASSIVE':
        f.handle_key('u')
        ph,mn,st,tel=run_getup(f,22.0)
        print("   S8 from fall: phases=%s min_up=%.2f end=%s up=%.3f z=%.3f" % ('>'.join(p[1] for p in ph)[:120],mn,st,tel['upright'],tel['z']), flush=True)
