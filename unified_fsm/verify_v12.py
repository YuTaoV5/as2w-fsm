#!/usr/bin/env python3
"""V12 getup verification matrix on the unified FSM F160 world (SIM_ONLY).

Cases: synthetic roll150/roll180 (flat v454), natural ctrl_200 flat, natural v454 lab stairs,
natural A500 wide.  Each: fall -> guard -> PASSIVE -> automatic V12 GETUP -> FACTORY_STAND -> auto re-attach.
Run from unified_fsm/:  python verify_v12.py
"""
import sys, time
import numpy as np
import mujoco

sys.path.insert(0, '.')
sys.path.insert(0, 'env')
import unified_fsm as U


def roll_fall(f, roll, pitch, model='v454'):
    f.request(model)
    a, b = np.deg2rad(roll) / 2, np.deg2rad(pitch) / 2
    c, s = np.cos(a), np.sin(a); u, v = np.cos(b), np.sin(b)
    d = f.sim.data
    d.qpos[2] = 0.4
    d.qpos[3:7] = [c * u, s * u, c * v, -s * v]
    d.qvel[:] = 0
    mujoco.mj_forward(f.sim.model, d)
    f.step((0, 0, 0))
    assert f.state == 'PASSIVE' and f.pending_fall is not None


def natural_fall(f, model, stick, T):
    f.request(model)
    for _ in range(int(T / 0.02)):
        t = f.step(stick)
        if f.state in ('PASSIVE', 'GETUP'):
            return t
    return None


def run_case(label, lane, model, kind, roll=150, pitch=25):
    f = U.UnifiedFSM(lane=lane, model=model)
    t0 = time.time()
    if kind == 'roll':
        roll_fall(f, roll, pitch, model)
    else:
        t = natural_fall(f, model, *kind)
        assert t is not None, '%s: no fall' % label
    entry = 0; fs = 0; resumed = False; phases = []; last = None; before = f.state; tel = None
    for _ in range(int(65 / 0.02)):
        tel = f.step((0, 0, 0))
        if before != 'GETUP' and f.state == 'GETUP':
            entry += 1
        if f.state == 'FACTORY_STAND':
            fs += 1
        ph = tel.get('getup_phase', '')
        if f.state == 'GETUP' and ph and ph != last:
            phases.append(ph); last = ph
        if fs > 0 and before == 'FACTORY_STAND' and f.state in ('F160WALK', 'FLATWALK'):
            resumed = True
            break
        before = f.state
    m = f.getup_metrics
    ok = (entry == 1 and fs >= 10 and resumed and f.state in ('F160WALK', 'FLATWALK') and f.model == model
          and tel['upright'] > 0.95 and abs(f.sim.model.opt.timestep - 0.005) < 1e-9
          and float(np.max(np.abs(f.sim.data.qfrc_applied))) < 1e-6
          and m.get('fault', 'x') == '' and m.get('elapsed', 0) > 0 and m.get('peak', 9) < 1.2
          and m.get('speed', 9) < 6.0 and m.get('over', 9) < 0.011 and m.get('retry', 9) <= 2)
    print('RESULT', label, 'ok', ok, 'state', f.state, 'model', f.model, 'entry', entry, 'fs_ticks', fs,
          'up', round(tel['upright'], 3), 'z', round(tel['z'], 3), 'elapsed', m.get('elapsed', 0),
          'peak', m.get('peak', 0), 'speed', m.get('speed', 0), 'wheel_speed', m.get('wheel_speed', 0),
          'over', m.get('over', 0), 'retry', m.get('retry', 0), 'fault', repr(m.get('fault', '')),
          'phases', '>'.join(phases), 'wall', round(time.time() - t0, 2), flush=True)
    return ok


if __name__ == '__main__':
    results = []
    results.append(run_case('flat-roll150-v454', 'flat', 'v454', 'roll', 150, 25))
    results.append(run_case('flat-roll180-v454', 'flat', 'v454', 'roll', 180, 0))
    results.append(run_case('flat-ctrl200-natural', 'flat', 'ctrl_200', ((1.2, 0, 0.8), 4.0)))
    results.append(run_case('lab-v454-natural', 'lab', 'v454', ((1.2, 0, 0), 6.0)))
    results.append(run_case('wide-A500-natural', 'wide', 'r09a_500', ((1.2, 0, 0), 14.0)))
    print('V12_VERIFY', 'PASS' if all(results) else 'FAIL', '%d/%d' % (sum(results), len(results)), flush=True)
    sys.exit(0 if all(results) else 1)
