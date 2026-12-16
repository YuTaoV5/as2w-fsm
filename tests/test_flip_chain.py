"""Backflip/SIDEFLIP continuous-action tests: moving starts, rapid requests, handover timing.

Mimics the real loop: at scheduled ticks call FSM.request(name) (or fsm.switch on the
pre-fix baseline), then fsm.step(cmd), sim.step().
"""
import sys
import numpy as np
import mujoco

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


def build(policy="v449"):
    a = Args(); a.root = "."; a.no_auto_glide = False; a.trick = "sit"; a.model = _os.environ.get("AS2W_TEST_SCENE", "flat/as2w_scene_official.xml")
    a.flat_policy = policy; a.no_heading_assist = True; a.heading_assist = False; a.no_lateral_feedback = False
    sim, skills = A.build(a)
    return sim, skills, A.FSM(sim, skills, "FACTORY_STAND")


def place(sim, x, y, yaw=0.0):
    d = sim.data; d.qpos[:3] = [x, y, 0.45]; d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(sim.model, d)


def scenario(label, events, x0=6.0, y0=-8.0, total=12.0, policy="v449", expect=None):
    sim, skills, fsm = build(policy)
    place(sim, x0, y0)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    ev = sorted(events, key=lambda e: e[0])
    cmd = np.zeros(3)
    k = 0
    states = []; fell = False; zmax = 0.0
    xmin = ymin = 1e9; xmax = ymax = -1e9
    flips = {"BACKFLIP": 0, "SIDEFLIP": 0}
    reqs = []
    for t in np.arange(0.02, total + 1e-9, 0.02):
        while k < len(ev) and ev[k][0] <= t + 1e-9:
            tt, c, req = ev[k]
            if c is not None:
                cmd = np.array(c, float)
            if req is not None:
                if hasattr(fsm, "request"):
                    fsm.request(req)
                else:
                    fsm.switch(req)
                reqs.append((round(float(t), 2), req))
            k += 1
        out = fsm.step(cmd); sim.apply(out); sim.step()
        up = float(sim.upright()); p = sim.base_pos()
        zmax = max(zmax, float(p[2]))
        xmin = min(xmin, float(p[0])); xmax = max(xmax, float(p[0])); ymin = min(ymin, float(p[1])); ymax = max(ymax, float(p[1]))
        if fsm.name in ("PASSIVE", "GETUP"):
            fell = True
        if not states or states[-1][1] != fsm.name:
            states.append((round(float(t), 2), fsm.name, round(float(p[0]), 2), round(float(p[1]), 2), round(up, 2)))
            if fsm.name in flips:
                flips[fsm.name] += 1
    p = sim.base_pos(); up_end = float(sim.upright())
    held = float(np.abs(cmd).max()) > 0.01
    ok = (not fell) and up_end > 0.95 and (fsm.name == "FACTORY_STAND" or (fsm.name == "FLATWALK" and held))
    tag = "" if expect is None else (" [expect %s]" % expect)
    print("%-38s %-4s end=%-13s up=%.2f flips=%s x[%.1f,%.1f] y[%.1f,%.1f]%s" % (
        label, "OK" if ok else "FAIL", fsm.name, up_end, dict(flips), xmin, xmax, ymin, ymax, tag))
    print("    states=%s" % states)
    return ok


if __name__ == "__main__":
    print("=== 1) from stand: backflip / sideflip ===")
    scenario("stand -> R1 @1.0", [(1.0, None, "BACKFLIP")], total=7.0)
    scenario("stand -> L1 @1.0", [(1.0, None, "SIDEFLIP")], total=7.0)
    print("=== 2) moving starts (the GUI-log failure mode; stick released at request) ===")
    scenario("walk1.2 -> R1 @3.0", [(0.3, (1.2, 0, 0), None), (2.8, (0, 0, 0), None), (3.0, None, "BACKFLIP")], total=10.0)
    scenario("walk1.2 -> L1 @3.0", [(0.3, (1.2, 0, 0), None), (2.8, (0, 0, 0), None), (3.0, None, "SIDEFLIP")], total=10.0)
    scenario("walk0.5 -> R1 @3.0", [(0.3, (0.5, 0, 0), None), (2.8, (0, 0, 0), None), (3.0, None, "BACKFLIP")], total=10.0)
    scenario("walk1.2 -> stop -> R1 @3.0", [(0.3, (1.2, 0, 0), None), (2.8, (0, 0, 0), None), (3.0, None, "BACKFLIP")], total=10.0)
    scenario("walk1.2 -> R1 @3.0 stick held", [(0.3, (1.2, 0, 0), None), (3.0, None, "BACKFLIP")], total=10.0)
    print("=== 3) consecutive requests (queue expected) ===")
    scenario("R1@1.0 L1@1.8 R1@2.6", [(1.0, None, "BACKFLIP"), (1.8, None, "SIDEFLIP"), (2.6, None, "BACKFLIP")], total=14.0)
    scenario("R1@1.0 R1@1.5 (2 backflips)", [(1.0, None, "BACKFLIP"), (1.5, None, "BACKFLIP")], total=12.0)
    scenario("R1@1.0 L1@1.2 R1@1.4 L1@1.6 R1@1.8", [(1.0, None, "BACKFLIP"), (1.2, None, "SIDEFLIP"), (1.4, None, "BACKFLIP"), (1.6, None, "SIDEFLIP"), (1.8, None, "BACKFLIP")], total=20.0)
    scenario("walk->L1->walk->L1->walk->L1", [(0.3, (1.2, 0, 0), None), (2.0, None, "SIDEFLIP"), (5.0, (1.2, 0, 0), None), (6.0, None, "SIDEFLIP"), (9.0, (1.2, 0, 0), None), (10.0, None, "SIDEFLIP")], total=17.0)
    print("=== 4) cancel / other-state requests while flipping or armed ===")
    scenario("armed R1@1.0 then O@1.05", [(1.0, None, "BACKFLIP"), (1.05, None, "FACTORY_STAND")], total=5.0)
    scenario("R1@1.0 then O@1.6 (during flip)", [(1.0, None, "BACKFLIP"), (1.6, None, "FACTORY_STAND")], total=7.0)
    scenario("R1@1.0 then W walk@1.6", [(1.0, None, "BACKFLIP"), (1.6, (1.2, 0, 0), None), (2.0, None, "FLATWALK")], total=8.0)
    scenario("R1@1.0 then PASSIVE@1.6", [(1.0, None, "BACKFLIP"), (1.6, None, "PASSIVE")], total=5.0)
    print("=== 5) walk after flip handover ===")
    scenario("R1@1.0 then walk@3.5", [(1.0, None, "BACKFLIP"), (3.5, (1.2, 0, 0), None)], total=8.0)
    scenario("L1@1.0 then walk@3.5", [(1.0, None, "SIDEFLIP"), (3.5, (1.2, 0, 0), None)], total=8.0)
    print("=== 6) from FLATWALK hold (cmd 0, not yet stand) ===")
    scenario("walk0.5 1s -> cmd0 -> R1@2.0", [(0.3, (0.5, 0, 0), None), (1.3, (0, 0, 0), None), (2.0, None, "BACKFLIP")], total=9.0)
