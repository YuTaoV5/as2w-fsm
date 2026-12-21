"""Stair approach-alignment + auto-climb assist: regression & failure-case tests.

2026-12-21: default also exercises the v453 F160 auto handover on lab / flightB
(wide/long are covered by tests/test_f160_stair.py); flightC and stones stay v449.
Set AS2W_F160=0 to run the legacy (v449-only) baseline.
"""
import numpy as np
import mujoco
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A

_F160 = _os.environ.get("AS2W_F160", "1") != "0"


class Args:
    pass


def build():
    a = Args(); a.root = "."; a.no_auto_glide = False; a.trick = "sit"; a.model = _os.environ.get("AS2W_TEST_SCENE", "flat/as2w_scene.xml")
    a.flat_policy = "v449"; a.no_heading_assist = True; a.heading_assist = False; a.no_lateral_feedback = False
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    fsm.F160_ENABLED = _F160
    fsm.F160_AUTO = _F160
    return sim, skills, fsm


def place(sim, x, y, yaw=0.0):
    d = sim.data; d.qpos[:3] = [x, y, 0.45]; d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(sim.model, d)


def run(label, x0, y0, seq, yaw=0.0, secs=10.0, expect="climb", kind="lab"):
    """seq: list of (t_or_x, cmd, 't'|'x') ; default time trigger."""
    sim, skills, fsm = build(); place(sim, x0, y0, yaw)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    ev = sorted(seq, key=lambda e: (0 if len(e) == 2 else 1, e[0]))
    k = 0; cmd = np.zeros(3); ups = []; xs = []; zs = []; ys = []; trig = 0; prev_m0 = 0.0
    sk = skills["FLATWALK"]
    for t in np.arange(0.02, secs + 1e-9, 0.02):
        while k < len(ev):
            e = ev[k]
            if len(e) == 2:
                if e[0] > t + 1e-9:
                    break
            else:
                if sim.base_pos()[0] < e[0]:
                    break
            cmd = np.array(e[1], float); k += 1
        out = fsm.step(cmd); sim.apply(out); sim.step()
        p = sim.base_pos(); ups.append(float(sim.upright())); xs.append(float(p[0])); ys.append(float(p[1])); zs.append(float(p[2]))
        m0 = float(sk.memory[0])
        if m0 > prev_m0 + 5.0:
            trig += 1
        prev_m0 = m0
    p = sim.base_pos(); zmax = max(zs); fell = fsm.name in ("PASSIVE", "GETUP") or min(ups) < 0.5
    if kind == "lab":
        # F160 stops on the plateau (x~2.25) and hands to FACTORY_STAND; v449 runs on past 2.6.
        climbed = zmax > 0.95 and max(xs) > (2.15 if _F160 else 2.6)
    elif kind == "flightB":
        # F160 stops on the 0.8 m platform (x~-8.0); v449 climbs to > -7.6.
        climbed = zmax > 0.66 and max(xs) > (-8.25 if _F160 else -7.6)
    elif kind == "flightC":
        climbed = zmax > 0.74 and max(xs) > -7.6
    elif kind == "stones":
        climbed = zmax > 0.72 and max(ys) > 3.4
    else:
        climbed = zmax > 0.6
    ok = (not fell) and (climbed if expect == "climb" else True)
    print("%-42s %-4s end=(%5.2f,%5.2f,%4.2f) up_min=%.2f zmax=%.2f xmax=%5.2f ymax=%4.2f trig=%d state=%s" % (
        label, "OK" if ok else "FAIL", p[0], p[1], p[2], min(ups), zmax, max(xs), max(ys), trig, fsm.name))


print("=== A) lab yaw offset at entry (x0=0.2,y=-2.96, v=1.08) ===")
for deg in (0, 5, 10, 15, 20, -5, -10, -15, -20):
    run("lab yaw %+3d" % deg, 0.2, -2.96, [(0.0, (1.08, 0, 0))], yaw=np.deg2rad(deg), secs=10.0)
print("=== B) lab close starts (10-25 cm before first step) ===")
for x0 in (0.35, 0.55, 0.65, 0.75):
    for deg in (0, 10, -10):
        run("lab x0=%.2f yaw %+3d" % (x0, deg), x0, -2.96, [(0.0, (1.08, 0, 0))], yaw=np.deg2rad(deg), secs=10.0)
print("=== C) lab residual turn/strafe on approach (from x=-0.5,y=-3.0) ===")
run("v1.08 wz+0.3 0.4s then 0", -0.5, -3.0, [(0.0, (1.08, 0, 0.30)), (0.4, (1.08, 0, 0))], secs=11.0)
run("v1.08 wz-0.3 0.4s then 0", -0.5, -3.0, [(0.0, (1.08, 0, -0.30)), (0.4, (1.08, 0, 0))], secs=11.0)
run("v1.08 vy+0.2 0.5s then 0", -0.5, -3.0, [(0.0, (1.08, 0.2, 0)), (0.5, (1.08, 0.0, 0))], secs=11.0)
run("v1.08 yaw -12", 0.2, -2.96, [(0.0, (1.08, 0, 0))], yaw=np.deg2rad(-12), secs=10.0)
print("=== D) on the steps: release/reverse/turn/strafe (auto-complete to platform) ===")
for name, cmds in (("release 0", (0, 0, 0)), ("reverse -0.8", (-0.8, 0, 0)), ("turn wz -0.8", (0, 0, -0.8)),
                   ("strafe vy -0.4", (0, -0.4, 0)), ("L2 0.44", (0.44, 0, 0))):
    run("lab 1.08 -> trigger@x>=1.10 -> %s" % name, 0.0, -3.0, [(0.0, (1.08, 0, 0)), (1.10, cmds, 'x')], secs=11.0)
run("lab release @x>=2.6 (platform) -> stop", 0.0, -3.0, [(0.0, (1.08, 0, 0)), (2.60, (0, 0, 0), 'x')], secs=10.0)
print("=== E) slow climbs (auto lifts to 1.0 on steps) ===")
run("lab x0=0.55 v=0.44", 0.55, -3.0, [(0.0, (0.44, 0, 0))], secs=13.0)
run("lab x0=0.2 v=0.44 yaw +8", 0.2, -3.0, [(0.0, (0.44, 0, 0))], yaw=np.deg2rad(8), secs=13.0)
run("lab x0=0.2 v=0.3", 0.2, -3.0, [(0.0, (0.3, 0, 0))], secs=14.0)
print("=== F) flight B / C (start x=-11.2) ===")
for yc, kind in ((-2.0, "flightB"), (-6.2, "flightC")):
    for deg in (0, 10, -10):
        run("flight y=%.1f yaw %+3d v=1.0" % (yc, deg), -11.2, yc, [(0.0, (1.0, 0, 0))], yaw=np.deg2rad(deg), secs=12.0, kind=kind)
    run("flight y=%.1f v=0.44" % yc, -11.2, yc, [(0.0, (0.44, 0, 0))], secs=15.0, kind=kind)
print("=== G) old stone steps (+y, centre x=-4.2, from y=-0.6, now with down-ramp) ===")
for deg in (0, 10, -10):
    run("stones yaw %+3d v=1.0" % deg, -4.2, -0.6, [(0.0, (1.0, 0, 0))], yaw=np.pi / 2 + np.deg2rad(deg), secs=10.0, kind="stones")
run("stones v=0.6", -4.2, -0.6, [(0.0, (0.6, 0, 0))], yaw=np.pi / 2, secs=11.0, kind="stones")
run("stones v=1.0 release @t=2.0 (on steps) -> auto", -4.2, -0.6, [(0.0, (1.0, 0, 0)), (2.0, (0, 0, 0))], yaw=np.pi / 2, secs=11.0, kind="stones", expect="ok")
print("=== H) flat driving not hijacked; obstacle strip moved away ===")
run("flat y=-1.5 x0=-3 fwd 1.0", -3.0, -1.5, [(0.0, (1.0, 0, 0))], secs=7.0, expect="ok", kind="flat")
run("flat y=-2.10 x0=-3 fwd 1.0", -3.0, -2.10, [(0.0, (1.0, 0, 0))], secs=7.0, expect="ok", kind="flat")
run("flat x=-7 y=-4 fwd 1.0", -7.0, -4.0, [(0.0, (1.0, 0, 0))], secs=7.0, expect="ok", kind="flat")
run("spawn -> past old obs2 spot (0.6,-1.6) fwd 1.0", 0.0, -1.6, [(0.0, (1.0, 0, 0))], secs=7.0, expect="ok", kind="flat")
run("corridor y=-3 reversing from 0.5", 0.5, -3.0, [(0.0, (-0.8, 0, 0))], secs=5.0, expect="ok", kind="flat")
run("obstacle strip hit test: fwd 1.0 into obs2 new (9.6,-7.2)", 8.8, -7.2, [(0.0, (1.0, 0, 0))], secs=5.0, expect="ok", kind="flat")
