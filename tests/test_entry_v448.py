"""v446 vs v447 vs v448: up-stair entry condition tests on the unified world map.

Covers:
  A) lab stairs (0.55,-3.0) approach matrix: x0 x speed -> climb / stall / fall + trigger count
  B) flat & terrain maneuvers: false-trigger (stair-mode entry = memory[0] jump) check
  C) trace of the "stall at first step" case: which entry conditions hold/fail
  D) brief-deceleration / high-speed stairs (flightB & lab, +-10/15 deg)
"""
import numpy as np
import mujoco

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


def build(policy="v447"):
    a = Args()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = "flat/as2w_scene.xml"
    a.flat_policy = policy
    a.no_heading_assist = True
    a.heading_assist = False
    a.no_lateral_feedback = False
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    # v449-entry study (2026-12-16): isolate from the 2026-12-21 F160 stair handover.
    fsm.F160_ENABLED = False
    fsm.F160_AUTO = False
    return sim, skills, fsm


def place(sim, x, y, yaw=0.0, z=0.45):
    d = sim.data
    d.qpos[:3] = [x, y, z]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)


def warm(sim, fsm, n=25):
    for _ in range(n):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()


def diag(obs, mem):
    """Decode the entry conditions from the 342-obs (frame 0 = newest) + memory."""
    o = np.asarray(obs, np.float32).reshape(6, 57)
    vx = float(o[0, 6]); vy = float(o[0, 7]); wz = float(o[0, 8])
    fl, fr = float(o[0, 37]), float(o[0, 38])
    lfl, lfr = float(o[1, 37]), float(o[1, 38])
    oldv = float(o[5, 6])
    avg434 = float(np.mean([o[3, 37], o[3, 38], o[4, 37], o[4, 38], o[5, 37], o[5, 38]]))
    rear = float(o[0, 39]) + float(o[0, 40])
    high = vx > 0.55
    thr = 0.17 if high else 0.025
    stall = min(lfl, lfr) < thr
    contact = min(fl, fr) < thr
    blocked = stall and contact
    keep434 = (not high) and blocked
    impact434 = (avg434 > 0.31) and high and contact
    hit434 = keep434 or impact434
    steady423 = abs(vx - oldv) < 0.04
    rolling447 = avg434 > 0.08
    drop447 = min(fl, fr) < min(0.55 * avg434, 0.26)
    soft447 = rolling447 and steady423 and drop447
    ready = oldv > 0.17 and float(mem[1]) < 1.0
    direct = abs(wz) < 0.12 and abs(vy) < 0.08
    level = abs(float(o[0, 4])) < 0.13 and abs(float(o[0, 3])) < 0.14
    possible = level and direct
    rearOk = rear < (1.52 if high else 0.88)
    return dict(vx=vx, fl=fl, fr=fr, lfl=lfl, lfr=lfr, avg434=avg434, rear=rear,
                hit434=hit434, soft447=soft447, drop447=drop447, steady423=steady423,
                ready=ready, possible=possible, rearOk=rearOk, mem0=float(mem[0]),
                mem1=float(mem[1]))


def run(policy, x0, y0, yaw=0.0, cmds=((0.4, 0, 0),), secs=14.0, tail=2.0):
    """cmds: single cmd tuple (vx,vy,wz) used for `secs`, or sequence of (cmd, seconds)."""
    if len(cmds) == 3 and np.isscalar(cmds[0]):
        cmds = [(cmds, secs)]
    elif len(cmds) == 1 and len(cmds[0]) == 3 and np.isscalar(cmds[0][0]):
        cmds = [(cmds[0], secs)]
    sim, skills, fsm = build(policy)
    place(sim, x0, y0, yaw)
    warm(sim, fsm)
    sk = skills["FLATWALK"]
    ups = []; trig = 0; prev_m0 = 0.0; mem0_max = 0.0; zmax = 0.0; rec = []
    for cmd, sec in cmds:
        for _ in range(int(sec / 0.02)):
            out = fsm.step(np.array(cmd, float)); sim.apply(out); sim.step()
            p = sim.base_pos(); up = float(sim.upright())
            ups.append(up); zmax = max(zmax, float(p[2]))
            m0 = float(sk.memory[0]); mem0_max = max(mem0_max, m0)
            if m0 > prev_m0 + 5.0:
                trig += 1
                rec.append((round(float(sim.data.time), 2), round(float(p[0]), 2), round(float(p[1]), 2), round(float(p[2]), 2), round(up, 2), round(m0, 0)))
            prev_m0 = m0
    p = sim.base_pos()
    return dict(end=(float(p[0]), float(p[1]), float(p[2])), up_min=min(ups), zmax=zmax,
                trig=trig, mem0_max=mem0_max, triggers=rec, state=fsm.name)


def outcome(r, x0, y0):
    x, y, z = r["end"]
    if r["state"] in ("PASSIVE", "GETUP"):
        return "FALL"
    if r["zmax"] > 1.0 and x > 3.0:
        return "CLIMBED"
    if r["zmax"] > 0.55:
        return "on-steps"
    return "blocked"


def part_a():
    print("=== A) lab stairs (y=-3.0): approach x0 x speed, v446/v447/v448 (14 s) ===")
    for pol in ("v446", "v447", "v448"):
        print("--- %s ---" % pol)
        for x0 in (0.55, 0.0, -0.5, -1.5):
            for v in (0.4, 0.5, 0.6, 0.85, 1.0):
                r = run(pol, x0, -3.0, cmds=((v, 0, 0),), secs=14.0)
                print("  x0=%+.2f v=%.2f -> %-8s end=(%.2f,%.2f,%.2f) up_min=%.3f zmax=%.2f trig=%d trig_at=%s" % (
                    x0, v, outcome(r, x0, -3.0), *r["end"], r["up_min"], r["zmax"], r["trig"],
                    r["triggers"][:3]))


def part_b():
    print("=== B) flat/terrain maneuvers: false stair-trigger check (v446/v447/v448) ===")
    seqs = [
        ("flat fwd1.2->stop", 0.0, 0.0, 0.0, [((1.2, 0, 0), 3.0), ((0, 0, 0), 2.5)]),
        ("flat 0.8->reverse-0.8", -2.0, 0.0, 0.0, [((0.8, 0, 0), 2.0), ((-0.8, 0, 0), 2.0)]),
        ("flat 0.4 turn0.8", -9.0, -0.5, 0.0, [((0.4, 0, 0), 1.0), ((0.4, 0, 0.8), 2.0)]),
        ("flat 1.2 turn0.8", -9.0, 5.0, 0.0, [((1.2, 0, 0), 1.5), ((1.2, 0, 0.8), 2.0)]),
        ("flat strafe0.4", -2.0, -5.5, 0.0, [((0, 0.4, 0), 2.0)]),
        ("flat combo1.2/0.4/0.8", -3.5, -5.0, 0.0, [((1.2, 0.4, 0.8), 3.0)]),
        ("gravel 1.2", -5.0, 8.4, 0.0, [((1.2, 0, 0), 6.0)]),
        ("cone 1.2", 7.8, -0.3, np.pi / 2, [((1.2, 0, 0), 6.0)]),
        ("stones 0.6", -4.2, 0.0, np.pi / 2, [((0.6, 0, 0), 4.0)]),
        ("mud 0.8", -3.0, 0.0, 0.0, [((0.8, 0, 0), 2.5)]),
        ("sand 0.8", 1.0, 0.0, 0.0, [((0.8, 0, 0), 2.5)]),
        ("water 0.8", 0.0, 3.0, np.pi / 2, [((0.8, 0, 0), 2.5)]),
    ]
    for pol in ("v446", "v447", "v448"):
        print("--- %s ---" % pol)
        for name, x0, y0, yaw, cmds in seqs:
            r = run(pol, x0, y0, yaw=yaw, cmds=cmds, secs=0.0)
            print("  %-24s trig=%d mem0_max=%.0f up_min=%.2f state=%-10s triggers=%s" % (
                name, r["trig"], r["mem0_max"], r["up_min"], r["state"], r["triggers"][:3]))


def part_c():
    print("=== C) trace: green-pad start (0.55,-3.0) v=0.4 ===")
    for pol in ("v448",):
        sim, skills, fsm = build(pol)
        place(sim, 0.55, -3.0)
        warm(sim, fsm)
        sk = skills["FLATWALK"]
        print("--- %s ---" % pol)
        rec = []
        for k in range(int(4.0 / 0.02)):
            obs = f"{sk.hist[0] if sk.hist else ''}"
            # build the obs exactly like the skill does: call step then read obs from the policy call
            out = fsm.step(np.array([0.4, 0, 0]))
            sim.apply(out); sim.step()
            dg = diag(np.concatenate(sk.hist), sk.memory)
            rec.append((round((k + 1) * 0.02, 2), round(float(sim.base_pos()[0]), 2), dg))
            if dg["mem0"] > 30 and k > 5:
                pass
        # print selected ticks
        for t, x, dg in rec:
            if t <= 3.0 and (int(round(t / 0.02)) % 5 == 0 or dg["hit434"] or dg["soft447"]):
                print("  t=%4.2f x=%.2f vx=%.2f fl=%.2f fr=%.2f lfl=%.2f lfr=%.2f avg434=%.2f rear=%.2f | steady=%d hit434=%d soft447=%d drop=%d ready=%d poss=%d rearOk=%d mem=(%.0f,%.0f)" % (
                    t, x, dg["vx"], dg["fl"], dg["fr"], dg["lfl"], dg["lfr"], dg["avg434"], dg["rear"],
                    dg["steady423"], dg["hit434"], dg["soft447"], dg["drop447"], dg["ready"], dg["possible"], dg["rearOk"], dg["mem0"], dg["mem1"]))
        break_ok = False


def part_d():
    print("=== D) high-speed / diagonal stairs: flightB & lab, +-10/15 deg, 0.85/1.0 (v448) ===")
    cases = [("lab", 0.0, -3.0), ("flightB", -11.2, -2.0)]
    for pol in ("v448",):
        print("--- %s ---" % pol)
        for name, x0, y0 in cases:
            for yaw_deg in (0, 10, -10, 15, -15):
                for v in (0.85, 1.0):
                    r = run(pol, x0, y0, yaw=np.deg2rad(yaw_deg), cmds=((v, 0, 0),), secs=10.0)
                    print("  %-8s yaw%+3d v=%.2f -> %-8s end=(%.2f,%.2f,%.2f) up_min=%.3f zmax=%.2f trig=%d" % (
                        name, yaw_deg, v, outcome(r, x0, y0), *r["end"], r["up_min"], r["zmax"], r["trig"]))


if __name__ == "__main__":
    import sys
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if which in ("all", "a"): part_a()
    if which in ("all", "b"): part_b()
    if which in ("all", "c"): part_c()
    if which in ("all", "d"): part_d()
