"""Diagnose why v448 misses the up-stair trigger at some speeds/lateral offsets.

Reproduces the GUI observations (short run-up from x~0.2-0.55 at 1.0-1.2 m/s fails,
L2/slow ~0.4-0.5 climbs) and breaks down which entry gate blocks the trigger.
"""
import numpy as np
import mujoco

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


def build(policy="v449"):
    a = Args()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = _os.environ.get("AS2W_TEST_SCENE", "flat/as2w_scene_official.xml")
    a.flat_policy = policy
    a.no_heading_assist = True
    a.heading_assist = False
    a.no_lateral_feedback = False
    sim, skills = A.build(a)
    return sim, skills, A.FSM(sim, skills, "FACTORY_STAND")


def place(sim, x, y, yaw=0.0):
    d = sim.data
    d.qpos[:3] = [x, y, 0.45]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)


def conditions(obs, mem):
    o = np.asarray(obs, np.float32).reshape(6, 57)
    vx = float(o[0, 6]); vy = float(o[0, 7]); wz = float(o[0, 8])
    pitch = float(o[0, 3]); roll = float(o[0, 4])
    fl, fr = float(o[0, 37]), float(o[0, 38])
    lfl, lfr = float(o[1, 37]), float(o[1, 38])
    oldv = float(o[5, 6])
    avg = float(np.mean([o[3, 37], o[3, 38], o[4, 37], o[4, 38], o[5, 37], o[5, 38]]))
    rear = float(o[0, 39]) + float(o[0, 40])
    high = vx > 0.55
    thr = 0.17 if high else 0.025
    stall = min(lfl, lfr) < thr
    contact = min(fl, fr) < thr
    blocked = stall and contact
    keep434 = (not high) and blocked
    impact434 = (avg > 0.31) and high and contact
    hit434 = keep434 or impact434
    steady = abs(vx - oldv) < 0.04
    rolling = avg > 0.08
    drop = min(fl, fr) < min(0.55 * avg, 0.26)
    soft = rolling and steady and drop
    ready = oldv > 0.17 and float(mem[1]) < 1.0
    direct = abs(wz) < 0.12 and abs(vy) < 0.08
    level = abs(roll) < 0.13 and abs(pitch) < 0.14
    possible = level and direct
    rearOk = rear < (1.52 if high else 0.88)
    cand = (hit434 or soft) and ready and possible and rearOk
    return dict(vx=vx, vy=vy, wz=wz, pitch=pitch, roll=roll, fl=fl, fr=fr, avg=avg, rear=rear,
                hit=hit434, soft=soft, drop=drop, steady=steady, rolling=rolling,
                ready=ready, direct=direct, level=level, possible=possible, rearOk=rearOk,
                cand=cand, mem0=float(mem[0]), mem1=float(mem[1]))


def run(label, x0, v, vy=0.0, wz=0.0, yaw=0.0, secs=9.0, policy="v449", verbose=False):
    sim, skills, fsm = build(policy)
    place(sim, x0, -3.0, yaw)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    sk = skills["FLATWALK"]
    rec = []
    for k in range(int(secs / 0.02)):
        prev_mem = sk.memory.copy()
        out = fsm.step(np.array([v, vy, wz], float))
        sim.apply(out); sim.step()
        dg = conditions(np.concatenate(sk.hist), prev_mem)
        dg["x"] = float(sim.base_pos()[0]); dg["y"] = float(sim.base_pos()[1]); dg["z"] = float(sim.base_pos()[2])
        dg["up"] = float(sim.upright()); dg["t"] = round((k + 1) * 0.02, 2)
        dg["st"] = fsm.name
        rec.append(dg)
    x = sim.base_pos()[0]; zmax = max(r["z"] for r in rec); upmin = min(r["up"] for r in rec)
    climbed = zmax > 1.0 and x > 3.0 and fsm.name not in ("PASSIVE", "GETUP")
    # first contact-ish tick: front drops or x in [0.70,0.95]
    first = None
    for r in rec:
        if r["x"] >= 0.70:
            first = r; break
    # aggregate gate failures over ticks where a front contact event exists (front min < 0.26) and cmd forward
    n_evt = 0; fail = dict(ready=0, direct=0, level=0, rearOk=0, any=0)
    for r in rec:
        if r["vx"] > 0.17 and r["avg"] > 0.08 and min(r["fl"], r["fr"]) < min(0.55 * r["avg"], 0.26) + 0.05:
            n_evt += 1
            if not r["ready"]:
                fail["ready"] += 1
            elif not r["direct"]:
                fail["direct"] += 1
            elif not r["level"]:
                fail["level"] += 1
            elif not r["rearOk"]:
                fail["rearOk"] += 1
            elif not (r["hit"] or r["soft"]):
                fail["any"] += 1
    print("%-24s x0=%.2f v=%.2f vy=%.2f yaw=%+3.0f -> %-8s x=%.2f zmax=%.2f up_min=%.2f evt=%d fail=%s" % (
        label, x0, v, vy, np.rad2deg(yaw), "CLIMBED" if climbed else "FAIL", x, zmax, upmin, n_evt, fail))
    if verbose and first:
        print("  first x>=0.70 at t=%.2f; window:" % first["t"])
        for r in rec:
            if first["t"] - 0.30 <= r["t"] <= first["t"] + 0.60:
                print("   t=%5.2f x=%.2f z=%.2f up=%.2f cmd=(%+.2f,%+.2f,%+.2f) pitch=%+.2f roll=%+.2f fl=%.2f fr=%.2f avg=%.2f rear=%.2f | hit=%d soft=%d st=%d drop=%d rd=%d dir=%d lvl=%d rOk=%d cand=%d mem=(%.0f,%.0f)" % (
                    r["t"], r["x"], r["z"], r["up"], r["vx"], r["vy"], r["wz"], r["pitch"], r["roll"], r["fl"], r["fr"], r["avg"], r["rear"],
                    r["hit"], r["soft"], r["steady"], r["drop"], r["ready"], r["direct"], r["level"], r["rearOk"], r["cand"], r["mem0"], r["mem1"]))
    return rec, climbed


if __name__ == "__main__":
    print("=== A) short run-up x0=0.2: speed sweep (straight) ===")
    for v in (0.2, 0.44, 0.6, 0.85, 1.0, 1.2):
        run("straight", 0.2, v)
    print("=== B) x0=0.55: speed sweep ===")
    for v in (0.44, 0.6, 0.85, 1.0, 1.2):
        run("straight", 0.55, v)
    print("=== C) lateral stick offset vy (x0=0.2) ===")
    for v in (0.44, 0.85, 1.2):
        for vy in (0.0, 0.06, 0.10, 0.14, -0.10):
            run("vy", 0.2, v, vy=vy)
    print("=== D) small yaw turn cmd wz (x0=0.2) ===")
    for v in (0.44, 1.0, 1.2):
        for wz in (0.0, 0.10, 0.16, -0.16):
            run("wz", 0.2, v, wz=wz)
    print("=== E) verbose trace: failing 1.2 vs climbing 0.44 (x0=0.2) ===")
    run("trace 1.2", 0.2, 1.2, verbose=True)
    run("trace 0.44", 0.2, 0.44, verbose=True)
