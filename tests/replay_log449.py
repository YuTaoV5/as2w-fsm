"""Replay actual GUI log command segments through v448 / v449 to compare stair entry."""
import sys
import csv
import numpy as np
import mujoco
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


def build(policy):
    a = Args(); a.root = "."; a.no_auto_glide = False; a.trick = "sit"; a.model = _os.environ.get("AS2W_TEST_SCENE", "flat/as2w_scene_official.xml")
    a.flat_policy = policy; a.no_heading_assist = True; a.heading_assist = False; a.no_lateral_feedback = False
    sim, skills = A.build(a); return sim, skills, A.FSM(sim, skills, "FACTORY_STAND")


def place(sim, x, y, yaw=0.0):
    d = sim.data; d.qpos[:3] = [x, y, 0.45]; d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(sim.model, d)


def replay(path, t0, t1, policy, label=""):
    rows = [r for r in csv.DictReader(open(path)) if t0 <= float(r["t"]) <= t1]
    if not rows:
        print("no rows"); return
    sim, skills, fsm = build(policy)
    place(sim, float(rows[0]["x"]), float(rows[0]["y"]))
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    sk = skills["FLATWALK"]
    ups = []; trig = []; prev = 0.0; zmax = 0.0
    for r in rows:
        cmd = np.array([float(r["cmd_vx"]), float(r["cmd_vy"]), float(r["cmd_wz"])])
        out = fsm.step(cmd); sim.apply(out); sim.step()
        ups.append(float(sim.upright())); zmax = max(zmax, float(sim.base_pos()[2]))
        m0 = float(sk.memory[0])
        if m0 > prev + 5.0:
            trig.append((round(float(r["t"]), 2), round(float(sim.base_pos()[0]), 2), round(float(sim.base_pos()[1]), 2), int(m0)))
        prev = m0
    p = sim.base_pos()
    climbed = zmax > 1.0 and p[0] > 3.0 and fsm.name not in ("PASSIVE", "GETUP")
    print("%-10s %-5s t=%.1f..%.1f -> %-7s end=(%5.2f,%5.2f,%4.2f) zmax=%.2f up_min=%.2f trig=%s state=%s" % (
        label, policy, t0, t1, "CLIMBED" if climbed else "FAIL", p[0], p[1], p[2], zmax, min(ups), trig[:4], fsm.name))


if __name__ == "__main__":
    path = sys.argv[1]
    segs = [("attempt1", 11.5, 24.9), ("attempt2", 36.4, 44.3), ("attempt3", 45.2, 56.9),
            ("L2-attempt4", 58.0, 64.0), ("attempt5", 91.2, 96.0), ("slow-attempt6", 106.0, 113.5)]
    for pol in ("v448", "v449"):
        for label, t0, t1 in segs:
            replay(path, t0, t1, pol, label)
