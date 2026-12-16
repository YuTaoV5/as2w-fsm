"""Extra v449 checks: real-drive-like scenarios and flat side effects."""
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
    sim, skills = A.build(a); return sim, skills, A.FSM(sim, skills, "FACTORY_STAND")


def place(sim, x, y, yaw=0.0):
    d = sim.data; d.qpos[:3] = [x, y, 0.45]; d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(sim.model, d)


def run(label, x0, y0, seq, tail_eval=1.0, policy="v449"):
    """seq: list of (cmd, secs)."""
    sim, skills, fsm = build(policy); place(sim, x0, y0)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    sk = skills["FLATWALK"]; ups = []; trig = 0; prev = 0.0; zmax = 0.0; xmax = -9
    for cmd, secs in seq:
        for _ in range(int(secs / 0.02)):
            out = fsm.step(np.array(cmd, float)); sim.apply(out); sim.step()
            ups.append(float(sim.upright())); zmax = max(zmax, float(sim.base_pos()[2]))
            xmax = max(xmax, float(sim.base_pos()[0]))
            m0 = float(sk.memory[0])
            if m0 > prev + 5.0:
                trig += 1
            prev = m0
    p = sim.base_pos()
    climbed = zmax > 1.0 and p[0] > 3.0 and fsm.name not in ("PASSIVE", "GETUP")
    print("%-38s -> %-8s end=(%5.2f,%5.2f,%4.2f) zmax=%.2f up_min=%.2f trig=%d %s" % (
        label, "CLIMBED" if climbed else "no", p[0], p[1], p[2], zmax, min(ups), trig, fsm.name))


print("=== 1) spawn -> strafe right to y=-3 -> W 1.2 (real GUI route) ===")
run("strafe -0.4 7.5s + W1.2 10s", 0.0, 0.0, [((0, -0.4, 0), 7.5), ((1.2, 0, 0), 10.0)])
run("strafe -0.4 7.5s + W0.6 12s", 0.0, 0.0, [((0, -0.4, 0), 7.5), ((0.6, 0, 0), 12.0)])
run("strafe -0.4 7.5s + W0.44 14s", 0.0, 0.0, [((0, -0.4, 0), 7.5), ((0.44, 0, 0), 14.0)])

print("=== 2) x0=0.2 v=1.2 with lateral/yaw stick noise ===")
for vy, wz in ((0.10, 0), (0.14, 0), (0.18, 0), (-0.14, 0), (0.10, 0.10), (0.10, 0.16), (0, 0.16), (0, -0.16), (0.14, -0.10)):
    run("x0.2 v1.2 vy%+.2f wz%+.2f" % (vy, wz), 0.2, -3.0, [((1.2, vy, wz), 9.0)])

print("=== 3) x0=0.2 v=0.44 (L2) with lateral stick noise ===")
for vy in (0.10, 0.14, 0.18, -0.14):
    run("x0.2 v0.44 vy%+.2f" % vy, 0.2, -3.0, [((0.44, vy, 0), 14.0)])

print("=== 4) flat straight on clear ground: false triggers ===")
for v in (0.44, 0.6, 0.85, 1.0, 1.2):
    run("flat clear(-9,-0.5) v=%.2f" % v, -9.0, -0.5, [((v, 0, 0), 6.0 if v > 0.5 else 5.0)])

print("=== 5) flat over sand edge (origin +x) & waterbed edge: side effects ===")
run("origin +x 1.2 5s (sand edge)", 0.0, 0.0, [((1.2, 0, 0), 5.0)])
run("origin +x 0.44 8s (sand edge)", 0.0, 0.0, [((0.44, 0, 0), 8.0)])
run("water approach 0.8 2.5s", 0.0, 3.0, [((0.8, 0, 0), 2.5)])

print("=== 6) flat maneuvers for false triggers ===")
run("fwd1.2 2.5s -> stop 2s", -9.0, -5.0, [((1.2, 0, 0), 2.5), ((0, 0, 0), 2.0)])
run("fwd1.2 1.5s -> reverse -0.8 2s", -9.0, -5.0, [((1.2, 0, 0), 1.5), ((-0.8, 0, 0), 2.0)])
run("fwd0.44 turn0.3 3s", -9.0, -5.0, [((0.44, 0, 0), 1.0), ((0.44, 0, 0.3), 3.0)])
run("fwd1.2 turn0.3 2s", -9.0, -5.0, [((1.2, 0, 0), 1.0), ((1.2, 0, 0.3), 2.0)])
run("fwd0.85 vy+0.2 3s", -9.0, -5.5, [((0.85, 0.2, 0), 3.0)])
run("fwd0.85 vy-0.2 3s", -9.0, -3.5, [((0.85, -0.2, 0), 3.0)])
