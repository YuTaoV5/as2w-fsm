"""Reproduce the latest GUI-log stair failures: yaw offset, close start, residual wz, reverse/hold on steps."""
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


def yaw_of(sim):
    w, x, y, z = sim.data.qpos[3:7]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def run(label, x0, y0, seq, yaw=0.0, secs=10.0):
    """seq: list of (t_start, cmd) held from t_start; or single cmd tuple."""
    if len(seq) == 3 and np.isscalar(seq[0]):
        seq = [(0.0, seq)]
    seq = sorted(seq, key=lambda e: e[0])
    sim, skills, fsm = build(); place(sim, x0, y0, yaw)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    k = 0; cmd = np.zeros(3); ups = []; xs = []; ys = []; zs = []; yaws = []
    for t in np.arange(0.02, secs + 1e-9, 0.02):
        while k < len(seq) and seq[k][0] <= t + 1e-9:
            cmd = np.array(seq[k][1], float); k += 1
        out = fsm.step(cmd); sim.apply(out); sim.step()
        p = sim.base_pos(); ups.append(float(sim.upright())); xs.append(float(p[0])); ys.append(float(p[1])); zs.append(float(p[2])); yaws.append(yaw_of(sim))
    p = sim.base_pos()
    climbed = max(zs) > 1.0 and p[0] > 4.6 and fsm.name not in ("PASSIVE", "GETUP")
    print("%-46s -> %-8s end=(%5.2f,%5.2f,%4.2f) up_min=%.2f xmax=%.2f zmax=%.2f yaw_end=%+.2f state=%s" % (
        label, "CLIMBED" if climbed else "FAIL", p[0], p[1], p[2], min(ups), max(xs), max(zs), yaws[-1], fsm.name))


print("=== A) yaw offset at entry (v=1.08, from x=0.2,y=-2.96) ===")
for deg in (0, 5, 10, 15, -5, -10, -15):
    run("yaw %+3d deg" % deg, 0.2, -2.96, [(0.0, (1.08, 0, 0))], yaw=np.deg2rad(deg), secs=9.0)
print("=== B) close start (front at step), yaw 0 / +10 ===")
for x0 in (0.35, 0.55, 0.65, 0.75):
    for deg in (0, 10, -10):
        run("x0=%.2f yaw %+3d" % (x0, deg), x0, -2.96, [(0.0, (1.08, 0, 0))], yaw=np.deg2rad(deg), secs=9.0)
print("=== C) residual wz during approach (from x=-0.5,y=-3.0) ===")
run("v1.08, wz+0.3 for 0.4s then 0", -0.5, -3.0, [(0.0, (1.08, 0, 0.30)), (0.4, (1.08, 0, 0))], secs=10.0)
run("v1.08, wz-0.3 for 0.4s then 0", -0.5, -3.0, [(0.0, (1.08, 0, -0.30)), (0.4, (1.08, 0, 0))], secs=10.0)
run("L2 0.48, wz-0.3 for 0.5s then 0", -0.5, -3.0, [(0.0, (0.48, 0, -0.30)), (0.5, (0.48, 0, 0))], secs=12.0)
run("v1.08, vy+0.2 for 0.5s then 0", -0.5, -3.0, [(0.0, (1.08, 0.2, 0)), (0.5, (1.08, 0, 0))], secs=10.0)
print("=== D) on the steps: hold / reverse / sideways ===")
for cmdname, cmds in (("hold 0", [(0.0, (1.08, 0, 0)), (1.2, (0, 0, 0))]),
                      ("reverse -0.6", [(0.0, (1.08, 0, 0)), (1.2, (-0.6, 0, 0))]),
                      ("reverse -0.8", [(0.0, (1.08, 0, 0)), (1.2, (-0.8, 0, 0))]),
                      ("strafe vy -0.3", [(0.0, (1.08, 0, 0)), (1.2, (0, -0.3, 0))]),
                      ("turn wz -0.5", [(0.0, (1.08, 0, 0)), (1.2, (0, 0, -0.5))])):
    run("climb then %s @1.2s" % cmdname, 0.0, -3.0, cmds, secs=8.0)
print("=== E) obstacles on the spawn->stairs path ===")
for x0, y0, yaw, v, label in ((0.3, -1.6, 0.0, 1.0, "obs2 bar: fwd 1.0 from (0.3,-1.6)"),
                              (0.9, -1.2, 0.0, 1.0, "obs5 post: fwd 1.0 from (0.9,-1.2)"),
                              (0.9, -1.2, 0.0, 0.5, "obs5 post: fwd 0.5 from (0.9,-1.2)"),
                              (1.5, -1.2, np.pi, 1.0, "obs5 post: fwd 1.0 from (1.5,-1.2) heading -x")):
    run(label, x0, y0, [(0.0, (v, 0, 0))], yaw=yaw, secs=6.0)
