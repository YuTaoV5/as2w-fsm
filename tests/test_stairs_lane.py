"""Lab-stair climb: lateral drift / slide-off analysis + heading-assist comparison."""
import sys
import numpy as np
import mujoco
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


def build(policy="v449", hdg=False):
    a = Args(); a.root = "."; a.no_auto_glide = False; a.trick = "sit"; a.model = "flat/as2w_scene.xml"
    a.flat_policy = policy
    a.no_heading_assist = not hdg
    a.heading_assist = hdg
    a.no_lateral_feedback = False
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    # v449 lane / heading-assist study: F160 lab handover disabled to isolate v449.
    fsm.F160_ENABLED = False
    fsm.F160_AUTO = False
    return sim, skills, fsm


def place(sim, x, y, yaw=0.0):
    d = sim.data; d.qpos[:3] = [x, y, 0.45]; d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(sim.model, d)


def yaw_of(sim):
    w, x, y, z = sim.data.qpos[3:7]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def run(label, x0, v, vy=0.0, wz=0.0, hdg=False, secs=14.0):
    sim, skills, fsm = build(hdg=hdg); place(sim, x0, -3.0)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    ys = []; yaws = []; ups = []; zs = []; xs = []
    slid = False; trig = 0; prev = 0.0
    sk = skills["FLATWALK"]
    for k in range(int(secs / 0.02)):
        out = fsm.step(np.array([v, vy, wz], float)); sim.apply(out); sim.step()
        p = sim.base_pos(); up = float(sim.upright()); yw = yaw_of(sim)
        xs.append(float(p[0])); ys.append(float(p[1])); ups.append(up); zs.append(float(p[2])); yaws.append(yw)
        m0 = float(sk.memory[0])
        if m0 > prev + 5.0:
            trig += 1
        prev = m0
        # sliding off the right side of the steps (stairs y in [-3.6,-2.4])
        if 0.9 < p[0] < 4.4 and p[2] > 0.42 and not slid:
            if p[1] > -2.55 and abs(p[1] + 3.0) > 0.42:
                slid = True
        if fsm.name in ("PASSIVE", "GETUP"):
            break
    p = sim.base_pos()
    climbed = max(zs) > 1.0 and p[0] > 4.6 and fsm.name not in ("PASSIVE", "GETUP")
    # lateral stats over the step region x in [0.9, 4.3]
    m = [i for i in range(len(xs)) if 0.9 <= xs[i] <= 4.3]
    if m:
        dev = [abs(ys[i] + 3.0) for i in m]; ymax = max(dev); yend = ys[m[-1]]; yawm = yaws[m[-1]]
    else:
        ymax = yend = yawm = float("nan")
    print("%-6s %-22s -> %-8s end=(%5.2f,%5.2f,%4.2f) up_min=%.2f trig=%d | steps: max|y+3|=%.2f y_end=%+.2f yaw_end=%+.3f slid=%s state=%s" % (
        "hdg" if hdg else "raw", label, "CLIMBED" if climbed else "FAIL", p[0], p[1], p[2], min(ups), trig, ymax, yend, yawm, slid, fsm.name))


if __name__ == "__main__":
    print("=== straight climbs: no heading assist ===")
    for x0 in (0.0, 0.55):
        for v in (0.44, 0.6, 0.85, 1.0, 1.08):
            run("x0=%.2f v=%.2f" % (x0, v), x0, v, hdg=False)
    print("=== straight climbs: --heading-assist ===")
    for x0 in (0.0, 0.55):
        for v in (0.44, 0.6, 0.85, 1.0, 1.08):
            run("x0=%.2f v=%.2f" % (x0, v), x0, v, hdg=True)
    print("=== with residual lateral / yaw stick input (like the GUI log) ===")
    for v, vy, wz in ((0.48, -0.06, -0.30), (1.08, 0.0, 0.10), (1.08, 0.0, -0.10), (1.0, 0.10, 0.0), (1.0, -0.10, 0.0)):
        run("v=%.2f vy=%+.2f wz=%+.2f" % (v, vy, wz), 0.0, v, vy=vy, wz=wz, hdg=False)
    for v, vy, wz in ((0.48, -0.06, -0.30), (1.08, 0.0, 0.10), (1.08, 0.0, -0.10), (1.0, 0.10, 0.0), (1.0, -0.10, 0.0)):
        run("v=%.2f vy=%+.2f wz=%+.2f" % (v, vy, wz), 0.0, v, vy=vy, wz=wz, hdg=True)
