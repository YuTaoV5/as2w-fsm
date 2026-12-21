"""Plant variant matrix: lab yaw+10 vs flightC (direct F160 loop in FSM world)."""
import sys
sys.path.insert(0, "/home/robot/as2w_fsm")
sys.path.insert(0, "/home/robot")
import numpy as np, mujoco
from diag_f160_ablate import make_sim, wheel_loads, yaw_of
from f160_stair import F160StairPolicy, WHEEL_R

POLICY = "/home/robot/as2w_fsm/policies/f160_v453/policy.onnx"


def run2(label, variant, x0, y0, yaw_deg, first, risers, tread, secs=8.0, vx=0.45):
    sim = make_sim(variant)
    m, d = sim.model, sim.data
    for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot"):
        m.actuator_ctrlrange[m.actuator(nm).id] = [-12.0, 12.0]
    sim.set_gains(np.array([55.0] * 12 + [0.0] * 4), np.array([2.0] * 12 + [2.0] * 4))
    wb = {int(m.body(nm).id): i for i, nm in enumerate(("FL_foot", "FR_foot", "RL_foot", "RR_foot"))}
    yaw0 = np.deg2rad(yaw_deg)
    d.qpos[:3] = [x0, y0, 0.45593]; d.qpos[3:7] = [np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)]
    d.qpos[sim.qadr] = A_STAND = np.array([-0.15, 0.6, -1.2, 0.15, 0.6, -1.2, -0.15, 0.6, -1.2, 0.15, 0.6, -1.2, 0, 0, 0, 0])
    d.qvel[:] = 0; mujoco.mj_forward(m, d)
    pol = F160StairPolicy(POLICY)
    yaw_ref = yaw0; up_min = 1.0; tilt_max = 0.0; xmax = -99; zmax = 0.0; fall = None; loads_hist = []; vs = []
    top_h = sum(risers); x_min = first + (len(risers) - 1) * tread - 0.15
    top_t = None; succ = 0.0
    for k in range(int(round(secs / 0.02))):
        q = sim.q16(); dq = sim.dq16()
        if k < 30:
            c = (0.0, 0.0, 0.0)
        else:
            wz = float(np.clip(1.0 * (yaw_ref - yaw_of(d.qpos[3:7])), -0.6, 0.6))
            c = (vx, 0.0, wz)
        loads = wheel_loads(sim, wb)
        rec = pol.act(sim.angvel_b(), sim.gravity_b(), c, q, dq, loads)
        sim.apply(np.concatenate([rec["q_target"], rec["wheel_target"]])); sim.step()
        if k >= 30:
            loads_hist.append(loads.copy())
        p = sim.base_pos(); up = float(sim.upright()); tilt = float(np.degrees(np.arccos(np.clip(-sim.gravity_b()[2], -1.0, 1.0))))
        up_min = min(up_min, up); tilt_max = max(tilt_max, tilt); xmax = max(xmax, float(p[0])); zmax = max(zmax, float(p[2])); vs.append(float(d.qvel[0]))
        if k >= 30:
            top_ok = all(d.xpos[bid][2] > top_h + WHEEL_R - 0.05 and d.xpos[bid][0] > x_min for bid in wb)
            succ = succ + 0.02 if top_ok else 0.0
            if succ >= 0.30 - 1e-9 and top_t is None:
                top_t = (k + 1) * 0.02
            if up < 0.45 and fall is None:
                fall = (k + 1) * 0.02
            if fall is not None:
                break
    L = np.asarray(loads_hist) if loads_hist else np.zeros((1, 4)); sw = L < 5.0
    diagA = float(((sw[:, 0] | sw[:, 3]) & ~(sw[:, 1] | sw[:, 2])).mean()); diagB = float(((sw[:, 1] | sw[:, 2]) & ~(sw[:, 0] | sw[:, 3])).mean())
    both = float(((sw[:, 0] | sw[:, 3]) & (sw[:, 1] | sw[:, 2])).mean())
    print("%-10s %-8s end=(%+.2f,%+.2f,%.2f) up_min=%.2f tilt=%.1f xmax=%+.2f zmax=%.2f top=%s fall=%s | sw=%s A=%.2f B=%.2f both=%.2f" % (
        label, variant, p[0], p[1], p[2], up_min, tilt_max, xmax, zmax, top_t is not None, fall,
        [round(float(x), 2) for x in sw.mean(0)], diagA, diagB, both), flush=True)


if __name__ == "__main__":
    print("=== lab x0=-0.3 yaw+10 (narrow 1.2 m, 17/15/15/13, platform 0.7) ===")
    for var in ("fsm", "opts", "inertia", "geom", "mass", "masks", "all"):
        run2("lab+10", var, -0.3, -3.0, 10.0, 1.0, [0.17, 0.15, 0.15, 0.13], 0.30, secs=7.0)
    print("=== flightC x0=-10.35 (8/16/24, gap .15, platform .8) ===")
    for var in ("fsm", "opts", "inertia", "geom", "mass", "masks", "all"):
        run2("flightC", var, -10.35, -6.2, 0.0, -9.35, [0.08, 0.16, 0.24], 0.30, secs=7.0)
    print("=== lab yaw 0 (reference) ===")
    for var in ("fsm", "opts", "all"):
        run2("lab0", var, -0.3, -3.0, 0.0, 1.0, [0.17, 0.15, 0.15, 0.13], 0.30, secs=6.0)
