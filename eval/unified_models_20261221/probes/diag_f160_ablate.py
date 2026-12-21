"""Ablation: what makes F160 weaker in the FSM world than in its native harness?
   (A) flightC start/vx sweep in FSM world after the wheel-load fix.
   (B) plant variants on flightC (options / inertia / friction+solref / mass / masks).
   (C) FSM key-v F160 with full-W mapping 0.60: flightC etc. with 8-at-top.
"""
import sys, os
sys.path.insert(0, "/home/robot/as2w_fsm")
sys.path.insert(0, "/home/robot/as2w_fsm/tests")
import numpy as np, mujoco
import as2w_fsm as A
from f160_stair import F160StairPolicy, WHEEL_R, WHEEL_CAP

ROOT = "/home/robot/as2w_fsm"
POLICY = ROOT + "/policies/f160_v453/policy.onnx"


def yaw_of(q):
    w, x, y, z = [float(v) for v in q]
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def wheel_loads(sim, wb):
    m, d = sim.model, sim.data
    names = ["base_link", "JT128"] + ["%s_%s" % (leg, p) for leg in ("FL", "FR", "RL", "RR") for p in ("hip", "thigh", "calf", "foot")]
    robot = set()
    for n in names:
        try:
            robot.add(int(m.body(n).id))
        except Exception:
            pass
    loads = np.zeros(4)
    for c in range(d.ncon):
        con = d.contact[c]
        b1 = int(m.geom_bodyid[con.geom1]); b2 = int(m.geom_bodyid[con.geom2])
        f = float(d.efc_force[con.efc_address]) if con.efc_address >= 0 else 0.0
        if b1 in wb and b2 not in robot:
            loads[wb[b1]] += f
        elif b2 in wb and b1 not in robot:
            loads[wb[b2]] += f
    return loads


def make_sim(variant="fsm"):
    sim = A.Sim(ROOT + "/flat/as2w_scene.xml", base_z=0.45593)
    m = sim.model
    if variant in ("opts", "inertia", "geom", "mass", "masks", "all"):
        sim.set_timestep(0.005)
        m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        m.opt.cone = int(mujoco.mjtCone.mjCONE_ELLIPTIC)
        m.opt.impratio = 10.0
    if variant in ("inertia", "geom", "mass", "masks", "all"):
        for jn in [n for n in A.CANON[:12]]:
            j = m.joint(jn).id
            m.dof_armature[m.jnt_dofadr[j]] = 0.01
            m.dof_frictionloss[m.jnt_dofadr[j]] = 0.5 if "foot" not in jn else 0.15
        j = m.joint("FL_foot").id
        m.dof_armature[m.jnt_dofadr[j]] = 0.01
        m.dof_frictionloss[m.jnt_dofadr[j]] = 0.15
        for jn in [n for n in A.CANON[12:]]:
            j = m.joint(jn).id
            m.dof_armature[m.jnt_dofadr[j]] = 0.01
            m.dof_frictionloss[m.jnt_dofadr[j]] = 0.15
    if variant in ("geom", "mass", "masks", "all"):
        robot_bodies = set()
        for nm in ["base_link", "JT128"] + ["%s_%s" % (leg, p) for leg in ("FL", "FR", "RL", "RR") for p in ("hip", "thigh", "calf")]:
            try:
                robot_bodies.add(int(m.body(nm).id))
            except Exception:
                pass
        for g in range(m.ngeom):
            if int(m.geom_bodyid[g]) in robot_bodies:
                m.geom_friction[g, 0] = 0.35
                m.geom_solref[g] = [0.02, 1.0]
    if variant in ("mass", "masks", "all"):
        bid = int(m.body("base_link").id)
        m.body_mass[bid] += 1.512
        m.body_inertia[bid] *= 1.143  # +1.512kg on 10.58kg
    if variant in ("masks", "all"):
        # native: feet collide with each other too (both contype1 conaff1); FSM wheels (4,3) don't.
        for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot"):
            pass
        for g in range(m.ngeom):
            bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[g])) or ""
            if bn.endswith("_foot"):
                m.geom_contype[g] = 4
                m.geom_conaffinity[g] = 1 | 2 | 4  # + wheels(4) -> wheel-wheel collisions like native
    return sim


def run(gname, variant, vx, secs=12.0, x0=None, y0=None, first=None, risers=None):
    sim = make_sim(variant)
    m, d = sim.model, sim.data
    for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot"):
        m.actuator_ctrlrange[m.actuator(nm).id] = [-12.0, 12.0]
    sim.set_gains(np.array([55.0] * 12 + [0.0] * 4), np.array([2.0] * 12 + [2.0] * 4))
    wb = {int(m.body(nm).id): i for i, nm in enumerate(("FL_foot", "FR_foot", "RL_foot", "RR_foot"))}
    if first is None:
        first = -9.35; risers = [0.08, 0.16, 0.24]; y0 = -6.2; tread = 0.30
    if x0 is None:
        x0 = first - 1.0
    d.qpos[:3] = [x0, y0, 0.45593]; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    pol = F160StairPolicy(POLICY)
    top_h = sum(risers); x_min = first + (len(risers) - 1) * tread - 0.15
    yaw_ref = 0.0; up_min = 1.0; tilt_max = 0.0; succ = 0.0; top_t = None; fall_t = None; xmax = -99; zmax = 0.0
    loads_hist = []; vs = []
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
        loads_hist.append(loads.copy())
        p = sim.base_pos(); up = float(sim.upright()); tilt = float(np.degrees(np.arccos(np.clip(-sim.gravity_b()[2], -1.0, 1.0))))
        up_min = min(up_min, up); tilt_max = max(tilt_max, tilt); xmax = max(xmax, float(p[0])); zmax = max(zmax, float(p[2]))
        vs.append(float(d.qvel[0]))
        if k >= 30:
            top_ok = all(d.xpos[bid][2] > top_h + WHEEL_R - 0.05 and d.xpos[bid][0] > x_min for bid in wb)
            succ = succ + 0.02 if top_ok else 0.0
            if succ >= 0.30 - 1e-9 and top_t is None:
                top_t = (k + 1) * 0.02
            if up < 0.45 and fall_t is None:
                fall_t = (k + 1) * 0.02
            if top_t is not None or fall_t is not None:
                break
    L = np.asarray(loads_hist[30:]); sw = L < 5.0
    diagA = float(((sw[:, 0] | sw[:, 3]) & ~(sw[:, 1] | sw[:, 2])).mean()); diagB = float(((sw[:, 1] | sw[:, 2]) & ~(sw[:, 0] | sw[:, 3])).mean())
    both = float(((sw[:, 0] | sw[:, 3]) & (sw[:, 1] | sw[:, 2])).mean())
    reached = xmax > x_min + 0.3
    print("%-16s %-8s vx=%.2f top=%s traverse=%s top_t=%s fall=%s end=(%+.2f,%+.2f) up_min=%.2f tilt=%.1f vx_med=%+.2f xmax=%+.2f | sw=%s A=%.2f B=%.2f both=%.2f" % (
        gname, variant, vx, top_t is not None, reached, top_t and round(top_t, 2), fall_t and round(fall_t, 2),
        p[0], p[1], up_min, tilt_max, np.median(vs), xmax, [round(float(x), 2) for x in sw.mean(0)], diagA, diagB, both), flush=True)
    return top_t


if __name__ == "__main__":
    print("=== (A) flightC start/vx sweep — FSM default plant, fixed loads ===")
    for x0 in (-10.65, -10.5, -10.35, -10.2):
        for vx in (0.45, 0.50, 0.55, 0.60, 0.65):
            run("C x0=%.2f" % x0, "fsm", vx, secs=10.0, x0=x0)
    print("=== (B) plant ablation on flightC x0=-10.35 ===")
    for var in ("fsm", "opts", "inertia", "geom", "mass", "masks", "all"):
        for vx in (0.45, 0.60):
            run("flightC", var, vx, secs=10.0, x0=-10.35)
    print("=== (C) FSM key-v F160 with full-W=0.60: flightC (8 at top) ===")
    import test_unified_models as T
    for x0 in (-10.65, -10.5, -10.35, -10.2):
        for drive in (6.4, 6.6, 6.8):
            sim, skills, fsm = T.build(f160=True)
            skills["F160WALK"].FWD_VX = 0.60
            T.place(sim, x0, -6.2, 0.0)
            for _ in range(25):
                sim.apply(fsm.step(np.zeros(3))); sim.step()
            seen = set(); ups = []
            for i in range(int(round(9.0 / 0.02))):
                t = (i + 1) * 0.02
                if t <= 0.02 + 1e-9:
                    fsm.request("F160WALK")
                cmd = np.array([1.2, 0.0, 0.0]) if t < drive - 1e-9 else np.zeros(3)
                if abs(t - drive) < 0.011:
                    fsm.request("FACTORY_STAND")
                out = fsm.step(cmd); sim.apply(out); sim.step()
                seen.add(fsm.name); ups.append(float(sim.upright()))
            p = sim.base_pos()
            print("flightC x0=%.2f drive=%.1f FWD_VX=0.60 -> end=(%+.2f,%+.2f,%.2f) state=%s up_min=%.2f seen=%s" % (
                x0, drive, p[0], p[1], p[2], fsm.name, min(ups), sorted(seen)))
