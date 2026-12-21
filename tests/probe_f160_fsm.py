"""F160 stair policy probe in the CURRENT FSM MuJoCo world (SIM_ONLY).

1. 120-frame golden offline parity (obs/raw/applied/q_target/wheel_target).
2. Model comparison: FSM world robot vs F160 eval harness robot.
3. Rollouts in FSM world (Sim + flat/as2w_scene.xml): lab stairs / flight B / flight C /
   wide-tread stairs / long stairs; success = F160 _top_ok for 0.30 s; fall/tilt; speed;
   wheel saturation. Tests both FSM default physics and F160-like physics (5 ms implicitfast,
   elliptic, impratio 10, wheel ctrlrange +-12).
"""
import sys
import numpy as np
import mujoco

import os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.environ.get("F160_HANDOFF", "/home/robot/AS2W-Agent-1218/handoff-F160-r1/final/AS2W-v453-F160-SIM_ONLY-r1")
sys.path.insert(0, ROOT)
if os.path.isdir(PKG + "/sim"):
    sys.path.insert(0, PKG + "/sim")
import as2w_fsm as A
from f160_stair import F160StairPolicy, WHEEL_R, WHEEL_CAP

POLICY = os.path.join(ROOT, "policies", "f160_v453", "policy.onnx")
GOLDEN = os.path.join(ROOT, "policies", "f160_v453", "golden.json")


# ---------------------------------------------------------------- 1) golden parity
def golden_parity():
    import json
    cases = json.load(open(GOLDEN, encoding="utf-8"))
    pol = F160StairPolicy(POLICY)
    err = {}
    for r in cases:
        i = r["input"]
        got = pol.act(i["gyro"], i["gravity"], i["cmd"], i["q"], i["dq"], i["load"])
        exp = r["expected"]
        for k, g in (("obs", got["obs"]), ("raw", got["raw"]), ("applied", got["applied"]),
                     ("q_target", got["q_target"]), ("wheel_target", got["wheel_target"])):
            e = float(np.max(np.abs(np.asarray(g) - np.asarray(exp[k]))))
            err[k] = max(err.get(k, 0.0), e)
    assert all(v < 1e-4 for v in err.values()), err
    print("GOLDEN PARITY PASS 120 frames; max abs err:", {k: round(v, 9) for k, v in err.items()})


# ---------------------------------------------------------------- 2) model compare
def model_compare():
    sim = A.Sim(ROOT + "/flat/as2w_scene.xml")
    m = sim.model
    if not os.path.isfile(PKG + "/sim/harness_mj.py"):
        print("model compare skipped: F160 handoff package not found at", PKG)
        return
    import harness_mj as H
    xml = H.scene_stairs_up(height=0.16, tread=0.30, n=4, first=1.3, width=1.6, mu=1.0)
    mf = mujoco.MjModel.from_xml_path(xml)
    print("=== model compare: FSM world robot vs F160 eval robot ===")
    for tag, mm in (("FSM", m), ("F160-eval", mf)):
        mass = float(mm.body_mass.sum())
        opt = mm.opt
        print(f"[{tag}] nq={mm.nq} nv={mm.nv} nu={mm.nu} ngeom={mm.ngeom} mass={mass:.3f} "
              f"opt=(dt={opt.timestep}, integ={opt.integrator}, cone={opt.cone}, impratio={opt.impratio}, "
              f"iters={opt.iterations}, ls={opt.ls_iterations}, tol={opt.tolerance})")
        for jn in ("FL_hip", "FL_thigh", "FL_calf", "FL_foot"):
            try:
                j = mm.joint(jn).id
                print(f"   {jn:<8} armature={mm.dof_armature[mm.jnt_dofadr[j]]:.4f} damping={mm.dof_damping[mm.jnt_dofadr[j]]:.4f} "
                      f"frictionloss={mm.dof_frictionloss[mm.jnt_dofadr[j]]:.4f}")
            except Exception as e:
                print("   joint err", jn, e)
        for u in range(mm.nu):
            nm = mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_ACTUATOR, u)
            print(f"   act {nm:<8} trntype={int(mm.actuator_trntype[u])} biastype={int(mm.actuator_biastype[u])} "
                  f"gain0={mm.actuator_gainprm[u,0]:.3f} bias={mm.actuator_biasprm[u,1]:.3f},{mm.actuator_biasprm[u,2]:.3f} "
                  f"ctrl={mm.actuator_ctrlrange[u].round(2).tolist()} force={mm.actuator_forcerange[u].round(1).tolist()}")
        # robot geom stats by body
        rb = {}
        for g in range(mm.ngeom):
            bn = mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, int(mm.geom_bodyid[g])) or ""
            if bn in ("base_link", "JT128") or bn.startswith(("FL_", "FR_", "RL_", "RR_")):
                rb.setdefault(bn, []).append(g)
        for bn in ("base_link", "FL_hip", "FL_thigh", "FL_calf", "FL_foot"):
            gs = rb.get(bn, [])
            coll = [g for g in gs if mm.geom_contype[g] or mm.geom_conaffinity[g]]
            print(f"   body {bn:<8} geoms={len(gs)} coll={len(coll)} "
                  f"fric={[mm.geom_friction[g,0].round(2) for g in gs[:3]]} solref={[mm.geom_solref[g].round(4).tolist() for g in gs[:2]]} "
                  f"contype={[int(mm.geom_contype[g]) for g in coll]} conaff={[int(mm.geom_conaffinity[g]) for g in coll]}")
        print(f"   bodies: {[mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, b) for b in range(mm.nbody)][:6]} ... total {mm.nbody}")


# ---------------------------------------------------------------- 3) FSM-world rollout
def wheel_loads(sim, wheel_bodies):
    m, d = sim.model, sim.data
    loads = np.zeros(4)
    for c in range(d.ncon):
        con = d.contact[c]
        b1 = int(m.geom_bodyid[con.geom1]); b2 = int(m.geom_bodyid[con.geom2])
        if b1 == 0 and b2 == 0:
            continue
        if b1 == 0 or b2 == 0:
            rb = b2 if b1 == 0 else b1
            if rb in wheel_bodies:
                loads[wheel_bodies[rb]] += float(d.efc_force[con.efc_address]) if con.efc_address >= 0 else 0.0
    return loads


def yaw_of(q):
    w, x, y, z = [float(v) for v in q]
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def run(label, x0, y0, yaw, vx, top_h, first, tread, n, y_half, x_end_stop, mode="fsm",
        settle=30, max_t=14.0, yaw_deg_off=0.0):
    sim = A.Sim(ROOT + "/flat/as2w_scene.xml", base_z=0.45593)
    m, d = sim.model, sim.data
    if mode == "f160_phys":
        sim.set_timestep(0.005)
        m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        m.opt.cone = int(mujoco.mjtCone.mjCONE_ELLIPTIC)
        m.opt.impratio = 10.0
    # F160 eval sets wheel ctrlrange +-12 rad/s (FSM model: see model_compare)
    for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot"):
        u = m.actuator(nm).id
        m.actuator_ctrlrange[u] = [-12.0, 12.0]
    # gains: legs kp55/kd2, wheels kp0/kd2 (effort default = 60/60/90/15)
    sim.set_gains(np.array([55.0] * 12 + [0.0] * 4), np.array([2.0] * 12 + [2.0] * 4))
    d.qpos[:3] = [x0, y0, 0.45593]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)
    wheel_bodies = {int(m.body(nm).id): i for i, nm in enumerate(("FL_foot", "FR_foot", "RL_foot", "RR_foot"))}
    pol = F160StairPolicy(POLICY)
    yaw_ref = float(yaw + np.deg2rad(yaw_deg_off))
    tilt_max = 0.0; up_min = 1.0; succ_run = 0.0; top_t = None; fall_t = None
    x_max = -99.0; y_min = 99.0; y_max = -99.0; sat = 0; steps = 0; vs = []
    fall_run = 0
    nsteps = int(round(max_t / 0.02))
    for k in range(nsteps):
        q = sim.q16(); dq = sim.dq16()
        gyro = sim.angvel_b(); grav = sim.gravity_b()
        loads = wheel_loads(sim, wheel_bodies)
        if k < settle:
            cmd = (0.0, 0.0, 0.0)
        else:
            wz = float(np.clip(1.0 * (yaw_ref - yaw_of(d.qpos[3:7])), -0.6, 0.6))
            cmd = (vx, 0.0, wz)
        rec = pol.act(gyro, grav, cmd, q, dq, loads)
        target = np.concatenate([rec["q_target"], rec["wheel_target"]])
        sim.apply(target); sim.step()
        steps = k + 1
        p = d.qpos[:3]
        tilt = float(np.degrees(np.arccos(np.clip(-sim.gravity_b()[2], -1.0, 1.0))))
        tilt_max = max(tilt_max, tilt); up_min = min(up_min, float(sim.upright()))
        if tilt > 55.0:
            fall_run += 1
        else:
            fall_run = 0
        if fall_run >= 5 and fall_t is None:
            fall_t = steps * 0.02
        if p[2] < 0.12 and k > 25 and fall_t is None:
            fall_t = steps * 0.02
        x_max = max(x_max, float(p[0])); y_min = min(y_min, float(p[1])); y_max = max(y_max, float(p[1]))
        # speed (body vx) and wheel saturation stats (after settle)
        if k >= settle:
            vs.append(float(sim.data.qvel[0]))
            sat += int(np.sum(np.abs(rec["applied"][12:16]) >= WHEEL_CAP - 1e-5))
        # top_ok: all four wheels on the top plateau (F160 _top_ok with uniform first/tread/n)
        top_ok = True
        for bid in wheel_bodies:                # dict: body_id -> leg index
            wp = d.xpos[bid]
            if not (wp[2] > top_h + WHEEL_R - 0.05 and wp[0] > first + (n - 1) * tread - 0.15):
                top_ok = False; break
        if top_ok and k >= settle and fall_t is None:
            succ_run += 0.02
            if succ_run >= 0.3 - 1e-9 and top_t is None:
                top_t = steps * 0.02
                break
        else:
            succ_run = 0.0
        if fall_t is not None:
            break
        if float(p[0]) > x_end_stop or abs(float(p[1]) - y0) > y_half + 0.40:
            break
    p = d.qpos[:3]
    ok = top_t is not None and fall_t is None
    v_arr = np.asarray(vs) if vs else np.zeros(1)
    print(f"{label:<40} {'TOP ' if ok else 'FAIL'} mode={mode:<8} top_t={top_t and round(top_t, 2)} fall_t={fall_t and round(fall_t, 2)} "
          f"t_end={steps * 0.02:.2f} end=({p[0]:+.2f},{p[1]:+.2f},{p[2]:.2f}) yaw={np.degrees(yaw_of(d.qpos[3:7])):+.1f} "
          f"tilt_max={tilt_max:.1f} up_min={up_min:.2f} vx_med={np.median(v_arr):.2f} sat={sat / max(1, len(vs) * 4):.2f} xmax={x_max:+.2f}")
    return dict(label=label, ok=ok, top_t=top_t, fall_t=fall_t, x=float(p[0]), y=float(p[1]), z=float(p[2]),
                tilt_max=tilt_max, up_min=up_min, vx_med=float(np.median(v_arr)), sat=sat / max(1, len(vs) * 4),
                xyz=(float(p[0]), float(p[1]), float(p[2])))


def rollouts(mode):
    print(f"=== F160 rollouts in FSM world (mode={mode}) ===")
    # lab: steps x 1.0..2.2 (17/15/15/13 cm), platform 2.2..2.6 top 0.60, first=1.0, tread=0.30, n=4, width 1.2
    for x0 in (0.0, 0.3, -0.3):
        run(f"lab x0={x0:+.1f} y=-3 yaw=0 v=0.32", x0, -3.0, 0.0, 0.32, 0.60, 1.0, 0.30, 4, 0.60, 5.6, mode)
    for yaw_deg in (10, -10):
        run(f"lab x0=0.0 y=-3 yaw={yaw_deg:+d} v=0.32", 0.0, -3.0, np.deg2rad(yaw_deg), 0.32, 0.60, 1.0, 0.30, 4, 0.60, 5.6, mode)
    run("lab x0=0.0 y=-2.9 v=0.32", 0.0, -2.9, 0.0, 0.32, 0.60, 1.0, 0.30, 4, 0.60, 5.6, mode)
    # flight B: steps -9.35..-8.45 (6/12/18), platform -8.3..-7.5 top 0.24, width 1.6
    for x0 in (-10.35, -9.95, -10.65):
        run(f"flightB x0={x0:+.2f} y=-2 yaw=0 v=0.32", x0, -2.0, 0.0, 0.32, 0.24, -9.35, 0.30, 3, 0.80, -5.4, mode)
    # flight C: steps -9.35..-8.45 (8/16/24), platform top 0.32
    for x0 in (-10.35, -9.95):
        run(f"flightC x0={x0:+.2f} y=-6.2 yaw=0 v=0.32", x0, -6.2, 0.0, 0.32, 0.32, -9.35, 0.30, 3, 0.80, -5.4, mode)
    # wide-tread: first 2.5, n=5, tread 0.70, top 0.80, width 2.0, platform 6.0..6.8, y=-10.2
    for x0 in (1.5, 1.8, 1.2):
        run(f"wide x0={x0:+.2f} y=-10.2 yaw=0 v=0.32", x0, -10.2, 0.0, 0.32, 0.80, 2.5, 0.70, 5, 1.00, 9.6, mode)
    # long: first -4.2, n=9, tread 0.30, top 1.35, width 1.6, platform -1.5..-0.7, y=-5.2
    for x0 in (-5.2, -4.9, -5.5):
        run(f"long x0={x0:+.2f} y=-5.2 yaw=0 v=0.32", x0, -5.2, 0.0, 0.32, 1.35, -4.2, 0.30, 9, 0.80, 3.1, mode)
    # speed sweep on lab & long (0.30..0.45 trained; 0.55/0.65 OOD)
    for v in (0.30, 0.40, 0.45, 0.55):
        run(f"lab x0=0.0 v={v}", 0.0, -3.0, 0.0, v, 0.60, 1.0, 0.30, 4, 0.60, 5.6, mode)
    for v in (0.30, 0.40, 0.45, 0.55):
        run(f"long x0=-5.2 v={v}", -5.2, -5.2, 0.0, v, 1.35, -4.2, 0.30, 9, 0.80, 3.1, mode)


if __name__ == "__main__":
    mode_arg = sys.argv[1] if len(sys.argv) > 1 else "all"
    if mode_arg in ("all", "golden"):
        golden_parity()
    if mode_arg in ("all", "models"):
        model_compare()
    if mode_arg in ("all", "fsm"):
        rollouts("fsm")
    if mode_arg in ("all", "f160_phys"):
        rollouts("f160_phys")
