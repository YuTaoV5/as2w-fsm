"""Root-cause diagnostic: why is F160 strong in its handoff harness but weaker in the FSM world?

2x2 comparison:
  * plant: native F160 harness (robot.xml, 5 ms implicitfast/elliptic/impratio10, native PD,
    armature/frictionloss, cylinder+mesh wheels) vs FSM world (Y23 robot, 1.25 ms Euler, SW PD,
    STL wheels only, armature 0/frictionloss 0, all friction 1.0/solref 0.007).
  * geometry: G0 = F160 eval base (uniform 4x0.16, 0.30 tread, width 1.6, platform 3.0)
              G1 = FSM lab (17/15/15/13, width 1.2, platform 0.7)
              G2 = FSM wide (5x0.16, tread 0.70, width 2.0, platform 0.8)
              G3 = FSM long (9x0.15, tread 0.30, width 1.6, platform 0.8)
              G4 = FSM flightB (6/12/18, gap 0.15, width 1.6, platform 0.8)
              G5 = FSM flightC (8/16/24, gap 0.15, width 1.6, platform 0.8)
Same F160 protocol: 30 zero cycles, then vx + external heading hold wz=clip(1.0*(yaw_ref-yaw),+-0.6);
start = first riser - 1.0 m, y=0, yaw=0.
"""
import sys, os, json, dataclasses
import xml.etree.ElementTree as ET
sys.path.insert(0, "/home/robot/as2w_fsm")
sys.path.insert(0, "/home/robot/as2w_fsm/tests")
sys.path.insert(0, "/home/robot/AS2W-Agent-1218/handoff-F160-r1/final/AS2W-v453-F160-SIM_ONLY-r1/sim")
import numpy as np, mujoco
import as2w_fsm as A
from f160_stair import F160StairPolicy, WHEEL_R, WHEEL_CAP

ROOT = "/home/robot/as2w_fsm"
PKG = "/home/robot/AS2W-Agent-1218/handoff-F160-r1/final/AS2W-v453-F160-SIM_ONLY-r1"
POLICY = ROOT + "/policies/f160_v453/policy.onnx"

# name -> (risers, tread, width, first, platform_len, gap, FSM y / first-riser x offset)
GEOS = {
    "G0_native_base": ([0.16] * 4, 0.30, 1.6, 1.3, 3.0, 0.0, None),
    "G1_lab":         ([0.17, 0.15, 0.15, 0.13], 0.30, 1.2, 1.3, 0.7, 0.0, (-3.0, 1.0)),
    "G2_wide":        ([0.16] * 5, 0.70, 2.0, 1.3, 0.8, 0.0, (-10.2, 2.5)),
    "G3_long":        ([0.15] * 9, 0.30, 1.6, 1.3, 0.8, 0.0, (-5.2, -4.2)),
    "G4_flightB":     ([0.06, 0.12, 0.18], 0.30, 1.6, 1.3, 0.8, 0.15, (-2.0, -9.35)),
    "G5_flightC":     ([0.08, 0.16, 0.24], 0.30, 1.6, 1.3, 0.8, 0.15, (-6.2, -9.35)),
}


def yaw_of(q):
    w, x, y, z = [float(v) for v in q]
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def model_summary():
    import harness_mj as H
    xml = H.scene_stairs_up(height=0.16, tread=0.30, n=4, first=1.3, width=1.6, mu=1.0)
    mn = mujoco.MjModel.from_xml_path(xml)
    sim = A.Sim(ROOT + "/flat/as2w_scene.xml")
    mf = sim.model
    print("=== MODEL DIFF: native F160 harness vs FSM world ===")
    for tag, m in (("native", mn), ("FSM", mf)):
        opt = m.opt
        # robot bodies only
        rb = [b for b in range(m.nbody) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "").startswith(("base_link", "JT128", "FL_", "FR_", "RL_", "RR_"))]
        mass = float(m.body_mass[rb].sum())
        print("[%s] dt=%.5f integ=%d cone=%d impratio=%.1f | robot_bodies=%d mass=%.3f | ngeom=%d nu=%d" % (
            tag, opt.timestep, opt.integrator, opt.cone, opt.impratio, len(rb), mass, m.ngeom, m.nu))
        for jn in ("FL_hip", "FL_thigh", "FL_calf", "FL_foot"):
            j = m.joint(jn).id
            print("   %-8s arm=%.3f damp=%.3f floss=%.3f range=[%.2f,%.2f]" % (
                jn, m.dof_armature[m.jnt_dofadr[j]], m.dof_damping[m.jnt_dofadr[j]],
                m.dof_frictionloss[m.jnt_dofadr[j]], m.jnt_range[j][0], m.jnt_range[j][1]))
        pfx = "a_" if tag == "native" else ""
        u = m.actuator(pfx + "FL_hip").id
        uf = m.actuator(pfx + "FL_foot").id
        print("   act FL_hip: trntype=%d biastype=%d gain0=%.2f bias=(%.1f,%.1f) ctrl=%s force=%s" % (
            m.actuator_trntype[u], m.actuator_biastype[u], m.actuator_gainprm[u, 0], m.actuator_biasprm[u, 1],
            m.actuator_biasprm[u, 2], np.round(m.actuator_ctrlrange[u], 2).tolist(), np.round(m.actuator_forcerange[u], 1).tolist()))
        print("   act FL_foot: trntype=%d biastype=%d gain0=%.2f bias=(%.1f,%.1f) ctrl=%s force=%s" % (
            m.actuator_trntype[uf], m.actuator_biastype[uf], m.actuator_gainprm[uf, 0], m.actuator_biasprm[uf, 1],
            m.actuator_biasprm[uf, 2], np.round(m.actuator_ctrlrange[uf], 2).tolist(), np.round(m.actuator_forcerange[uf], 1).tolist()))
        # robot geoms summary per body
        for bn in ("base_link", "FL_thigh", "FL_calf", "FL_foot"):
            bid = m.body(bn).id
            gs = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bid]
            print("   body %-9s geoms=%d: %s" % (bn, len(gs), [(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "", int(m.geom_type[g]),
                    np.round(m.geom_friction[g, 0], 2).tolist(), np.round(m.geom_solref[g], 3).tolist(),
                    int(m.geom_contype[g]), int(m.geom_conaffinity[g]), np.round(m.geom_size[g], 3).tolist()) for g in gs[:5]]))
        print("   ground/floor geoms: " + str([(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "", round(float(m.geom_friction[g, 0]), 2)) for g in range(m.ngeom)
              if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "") in ("floor", "ground", "tread_1", "real_step_1", "")][:6]))


def build_native_scene(name, risers, tread, width, first, platform_len, gap, mu=1.0):
    import harness_mj as H
    path = "/tmp/f160_native_%s.xml" % name
    tree, root, world = H._base_tree()
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05", pos="0 0 0",
                  friction="%f 0.005 0.0001" % mu, rgba="0.30 0.32 0.35 1", contype="1", conaffinity="1", solref="0.007 1")
    xk = first; hk = 0.0
    for k, dk in enumerate(risers):
        hk += dk
        H._box(world, "tread_%d" % (k + 1), xk + tread / 2, 0.0, hk / 2, tread, width, hk, mu=mu)
        xk += tread
    top_h = hk
    x0 = xk + gap
    H._box(world, "top_platform", x0 + platform_len / 2, 0.0, top_h / 2, platform_len, width, top_h, mu=mu, rgba="0.50 0.42 0.30 1")
    H._lights(world)
    H._patch_robot(root, mu)
    return H._write(tree, path)


def trot_stats(loads_hist, leg_z_hist=None):
    L = np.asarray(loads_hist)
    sw = L < 5.0
    frac = sw.mean(0)
    fl, fr, rl, rr = sw[:, 0], sw[:, 1], sw[:, 2], sw[:, 3]
    A_ = (fl | rr) & ~(fr | rl)
    B_ = (fr | rl) & ~(fl | rr)
    both = (fl | rr) & (fr | rl)
    return dict(swing=[round(float(x), 2) for x in frac], diagA=round(float(A_.mean()), 2), diagB=round(float(B_.mean()), 2),
                both=round(float(both.mean()), 2), swing_frames=int(sw.any(1).mean() * 100))


def native_run(gname, vx, secs=12.0):
    import harness_mj as H
    risers, tread, width, first, plen, gap, _ = GEOS[gname]
    path = build_native_scene(gname, risers, tread, width, first, plen, gap, mu=1.0)
    c = H.CONTRACTS["stair_r1_cmd1"]
    sim = H.StrictRunner(path, c)
    pol = H.ExpertPilot(sim, PKG + "/policy.onnx", c)
    sim.reset(x=first - 1.0, y=0.0, z=H.RESET_Z, yaw=0.0)
    pol.reset()
    for _ in range(30):
        o = pol.act((0.0, 0.0, 0.0)); pol.commit((0.0, 0.0, 0.0), o)
    top_h = sum(risers); last_x = first + (len(risers) - 1) * tread
    x_min = last_x - 0.15
    yaw_ref = 0.0; up_min = 1.0; tilt_max = 0.0; nsteps = int(round(secs / 0.02))
    succ = 0.0; top_t = None; fall_t = None; loads_hist = []; vs = []; sat = 0; n_sat = 0; xmax = -99; zmax = 0.0
    for k in range(nsteps):
        yaw = sim.yaw()
        wz = float(np.clip(1.0 * (yaw_ref - yaw), -0.6, 0.6))
        cmd = (vx, 0.0, wz)
        loads, *_ = sim.contact_scan()
        rec = pol.act(cmd); pol.commit(cmd, rec)
        loads_hist.append(loads.copy())
        p = sim.root_xyz(); grav = sim.parts()[1]; up = float(-grav[2])
        tilt = sim.tilt_deg(); up_min = min(up_min, up); tilt_max = max(tilt_max, tilt)
        xmax = max(xmax, float(p[0])); zmax = max(zmax, float(p[2]))
        vs.append(float(sim.vel_body()[0]))
        sat += int(np.sum(np.abs(rec["a"][12:16]) >= WHEEL_CAP - 1e-5)); n_sat += 4
        wp = sim.wheel_pos()
        top_ok = all(wp[l][2] > top_h + WHEEL_R - 0.05 and wp[l][0] > x_min for l in ("FL", "FR", "RL", "RR"))
        succ = succ + 0.02 if top_ok else 0.0
        if succ >= 0.30 - 1e-9 and top_t is None:
            top_t = (k + 1) * 0.02
        if fall_t is None and (up < 0.45):
            fall_t = (k + 1) * 0.02
        if top_t is not None or fall_t is not None or k >= nsteps - 1:
            break
    ts = trot_stats(loads_hist)
    ok = top_t is not None and fall_t is None
    print("%-16s native vx=%.2f %-4s top_t=%s fall_t=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f tilt_max=%.1f vx_med=%+.2f sat=%.2f xmax=%+.2f | swing=%s diagA=%.2f diagB=%.2f both=%.2f" % (
        gname, vx, "TOP" if ok else "FAIL", top_t and round(top_t, 2), fall_t and round(fall_t, 2),
        p[0], p[1], p[2], up_min, tilt_max, np.median(vs), sat / max(1, n_sat), xmax,
        ts["swing"], ts["diagA"], ts["diagB"], ts["both"]), flush=True)
    return dict(ok=ok, top_t=top_t, fall_t=fall_t, up_min=up_min, tilt=tilt_max, xmax=xmax, **ts)


def wheel_loads_fsm(sim, wb):
    m, d = sim.model, sim.data
    names = ["base_link", "JT128"] + ["%s_%s" % (leg, p) for leg in ("FL", "FR", "RL", "RR") for p in ("hip", "thigh", "calf", "foot")]
    robot_bodies = set()
    for n in names:
        try:
            robot_bodies.add(int(m.body(n).id))
        except Exception:
            pass
    loads = np.zeros(4)
    for c in range(d.ncon):
        con = d.contact[c]
        b1 = int(m.geom_bodyid[con.geom1]); b2 = int(m.geom_bodyid[con.geom2])
        f = float(d.efc_force[con.efc_address]) if con.efc_address >= 0 else 0.0
        if b1 in wb and b2 not in robot_bodies:
            loads[wb[b1]] += f
        elif b2 in wb and b1 not in robot_bodies:
            loads[wb[b2]] += f
    return loads


def fsm_run(gname, vx, secs=12.0, temp_xml=None):
    """FSM world, F160 protocol (settle 30, vx, heading hold), no FS pre-steps."""
    risers, tread, width, first, plen, gap, fsm_geo = GEOS[gname]
    scene = ROOT + "/flat/as2w_scene.xml"
    if gname == "G0_native_base":
        scene = temp_xml
        y0 = -9.5; x_first = -4.0
    else:
        y0, x_first = fsm_geo
    sim = A.Sim(scene, base_z=0.45593)
    m, d = sim.model, sim.data
    for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot"):
        m.actuator_ctrlrange[m.actuator(nm).id] = [-12.0, 12.0]
    sim.set_gains(np.array([55.0] * 12 + [0.0] * 4), np.array([2.0] * 12 + [2.0] * 4))
    wb = {int(m.body(nm).id): i for i, nm in enumerate(("FL_foot", "FR_foot", "RL_foot", "RR_foot"))}
    d.qpos[:3] = [x_first - 1.0, y0, 0.45593]; d.qpos[3:7] = [1, 0, 0, 0]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(m, d)
    pol = F160StairPolicy(POLICY)
    top_h = sum(risers); x_min = x_first + (len(risers) - 1) * tread - 0.15
    yaw_ref = yaw_of(d.qpos[3:7]); up_min = 1.0; tilt_max = 0.0; nsteps = int(round(secs / 0.02))
    succ = 0.0; top_t = None; fall_t = None; loads_hist = []; vs = []; sat = 0; n_sat = 0; xmax = -99
    for k in range(nsteps):
        q = sim.q16(); dq = sim.dq16()
        if k < 30:
            c = (0.0, 0.0, 0.0)
        else:
            wz = float(np.clip(1.0 * (yaw_ref - yaw_of(d.qpos[3:7])), -0.6, 0.6))
            c = (vx, 0.0, wz)
        loads = wheel_loads_fsm(sim, wb)
        rec = pol.act(sim.angvel_b(), sim.gravity_b(), c, q, dq, loads)
        sim.apply(np.concatenate([rec["q_target"], rec["wheel_target"]])); sim.step()
        loads_hist.append(loads.copy())
        p = sim.base_pos(); up = float(sim.upright()); tilt = float(np.degrees(np.arccos(np.clip(-sim.gravity_b()[2], -1.0, 1.0))))
        up_min = min(up_min, up); tilt_max = max(tilt_max, tilt); xmax = max(xmax, float(p[0]))
        vs.append(float(d.qvel[0])); sat += int(np.sum(np.abs(rec["applied"][12:16]) >= WHEEL_CAP - 1e-5)); n_sat += 4
        if k >= 30:
            top_ok = all(d.xpos[bid][2] > top_h + WHEEL_R - 0.05 and d.xpos[bid][0] > x_min for bid in wb)
            succ = succ + 0.02 if top_ok else 0.0
            if succ >= 0.30 - 1e-9 and top_t is None:
                top_t = (k + 1) * 0.02
            if fall_t is None and up < 0.45:
                fall_t = (k + 1) * 0.02
            if top_t is not None or fall_t is not None:
                break
    ts = trot_stats(loads_hist[30:])
    ok = top_t is not None and fall_t is None
    print("%-16s FSM    vx=%.2f %-4s top_t=%s fall_t=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f tilt_max=%.1f vx_med=%+.2f sat=%.2f xmax=%+.2f | swing=%s diagA=%.2f diagB=%.2f both=%.2f" % (
        gname, vx, "TOP" if ok else "FAIL", top_t and round(top_t, 2), fall_t and round(fall_t, 2),
        p[0], p[1], p[2], up_min, tilt_max, np.median(vs), sat / max(1, n_sat), xmax,
        ts["swing"], ts["diagA"], ts["diagB"], ts["both"]), flush=True)
    return dict(ok=ok, top_t=top_t, fall_t=fall_t, up_min=up_min, tilt=tilt_max, xmax=xmax, **ts)


def make_fsm_g0_scene():
    """FSM world + uniform G0 stairs (4x0.16, tread 0.30, width 1.6, first -4.0, platform 3.0) at y=-9.5."""
    import xml.etree.ElementTree as ET
    src = ROOT + "/flat/as2w_scene.xml"
    txt = open(src, encoding="utf-8").read()
    parts = []
    xk = -4.0; hk = 0.0
    for i, dk in enumerate([0.16] * 4):
        hk += dk
        parts.append('<geom name="g0_step%d" type="box" pos="%.4f -9.5 %.4f" size="0.15 0.8 %.4f" friction="1 0.005 0.0001" condim="4" solref="0.007 1"/>' % (i + 1, xk + 0.15, hk / 2, hk / 2))
        xk += 0.30
    parts.append('<geom name="g0_platform" type="box" pos="%.4f -9.5 0.32" size="1.5 0.8 0.32" friction="1 0.005 0.0001" condim="4" solref="0.007 1"/>' % (xk + 1.5))
    out = txt.replace('</worldbody>', '\n'.join(parts) + '\n</worldbody>', 1)
    path = ROOT + "/flat/_tmp_g0_scene.xml"
    open(path, "w", encoding="utf-8", newline="\n").write(out)
    return path


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if which in ("all", "models"):
        model_summary()
    if which in ("all", "native"):
        print("=== NATIVE F160 harness plant, F160 protocol (vx=0.32 & 0.45) ===")
        for g in GEOS:
            for vx in (0.32, 0.45):
                native_run(g, vx)
    if which in ("all", "fsm"):
        print("=== FSM world plant, same F160 protocol (vx=0.32 & 0.45) ===")
        g0 = make_fsm_g0_scene()
        for g in GEOS:
            for vx in (0.32, 0.45):
                fsm_run(g, vx, temp_xml=g0)
