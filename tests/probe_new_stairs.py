"""Validate the 2026-12-18 new stairs (wide-tread + long) + P3-expert standalone probe.

    cd <repo-root> && python tests/probe_new_stairs.py

The P3 stair expert is NOT wired into the FSM (package archived under policies/p3_stair_*);
the probe only shows that the new flights are inside its training envelope (climbable).
"""
import os as _os
import sys
import numpy as np
import mujoco

ROOT = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, _os.path.join(ROOT, "tools"))
import as2w_fsm as A


def yaw_of(q):
    w, x, y, z = [float(v) for v in q]
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def aabb_check():
    m = mujoco.MjModel.from_xml_path(f"{ROOT}/flat/as2w_scene.xml")
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
    new = [g for g, n in enumerate(names) if n.startswith(("wide_stair", "long_stair"))]
    print("new geoms:", len(new), "| total geoms:", m.ngeom)

    def exact_aabb(g):
        p = d.geom_xpos[g]
        R = d.geom_xmat[g].reshape(3, 3)
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            gs = m.geom_size[g]
            c = np.array([[a * gs[0], b * gs[1], c * gs[2]]
                          for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]) @ R.T + p
            return c.min(0), c.max(0)
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mid = int(m.geom_dataid[g])
            adr = int(m.mesh_vertadr[mid]); n = int(m.mesh_vertnum[mid])
            v = m.mesh_vert[adr:adr + n]
            c = v @ R.T + p
            return c.min(0), c.max(0)
        r = float(m.geom_rbound[g])
        return p - r, p + r

    print("--- new stair geoms: exact AABB (top z / x-range / y-range) ---")
    for g in new:
        lo, hi = exact_aabb(g)
        print(f"  {names[g]:<22} top={hi[2]:.3f} x=[{lo[0]:+.2f},{hi[0]:+.2f}] y=[{lo[1]:+.2f},{hi[1]:+.2f}]")
    bad = []
    for g in new:
        a0, a1 = exact_aabb(g)
        for h in range(m.ngeom):
            hn = names[h]
            if h == g or hn == "ground" or hn.startswith("wide_stair") or hn.startswith("long_stair"):
                continue
            b0, b1 = exact_aabb(h)
            if np.all(a0 < b1 - 1e-6) and np.all(b0 < a1 - 1e-6):
                bad.append((names[g], hn or "(unnamed)"))
    print("AABB overlaps with other geoms (exact for boxes & meshes; rbound for spheres/cones):",
          bad[:12] if bad else "none")
    print("neighbour clearance: wide_stair y in [-11.20,-9.20] (flip pad y=-8.0; south wall inner y=-11.44); "
          "obstacle strip y>=-8.50, x 9.0..10.4 -> gap 0.70 m; long_stair x>=-4.20 vs flightC ramp end x=-5.50 -> gap 1.30 m")


def p3_probe(label, x0, y0, yaw, kind, settle=30, secs=22.0, vx=0.32):
    from p3_stair_policy import P3StairPolicy, wrap_pi
    sim = A.Sim(f"{ROOT}/flat/as2w_scene.xml", base_z=0.45)
    d = sim.data
    d.qpos[:3] = [x0, y0, 0.45]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)
    sim.set_gains(np.array([55.0] * 12 + [0.0] * 4), np.array([2.0] * 12 + [2.0] * 4))
    pol = P3StairPolicy(f"{ROOT}/policies/p3_stair_u11a_m40/policy.onnx", label="u11a", settle_steps=settle, command_vx=vx)
    pol.reset(yaw_ref=0.0)
    up_min = 1.0; zmax = 0.0; ys = []; top_t = None; fall_t = None
    for k in range(int(round(secs / 0.02))):
        q = sim.q16(); dq = sim.dq16(); gyro = sim.angvel_b(); grav = sim.gravity_b()
        yaw_now = yaw_of(d.qpos[3:7]); p = sim.base_pos()
        if pol.settle_left > 0:
            vx_use = 0.0; wz_use = 0.0; pol.settle_left -= 1
        else:
            vx_use = pol.command_vx; wz_use = 0.0
        e_yaw = float(np.clip(wrap_pi(pol.yaw_ref - yaw_now), -1.0, 1.0))
        obs = pol.make_obs(gyro, grav, np.array([vx_use, e_yaw, wz_use], float), q, dq)
        net = pol.act(obs)
        target, a = pol.decode(net, q, dq, pol.swing_proxy())
        sim.apply(target); sim.step()
        p = sim.base_pos(); up = float(sim.upright())
        up_min = min(up_min, up); zmax = max(zmax, float(p[2])); ys.append(float(p[1]))
        if kind == "wide":
            hit = p[0] >= 6.00 and p[2] >= 1.15 and abs(p[1] + 10.2) <= 1.1
        else:
            hit = p[0] >= -1.75 and p[2] >= 1.72 and abs(p[1] + 5.2) <= 0.9
        if hit and top_t is None:
            top_t = (k + 1) * 0.02
        if up < 0.45 and fall_t is None:
            fall_t = (k + 1) * 0.02
        if top_t is not None or fall_t is not None:
            break
    p = sim.base_pos()
    ok = top_t is not None and fall_t is None
    print(f"{label:<28} {'TOP ' if ok else 'FAIL'} t_top={top_t and round(top_t, 2)} fall={fall_t and round(fall_t, 2)} "
          f"end=({p[0]:+.2f},{p[1]:+.2f},{p[2]:.2f}) up_min={up_min:.2f} zmax={zmax:.2f} y=[{min(ys):+.2f},{max(ys):+.2f}]")


if __name__ == "__main__":
    aabb_check()
    print("--- P3 stair expert probe (NOT wired into FSM; package policy standalone) ---")
    for x0 in (1.5, 2.0, 2.2):
        p3_probe(f"wide_stair x0={x0}", x0, -10.2, 0.0, "wide")
    for x0 in (-5.2, -4.7, -4.4):
        p3_probe(f"long_stair x0={x0}", x0, -5.2, 0.0, "long")
