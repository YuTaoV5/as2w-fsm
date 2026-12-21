import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
import harness_mj as H
f = U.UnifiedFSM(lane="flat", model="v449")
sim = f.sim
for _ in range(10):
    f.step(np.zeros(3))
m, d = sim.model, sim.data
print("ncon", d.ncon, "nefc", d.nefc)
print("HARNESS contact_scan:", np.round(H.StrictRunner.contact_scan(sim)[0], 1), "sum", round(float(H.StrictRunner.contact_scan(sim)[0].sum()), 1))
print("OUR contact_scan    :", np.round(sim.contact_scan()[0], 1), "sum", round(float(sim.contact_scan()[0].sum()), 1))
print("names:", [(i, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i)) for i in range(0, 12)])
tot = 0.0
for c in range(d.ncon):
    con = d.contact[c]
    b1 = int(m.geom_bodyid[con.geom1]); b2 = int(m.geom_bodyid[con.geom2])
    g1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, con.geom1); g2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, con.geom2)
    addr = con.efc_address
    fv = float(d.efc_force[addr]) if addr >= 0 else 0.0
    tot += fv
    if c < 30:
        print(c, "b", b1, b2, "g", g1, g2, "addr", addr, "efc_force", round(fv, 1), "dim", con.dim, "friction", np.round(con.friction[:3], 2))
print("sum efc_force[addr]", round(tot, 1))
# use mj_contactForce for first contacts
for c in range(min(d.ncon, 14)):
    con = d.contact[c]
    res = np.zeros(6); mujoco.mj_contactForce(m, d, c, res)
    print(c, "mj_contactForce", np.round(res[:3], 1), "efc", round(float(d.efc_force[con.efc_address]), 1) if con.efc_address >= 0 else None)
