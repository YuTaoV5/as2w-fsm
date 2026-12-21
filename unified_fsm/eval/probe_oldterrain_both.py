"""Probe v449 + F160 on the legacy-terrain F160-native world (new unified FSM v2)."""
import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
import harness_mj as H
from world import LANES, TOPS

fsm0 = U.UnifiedFSM(lane="flat", model="v449")
m = fsm0.sim.model
print("=== plant ===", "dt=%.5f integ=%d cone=%d impr=%.1f" % (m.opt.timestep, m.opt.integrator, m.opt.cone, m.opt.impratio))
names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
rb = [b for b, n in enumerate(names) if n == "base_link" or n.startswith(("FL_", "FR_", "RL_", "RR_"))]
print("mass=%.3f robot_bodies=%d ngeom=%d nbody=%d" % (float(m.body_mass[rb].sum()), len(rb), m.ngeom, m.nbody))
print("terrain bodies:", [n for n in names if n in ("lab_stairs", "stair_flights", "wide_stair", "long_stair", "cones", "gravel", "bounds")])
for lane in ("flat", "lab"):
    f = U.UnifiedFSM(lane=lane); loads, *_ = f.sim.contact_scan(); print("loads @%s: %s sum=%.1f N" % (lane, np.round(loads, 1).tolist(), float(loads.sum())))
del fsm0


def run_v449(lane, cmd, secs=4.0, yaw=None, x0=None, y0=None, z0=None):
    f = U.UnifiedFSM(lane=lane, model="v449")
    if x0 is not None or yaw is not None:
        g = LANES[lane]; yy = math.radians(g.get("yaw", 0.0) if yaw is None else yaw)
        f.sim.reset(x=g["x0"] if x0 is None else x0, y=g["y0"] if y0 is None else y0, z=H.RESET_Z if z0 is None else z0, yaw=yy)
        d = f.sim.data; d.ctrl[:] = 0; d.qacc[:] = 0; d.qacc_warmstart[:] = 0; d.time = 0; d.qfrc_applied[:] = 0; d.xfrc_applied[:] = 0; mujoco.mj_forward(f.sim.model, d)
        f.v449.reset(); f.f160.reset(); f.state = "READY"
    f.request("v449")
    ups = []; p0 = f.sim.root_xyz().copy(); y0v = f.sim.yaw()
    for _ in range(int(round(secs / 0.02))):
        tel = f.step(np.asarray(cmd, float)); ups.append(tel["upright"])
    p = f.sim.root_xyz(); vb = f.sim.vel_body()
    print("v449 %-8s cmd=(%+.2f,%+.2f,%+.2f) %.1fs -> end=(%+.2f,%+.2f,%.2f) dx=%+.2f dy=%+.2f dyaw=%+.2f vx=%+.2f vy=%+.2f | up_min=%.2f up_end=%.2f state=%s" % (
        lane, cmd[0], cmd[1], cmd[2], secs, p[0], p[1], p[2], p[0] - p0[0], p[1] - p0[1], f.sim.yaw() - y0v, vb[0], vb[1], min(ups), ups[-1], f.state), flush=True)
    return f


print("=== v449 on legacy terrain (F160 plant) ===")
for cmd, secs in (((0.6, 0, 0), 3.0), ((1.2, 0, 0), 3.0), ((0.0, 0, 0), 2.0), ((-0.4, 0, 0), 3.0), ((0.0, 0.3, 0), 3.0), ((0.0, 0, 0.5), 3.0), ((0.8, 0, 0.4), 3.0)):
    run_v449("flat", cmd, secs)
print("--- zero hold after walking: walk 1.5s then zero 2.5s ---")
f = U.UnifiedFSM(lane="flat", model="v449"); f.request("v449")
for _ in range(75): f.step((0.8, 0, 0))
x1 = float(f.sim.root_xyz()[0])
for _ in range(125): f.step(np.zeros(3))
x2 = float(f.sim.root_xyz()[0]); print("zero hold: x moved in 2.5s = %+.3f m | state=%s up=%.2f" % (x2 - x1, f.state, float(-f.sim.parts()[1][2])), flush=True)
print("--- spawn forward over sand (6s, 0.6) / reverse onto mud (4s, -0.6) ---")
run_v449("spawn", (0.6, 0, 0), 6.0)
run_v449("spawn", (-0.6, 0, 0), 4.0)
print("--- stairs: v449 raw W=1.2, 10-12 s (no assist) ---")
for lane, secs in (("lab", 12.0), ("wide", 13.0), ("long", 11.0), ("flightB", 12.0), ("flightC", 12.0), ("stones", 8.0)):
    run_v449(lane, (1.2, 0, 0), secs)
print("--- v449 descending: lab start on top platform facing -x (x=2.4,y=-3,yaw=180) ---")
# robot base z at lab top = 0.60 + RESET_Z
run_v449("lab", (1.2, 0, 0), 4.0, yaw=math.pi, x0=2.4, y0=-3.0, z0=0.60 + H.RESET_Z)

print("=== F160 on legacy terrain (F160 plant; contact_scan override) ===")
for lane in ("lab", "wide", "long", "flightB", "flightC", "stones"):
    for yaw in (0.0, 10.0, -10.0) if lane == "lab" else (0.0,):
        f = U.UnifiedFSM(lane=lane, model="f160")
        if yaw != 0.0:
            f.reset_lane(lane, yaw_deg=yaw)
        f.request("F160WALK")
        top = TOPS.get(lane); up_min = 1.0; top_t = None; fall = None; xmax = -99; zmax = 0.0; succ = 0.0
        for k in range(int(10.0 / 0.02)):
            tel = f.step((1.2, 0, 0)); up_min = min(up_min, tel["upright"]); xmax = max(xmax, tel["x"]); zmax = max(zmax, tel["z"])
            if top and lane != "stones":
                wp = f.sim.wheel_pos()
                ok = all(wp[l][2] > top["top_h"] + H.WHEEL_R - 0.05 and wp[l][0] > top["x_min"] for l in ("FL", "FR", "RL", "RR"))
                succ = succ + 0.02 if ok else 0.0
                if succ >= 0.30 - 1e-9 and top_t is None:
                    top_t = (k + 1) * 0.02
            if tel["upright"] < 0.45 and fall is None:
                fall = (k + 1) * 0.02; break
        p = f.sim.root_xyz()
        print("F160 %-8s yaw%+3.0f -> top_t=%s fall=%s xmax=%+.2f zmax=%.2f up_min=%.2f end=(%+.2f,%+.2f,%.2f) state=%s" % (
            lane, yaw, top_t and round(top_t, 2), fall and round(fall, 2), xmax, zmax, up_min, p[0], p[1], p[2], f.state), flush=True)
