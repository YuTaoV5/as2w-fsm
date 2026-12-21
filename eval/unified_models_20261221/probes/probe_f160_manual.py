"""Probe: v453 F160 as a stick-driven unified walker model in the FSM MuJoCo world.

No scene recognition / approach alignment / top detection: command = stick (vx, vy, wz)
+ body-observable heading hold relative to the yaw at model entry (F160 eval protocol:
30 zero-command settle, then vx + wz=clip(1.0*(yaw_ref-yaw), +-0.6); stick wz adds and
moves yaw_ref).  Tests flat: zero/hold/forward/reverse/strafe/turn; stairs: manual drive;
F160 then zero-command at top (does it stop/hold?).
"""
import sys, os
sys.path.insert(0, "/home/robot/as2w_fsm")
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


def run(label, x0, y0, yaw=0.0, plan=(), secs=6.0, top_h=None, x_min=None, ramp_x=None, yc=None, half=None,
        settle=30, wz_hold=True):
    """plan: list of (t_start, (vx, vy, wz)) stick command; before first -> zero."""
    sim = A.Sim(ROOT + "/flat/as2w_scene.xml", base_z=0.45593)
    m, d = sim.model, sim.data
    for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot"):
        m.actuator_ctrlrange[m.actuator(nm).id] = [-12.0, 12.0]
    sim.set_gains(np.array([55.0] * 12 + [0.0] * 4), np.array([2.0] * 12 + [2.0] * 4))
    d.qpos[:3] = [x0, y0, 0.45593]; d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(m, d)
    wb = {int(m.body(nm).id): i for i, nm in enumerate(("FL_foot", "FR_foot", "RL_foot", "RR_foot"))}
    pol = F160StairPolicy(POLICY)
    heading_ref = float(yaw)
    tilt_max = 0.0; up_min = 1.0; vx_hist = []; xmax = x0; ymin = y0; ymax = y0; zmax = 0.0
    sat = 0; n_sat = 0; fall_t = None; top_t = None; top_run = 0.0; zero_t_run = 0.0
    for k in range(int(round(secs / 0.02))):
        t = k * 0.02
        st = (0.0, 0.0, 0.0)
        for ts, c in plan:
            if t >= ts - 1e-9:
                st = c
        vx, vy, wz = st
        q = sim.q16(); dq = sim.dq16()
        if k < settle:
            c = (0.0, 0.0, 0.0)
        else:
            ref = heading_ref + 0.02 * wz          # user yaw command moves the reference heading
            hold = float(np.clip(1.0 * (ref - yaw_of(d.qpos[3:7])), -0.6, 0.6)) if wz_hold else 0.0
            c = (float(vx), float(vy), float(np.clip(wz + hold, -0.6, 0.6)))
        rec = pol.act(sim.angvel_b(), sim.gravity_b(), c, q, dq, wheel_loads(sim, wb))
        sim.apply(np.concatenate([rec["q_target"], rec["wheel_target"]])); sim.step()
        if wz_hold and k >= settle:
            heading_ref += 0.02 * wz
        p = d.qpos[:3]
        tilt = float(np.degrees(np.arccos(np.clip(-sim.gravity_b()[2], -1.0, 1.0))))
        tilt_max = max(tilt_max, tilt); up_min = min(up_min, float(sim.upright()))
        xmax = max(xmax, float(p[0])); ymin = min(ymin, float(p[1])); ymax = max(ymax, float(p[1])); zmax = max(zmax, float(p[2]))
        if k >= settle:
            vx_hist.append(float(d.qvel[0]))
            sat += int(np.sum(np.abs(rec["applied"][12:16]) >= WHEEL_CAP - 1e-5)); n_sat += 4
        if up_min < 0.45 and fall_t is None:
            fall_t = t
            break
        if top_h is not None:
            top_ok = all(d.xpos[bid][2] > top_h + WHEEL_R - 0.05 and d.xpos[bid][0] > x_min for bid in wb)
            if top_ok:
                top_run += 0.02
                if top_t is None and top_run >= 0.30 - 1e-9:
                    top_t = t
            else:
                top_run = 0.0
        if ramp_x is not None and float(p[0]) > ramp_x + 0.6:
            break
    p = d.qpos[:3]
    vx_arr = np.asarray(vx_hist) if vx_hist else np.zeros(1)
    tail = ("end=(%+.2f,%+.2f,%.2f) up_min=%.2f tilt_max=%.1f vx_med=%+.2f vx_last=%.2f sat=%.2f xmax=%+.2f y=[%+.2f,%+.2f] zmax=%.2f"
            % (p[0], p[1], p[2], up_min, tilt_max, np.median(vx_arr), vx_arr[-1], sat / max(1, n_sat), xmax, ymin, ymax, zmax))
    extra = ""
    if top_h is not None:
        extra = " TOP=%s top_t=%s" % (top_t is not None, top_t and round(top_t, 2))
    print("%-46s %s%s" % (label, tail, extra), flush=True)
    return dict(top_t=top_t, fall_t=fall_t, end=p, up_min=up_min, tilt=tilt_max, vx_med=float(np.median(vx_arr)))


if __name__ == "__main__":
    print("=== FLAT: zero / forward speed sweep / reverse / strafe / turn (no stairs in corridor) ===")
    run("flat zero hold 5s @ (4.8,-8.0)", 4.8, -8.0, plan=[], secs=5.0)
    for vx in (0.30, 0.45, 0.60, 0.80, 1.00, 1.20):
        run("flat fwd vx=%.2f 2.5s" % vx, 4.8, -8.0, plan=[(0.0, (vx, 0, 0))], secs=2.5 + 0.6)
    for vx in (-0.30, -0.60):
        run("flat rev vx=%.2f 2.5s" % vx, 8.0, -8.0, plan=[(0.0, (vx, 0, 0))], secs=2.5 + 0.6)
    for vy in (0.20, -0.20):
        run("flat strafe vy=%+.2f 2.0s" % vy, 6.0, -8.0, plan=[(0.0, (0.0, vy, 0))], secs=2.0 + 0.6)
    for wz in (0.30, -0.30, 0.60):
        run("flat turn wz=%+.2f 2.0s" % wz, 6.0, -8.0, plan=[(0.0, (0.0, 0, wz))], secs=2.0 + 0.6)
    run("flat fwd 0.45 1.5s then zero 2.5s", 4.8, -8.0, plan=[(0.0, (0.45, 0, 0)), (1.5, (0, 0, 0))], secs=4.0 + 0.6)
    print("=== STAIRS: manual stick vx sweep, heading hold from entry yaw (no approach assist) ===")
    for vx in (0.45, 0.60, 0.80, 1.20):
        run("lab x0=-0.3 vx=%.2f" % vx, -0.3, -3.0, plan=[(0.0, (vx, 0, 0))], secs=8.0,
            top_h=0.60, x_min=1.75, ramp_x=2.6)
    for vx in (0.45, 0.60, 0.80):
        run("wide x0=1.2 vx=%.2f" % vx, 1.2, -10.2, plan=[(0.0, (vx, 0, 0))], secs=12.0,
            top_h=0.80, x_min=5.15, ramp_x=6.8)
    for vx in (0.45, 0.60, 0.80):
        run("long x0=-5.5 vx=%.2f" % vx, -5.5, -5.2, plan=[(0.0, (vx, 0, 0))], secs=9.0,
            top_h=1.35, x_min=-1.95, ramp_x=-0.7)
    for vx in (0.45, 0.60):
        run("flightB x0=-10.65 vx=%.2f" % vx, -10.65, -2.0, plan=[(0.0, (vx, 0, 0))], secs=8.0,
            top_h=0.24, x_min=-8.90, ramp_x=-7.5)
        run("flightC x0=-10.35 vx=%.2f" % vx, -10.35, -6.2, plan=[(0.0, (vx, 0, 0))], secs=8.0,
            top_h=0.32, x_min=-8.90, ramp_x=-7.5)
    print("=== STAIRS: release at top / stop on plateau (vx=0.45, zero cmd after top+0.4s) ===")
    for name, x0, y0, th, xm, rx, dsec in (("lab", -0.3, -3.0, 0.60, 1.75, 2.6, 4.5), ("wide", 1.2, -10.2, 0.80, 5.15, 6.8, 9.5),
                                           ("long", -5.5, -5.2, 1.35, -1.95, -0.7, 6.5), ("flightB", -10.65, -2.0, 0.24, -8.90, -7.5, 7.0)):
        run("%s vx=0.45 %.1fs then zero 3.5s" % (name, dsec), x0, y0, plan=[(0.0, (0.45, 0, 0)), (dsec, (0, 0, 0))], secs=dsec + 4.0,
            top_h=th, x_min=xm, ramp_x=rx)
    print("=== STAIRS: yaw offset / lateral offset, manual (no approach alignment) ===")
    for deg in (10, -10, 20, -20):
        run("lab x0=-0.3 yaw=%+d vx=0.45" % deg, -0.3, -3.0, yaw=np.deg2rad(deg), plan=[(0.0, (0.45, 0, 0))], secs=9.0,
            top_h=0.60, x_min=1.75, ramp_x=2.6)
    for deg in (10, -10):
        run("wide x0=1.2 yaw=%+d vx=0.45" % deg, 1.2, -10.2, yaw=np.deg2rad(deg), plan=[(0.0, (0.45, 0, 0))], secs=13.0,
            top_h=0.80, x_min=5.15, ramp_x=6.8)
        run("long x0=-5.5 yaw=%+d vx=0.45" % deg, -5.5, -5.2, yaw=np.deg2rad(deg), plan=[(0.0, (0.45, 0, 0))], secs=10.0,
            top_h=1.35, x_min=-1.95, ramp_x=-0.7)
