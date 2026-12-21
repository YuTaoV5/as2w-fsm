"""Sweep key-v F160 (native plant profile, FWD_VX=0.60) timings on all flights."""
import sys
import numpy as np
sys.path.insert(0, "/home/robot/as2w_fsm"); sys.path.insert(0, "/home/robot/as2w_fsm/tests")
import test_unified_models as T


def key_run(x0, y0, yaw_deg, drive, secs, fwd=0.60):
    sim, skills, fsm = T.build(f160=True)
    skills["F160WALK"].FWD_VX = fwd
    T.place(sim, x0, y0, np.deg2rad(yaw_deg))
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    seen = set(); ups = []
    for i in range(int(round(secs / 0.02))):
        t = (i + 1) * 0.02
        if abs(t - 0.02) < 1e-9:
            fsm.request("F160WALK")
        cmd = np.array([1.2, 0.0, 0.0]) if t < drive - 1e-9 else np.zeros(3)
        if abs(t - drive) < 0.011:
            fsm.request("FACTORY_STAND")
        out = fsm.step(cmd); sim.apply(out); sim.step()
        seen.add(fsm.name); ups.append(float(sim.upright()))
    p = sim.base_pos()
    return dict(end=(float(p[0]), float(p[1]), float(p[2])), state=fsm.name, up_min=min(ups), up_end=float(sim.upright()))


def show(nm, x0, y0, yaw, drives):
    for d in drives:
        r = key_run(x0, y0, yaw, d, d + 2.6, 0.60)
        print("%-12s yaw%+.0f d=%.2f -> %-14s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (
            nm, yaw, d, r["state"], *r["end"], r["up_min"], r["up_end"]))


if __name__ == "__main__":
    show("lab", -0.3, -3.0, 0.0, (4.2, 4.3, 4.4, 4.5, 4.6, 4.7, 4.8))
    show("lab", -0.3, -3.0, 10.0, (4.2, 4.3, 4.4, 4.5, 4.6, 4.7))
    show("lab", -0.3, -3.0, -10.0, (4.2, 4.3, 4.4, 4.5, 4.6, 4.7))
    show("wide", 1.2, -10.2, 0.0, (8.4, 8.6, 8.8, 9.0, 9.2))
    show("wide", 1.2, -10.2, 10.0, (8.6, 8.8, 9.0, 9.2))
    show("long", -5.5, -5.2, 0.0, (5.0, 5.4, 5.8, 6.0, 6.2, 6.4, 6.6))
    show("long", -5.5, -5.2, 10.0, (5.0, 5.4, 5.8, 6.0, 6.2, 6.4, 6.6))
    show("long", -5.5, -5.2, -10.0, (5.0, 5.4, 5.8, 6.0, 6.2, 6.4, 6.6))
    show("flightB", -10.65, -2.0, 0.0, (6.6, 6.8, 7.0, 7.2, 7.4))
    for x0 in (-10.65, -10.5, -10.35, -10.2):
        show("flightC x0=%.2f" % x0, x0, -6.2, 0.0, (5.8, 6.0, 6.2, 6.4, 6.6, 6.8, 7.0))
