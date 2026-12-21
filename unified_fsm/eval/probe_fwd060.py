"""Test FSM-default plant + full-W=0.60 (and native-plant + 0.60) key-v timings, incl. flightC."""
import sys
import numpy as np
sys.path.insert(0, "/home/robot/as2w_fsm"); sys.path.insert(0, "/home/robot/as2w_fsm/tests")
import test_unified_models as T


def key_run(x0, y0, yaw_deg, drive, secs, fwd=0.60, plant="fsm"):
    sim, skills, fsm = T.build(f160=True)
    skills["F160WALK"].FWD_VX = fwd
    if plant == "fsm":
        fsm.F160_PLANT = fsm.FSM_PLANT   # override to FSM default plant
    T.place(sim, x0, y0, np.deg2rad(yaw_deg))
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    seen = set(); ups = []; xs = []; zs = []
    for i in range(int(round(secs / 0.02))):
        t = (i + 1) * 0.02
        if abs(t - 0.02) < 1e-9:
            fsm.request("F160WALK")
        cmd = np.array([1.2, 0.0, 0.0]) if t < drive - 1e-9 else np.zeros(3)
        if abs(t - drive) < 0.011:
            fsm.request("FACTORY_STAND")
        out = fsm.step(cmd); sim.apply(out); sim.step()
        seen.add(fsm.name); ups.append(float(sim.upright())); p = sim.base_pos(); xs.append(float(p[0])); zs.append(float(p[2]))
    p = sim.base_pos()
    return dict(end=(float(p[0]), float(p[1]), float(p[2])), state=fsm.name, up_min=min(ups), up_end=float(sim.upright()), xmax=max(xs), zmax=max(zs), seen=seen)


if __name__ == "__main__":
    for plant in ("fsm", "native"):
        print("=== plant=%s FWD_VX=0.60 ===" % plant)
        for lab_yaw in (0.0, 10.0, -10.0):
            for drive in (4.4, 4.6):
                r = key_run(-0.3, -3.0, lab_yaw, drive, drive + 2.6, 0.60, plant)
                print("lab yaw%+.0f d=%.1f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (lab_yaw, drive, r["state"], *r["end"], r["up_min"], r["up_end"]))
        for x0, y0, yaw, drives, nm in ((1.2, -10.2, 0.0, (8.8, 9.0), "wide"), (1.2, -10.2, 10.0, (8.9, 9.1), "wide+10"),
                                        (-5.5, -5.2, 0.0, (6.6, 6.8), "long"), (-5.5, -5.2, 10.0, (6.7, 6.9), "long+10"),
                                        (-10.65, -2.0, 0.0, (6.8, 7.0), "flightB")):
            for d in drives:
                r = key_run(x0, y0, yaw, d, d + 2.6, 0.60, plant)
                print("%s d=%.1f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (nm, d, r["state"], *r["end"], r["up_min"], r["up_end"]))
        for x0 in (-10.65, -10.5, -10.35, -10.2):
            for d in (6.0, 6.2, 6.4, 6.6, 6.8):
                r = key_run(x0, -6.2, 0.0, d, d + 2.4, 0.60, plant)
                print("C x0=%.2f d=%.1f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (x0, d, r["state"], *r["end"], r["up_min"], r["up_end"]))
