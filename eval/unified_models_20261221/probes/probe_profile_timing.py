"""Post-profile (5ms implicitfast elliptic) F160 key-v timing probes."""
import sys
import numpy as np
sys.path.insert(0, "/home/robot/as2w_fsm"); sys.path.insert(0, "/home/robot/as2w_fsm/tests")
import test_unified_models as T


def key_run(x0, y0, yaw_deg, drive, secs, name="lab"):
    sim, skills, fsm = T.build(f160=True)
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
    return dict(end=(float(p[0]), float(p[1]), float(p[2])), state=fsm.name, up_min=min(ups), xmax=max(xs), zmax=max(zs), seen=seen)


print("=== lab x0=-0.3 yaw+10: drive sweep -> 8 ===")
for drive in (4.3, 4.4, 4.5, 4.6, 4.7, 4.8, 4.9):
    r = key_run(-0.3, -3.0, 10.0, drive, drive + 2.6)
    print("lab+10 drive=%.2f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f xmax=%+.2f zmax=%.2f seen=%s" % (
        drive, r["state"], *r["end"], r["up_min"], r["xmax"], r["zmax"], sorted(r["seen"])))
print("=== lab yaw+10 no stop (drive=20 -> runs 9s) ===")
r = key_run(-0.3, -3.0, 10.0, 20.0, 9.0)
print("lab+10 nostop -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f xmax=%+.2f zmax=%.2f" % (r["state"], *r["end"], r["up_min"], r["xmax"], r["zmax"]))
print("=== flightC profile: x0 sweep, drive sweep -> 8 ===")
for x0 in (-10.65, -10.5, -10.35, -10.2):
    for drive in (4.6, 5.2, 5.8, 6.4, 7.0):
        r = key_run(x0, -6.2, 0.0, drive, drive + 2.4)
        print("C x0=%.2f drive=%.1f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f xmax=%+.2f zmax=%.2f seen=%s" % (
            x0, drive, r["state"], *r["end"], r["up_min"], r["xmax"], r["zmax"], sorted(r["seen"])))
print("=== F160 zero/reverse stick with profile (from 8.0,-8.0) ===")
# reverse stick 2.5s via run_fsm
r = T.run_fsm(8.0, -8.0, 0.0, [(0.02, "req", "F160WALK"), (0.02, "cmd", (-0.8, 0.0, 0.0))], 2.5)
print("reverse: name=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (r["name"], *r["end"], r["up_min"], r["up_end"]))
