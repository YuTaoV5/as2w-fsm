"""Probe K1012 m120 v454r2 (default v454): flat + up-stairs speed sweep + top/stop timings."""
import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
from world import LANES, TOPS

f = U.UnifiedFSM(lane="flat", model="v454")
pilot = f.v454


def on_plat(lane, p):
    t = TOPS[lane]; g = LANES[lane]
    return (p[2] > t["top_h"] + 0.30 and abs(p[1] - g["y0"]) < t["half"] - 0.03 and (t["x_min"] - 0.30) < p[0] < (t["ramp_x"] + 0.45))


def run(lane, vx, secs=12.0):
    f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v454")
    ups = []; xs = []; zs = []; stop = None
    for i in range(int(secs / 0.02)):
        pilot.step((vx, 0, 0)); p = f.sim.root_xyz(); up = float(-f.sim.parts()[1][2])
        ups.append(up); xs.append(float(p[0])); zs.append(float(p[2]))
        if stop is None and f.sim.parts()[1][2] > -0.5:
            stop = (i + 1) * 0.02; break
    p = f.sim.root_xyz()
    print("K1012 %-8s vx=%.2f -> xmax=%+.2f zmax=%.2f end=(%+.2f,%+.2f,%.2f) up_min=%.2f tiltstop=%s %s" % (
        lane, vx, max(xs), max(zs), p[0], p[1], p[2], min(ups), stop and round(stop, 2), "onplat" if on_plat(lane, p) else ""), flush=True)


print("=== K1012 flat basics ===")
for cmd, secs in (((1.2, 0, 0), 3.0), ((0.6, 0, 0), 3.0), ((0.0, 0, 0), 2.0), ((-0.4, 0, 0), 3.0), ((0.0, 0.3, 0), 3.0), ((0.0, 0, 0.5), 3.0)):
    f.reset_lane("flat", quiet=True); pilot.reset(); f._set_gains("v454")
    p0 = f.sim.root_xyz().copy(); y0 = f.sim.yaw(); ups = []
    for _ in range(int(secs / 0.02)):
        pilot.step(cmd); ups.append(float(-f.sim.parts()[1][2]))
    p = f.sim.root_xyz()
    print("K1012 flat cmd=%s %.1fs -> dx=%+.2f dy=%+.2f dyaw=%+.2f up_min=%.2f" % (cmd, secs, p[0] - p0[0], p[1] - p0[1], f.sim.yaw() - y0, min(ups)), flush=True)
f.reset_lane("flat", quiet=True); pilot.reset(); f._set_gains("v454")
for _ in range(int(1.5 / 0.02)): pilot.step((0.8, 0, 0))
x1 = float(f.sim.root_xyz()[0]); ups = []
for _ in range(int(2.5 / 0.02)): pilot.step((0, 0, 0)); ups.append(float(-f.sim.parts()[1][2]))
print("K1012 flat zero hold after walk: moved=%+.3f up_min=%.2f" % (float(f.sim.root_xyz()[0]) - x1, min(ups)), flush=True)

print("=== K1012 up speed sweep ===")
for lane in ("lab", "wide", "long", "flightB", "flightC"):
    for vx in (0.3, 0.45, 0.5, 0.6, 0.8, 1.2):
        run(lane, vx, 12.0)

print("=== K1012 top/stop timing (cmd 0.45 and 0.60): zero-stick park -> FS-like hold ===")
for vx in (0.45, 0.60):
    for lane in ("lab", "wide", "long", "flightB", "flightC"):
        f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v454")
        top = None
        for i in range(int(12.0 / 0.02)):
            pilot.step((vx, 0, 0)); p = f.sim.root_xyz()
            if top is None and on_plat(lane, p):
                top = (i + 1) * 0.02
        print("K1012 vx=%.2f %-8s top_t=%s" % (vx, lane, top and round(top, 2)), flush=True)
        if top:
            for extra in (0.2, 0.4, 0.6, 0.8, 1.0):
                f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v454")
                for i in range(int((top + extra) / 0.02)): pilot.step((vx, 0, 0))
                ups = []
                for i in range(int(2.5 / 0.02)): pilot.step((0, 0, 0)); ups.append(float(-f.sim.parts()[1][2]))
                p = f.sim.root_xyz()
                print("   stop@%.2f (top+%.1f) -> end=(%+.2f,%+.2f,%.2f) up_min=%.2f %s" % (top + extra, extra, p[0], p[1], p[2], min(ups), "onplat" if on_plat(lane, p) else ""), flush=True)

print("=== K1012 stones ===")
run("stones", 1.2, 8.0)
