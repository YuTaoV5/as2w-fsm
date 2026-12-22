"""Probe router-aware flat speed: flat/down full W -> vx 1.2 (v449 speed); up-route (memory[0]>0.5) -> vx 0.6."""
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


def run(lane, secs=12.0, upcap=0.6, flatcap=1.2, verbose=True):
    f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v454")
    ups = []; xs = []; zs = []; stop = None; flips = []; prev = 0; top = None
    for i in range(int(secs / 0.02)):
        up = int(float(pilot.memory[0]) > 0.5)
        vx = flatcap if up == 0 else upcap
        pilot.step((vx, 0, 0)); p = f.sim.root_xyz(); u = float(-f.sim.parts()[1][2])
        ups.append(u); xs.append(float(p[0])); zs.append(float(p[2]))
        if up != prev:
            flips.append((round((i + 1) * 0.02, 2), up, round(float(p[0]), 2), round(float(p[1]), 2), round(float(p[2]), 2)))
            prev = up
        if top is None and on_plat(lane, p):
            top = (i + 1) * 0.02
        if stop is None and f.sim.parts()[1][2] > -0.5:
            stop = (i + 1) * 0.02; break
    p = f.sim.root_xyz()
    print("ADAPT %-8s upcap=%.2f -> xmax=%+.2f zmax=%.2f end=(%+.2f,%+.2f,%.2f) up_min=%.2f tiltstop=%s top_t=%s flips=%s" % (
        lane, upcap, max(xs), max(zs), p[0], p[1], p[2], min(ups), stop and round(stop, 2), top and round(top, 2), flips[:6]), flush=True)
    return top


print("=== adaptive flat/up speeds: flat full W 3s / zero hold ===")
f.reset_lane("flat", quiet=True); pilot.reset(); f._set_gains("v454")
p0 = f.sim.root_xyz().copy(); ups = []; mems = []
for i in range(int(3.0 / 0.02)):
    up = int(float(pilot.memory[0]) > 0.5); pilot.step((1.2 if up == 0 else 0.6, 0, 0)); ups.append(float(-f.sim.parts()[1][2])); mems.append(up)
p = f.sim.root_xyz()
print("ADAPT flat full W 3s: dx=%+.2f up_min=%.2f upflag_seen=%s" % (p[0] - p0[0], min(ups), sum(mems)), flush=True)
f.reset_lane("flat", quiet=True); pilot.reset(); f._set_gains("v454")
for i in range(int(1.5 / 0.02)):
    up = int(float(pilot.memory[0]) > 0.5); pilot.step((1.2 if up == 0 else 0.6, 0, 0))
x1 = float(f.sim.root_xyz()[0]); ups = []
for i in range(int(2.5 / 0.02)): pilot.step((0, 0, 0)); ups.append(float(-f.sim.parts()[1][2]))
print("ADAPT flat zero hold after walk: moved=%+.3f up_min=%.2f" % (float(f.sim.root_xyz()[0]) - x1, min(ups)), flush=True)

print("=== adaptive up-climb (flatcap 1.2, upcap 0.60) ===")
tops = {}
for lane in ("lab", "wide", "long", "flightB", "flightC"):
    tops[lane] = run(lane, 12.0)
print("=== adaptive top/stop: drives near top_t ===")
for lane, top in tops.items():
    if not top:
        print("  no top", lane); continue
    for extra in (0.5, 0.7, 0.9):
        f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v454")
        drive = top + extra; ups = []
        for i in range(int(drive / 0.02)):
            up = int(float(pilot.memory[0]) > 0.5); pilot.step((1.2 if up == 0 else 0.6, 0, 0))
        for i in range(int(2.5 / 0.02)): pilot.step((0, 0, 0)); ups.append(float(-f.sim.parts()[1][2]))
        p = f.sim.root_xyz()
        print("  %-8s drive=%.2f (top+%.1f) -> end=(%+.2f,%+.2f,%.2f) up_min=%.2f %s" % (lane, drive, extra, p[0], p[1], p[2], min(ups), "onplat" if on_plat(lane, p) else ""), flush=True)
