"""K1012 v454: higher full-W caps -> flat speed & stair feasibility at vx .8-.1.2."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
from world import LANES, TOPS

f = U.UnifiedFSM(lane="flat", model="v454"); pilot = f.v454


def on_plat(lane, p):
    t = TOPS[lane]; g = LANES[lane]
    return (p[2] > t["top_h"] + 0.30 and abs(p[1] - g["y0"]) < t["half"] - 0.03 and (t["x_min"] - 0.30) < p[0] < (t["ramp_x"] + 0.45))


print("=== flat speed vs cmd (3 s) ===")
for vx in (0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2):
    f.reset_lane("flat", quiet=True); pilot.reset(); f._set_gains("v454")
    p0 = f.sim.root_xyz().copy(); vs = []
    for _ in range(int(3.0 / 0.02)):
        pilot.step((vx, 0, 0)); vs.append(float(f.sim.vel_body()[0]))
    p = f.sim.root_xyz()
    print("flat cmd=%.2f -> dx=%+.2f vx_med=%+.2f vx_end=%+.2f" % (vx, p[0] - p0[0], sorted(vs)[len(vs)//2], vs[-1]), flush=True)

print("=== stairs speed sweep .80-.1.10 (12 s) ===")
for lane in ("lab", "wide", "long", "flightB", "flightC"):
    for vx in (0.8, 0.85, 0.9, 1.0, 1.1):
        f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v454")
        ups = []; xs = []; zs = []; stop = None
        for i in range(int(12.0 / 0.02)):
            pilot.step((vx, 0, 0)); p = f.sim.root_xyz(); ups.append(float(-f.sim.parts()[1][2])); xs.append(float(p[0])); zs.append(float(p[2]))
            if f.sim.parts()[1][2] > -0.5: stop = (i + 1) * 0.02; break
        p = f.sim.root_xyz()
        print("K1012 %-8s vx=%.2f -> xmax=%+.2f zmax=%.2f end=(%+.2f,%+.2f,%.2f) up_min=%.2f tiltstop=%s" % (lane, vx, max(xs), max(zs), p[0], p[1], p[2], min(ups), stop and round(stop, 2)), flush=True)
