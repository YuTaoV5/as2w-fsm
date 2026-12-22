"""K1012 v454 at new default full-W cap 0.85: top times, stop->FS on platform."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
from world import LANES, TOPS

f = U.UnifiedFSM(lane="lab", model="v454"); pilot = f.v454
VX = 0.85


def on_plat(lane, p):
    t = TOPS[lane]; g = LANES[lane]
    x, y, z = (p["x"], p["y"], p["z"]) if isinstance(p, dict) else p
    return (z > t["top_h"] + 0.30 and abs(y - g["y0"]) < t["half"] - 0.03 and (t["x_min"] - 0.30) < x < (t["ramp_x"] + 0.45))


def trial(lane, drive, zero_hold=1.5, stand=1.6):
    f.reset_lane(lane); f.request("v454"); ups = []
    for _ in range(int(round(drive / 0.02))): ups.append(f.step((1.2, 0, 0))["upright"])   # full W -> 0.85 when FWD_MAX=0.85
    for _ in range(int(round(zero_hold / 0.02))): ups.append(f.step(np.zeros(3))["upright"])
    f.request("FACTORY_STAND")
    for _ in range(int(round(stand / 0.02))): ups.append(f.step(np.zeros(3))["upright"])
    e = f.telemetry()
    print("K1012@0.85 %-8s drive=%.2f -> state=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f onplat=%s" % (
        lane, drive, f.state, e["x"], e["y"], e["z"], min(ups), e["upright"], on_plat(lane, e)), flush=True)


# NOTE: run with --fwd-max 0.85 (this script invoked with that arg; stick maps 1.2 -> fwd_max)
print("fwd_max=", f.fwd_max, flush=True)
for lane, drives in (("lab", (3.0, 3.2, 3.4, 3.6)), ("wide", (5.4, 5.6, 5.8, 6.0)), ("long", (3.8, 4.0, 4.2, 4.4)),
                     ("flightB", (1.9, 2.0, 2.1, 2.2)), ("flightC", (2.2, 2.4, 2.6, 2.8))):
    for d in drives:
        trial(lane, d)
