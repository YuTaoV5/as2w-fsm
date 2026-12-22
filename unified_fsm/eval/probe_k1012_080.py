"""K1012 v454 at full-W cap 0.80: top_t, stop->FS windows."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
from world import LANES, TOPS

CAP = 0.80
f = U.UnifiedFSM(lane="lab", model="v454", fwd_max=CAP); pilot = f.v454


def on_plat(lane, p):
    t = TOPS[lane]; g = LANES[lane]
    x, y, z = (p["x"], p["y"], p["z"]) if isinstance(p, dict) else p
    return (z > t["top_h"] + 0.30 and abs(y - g["y0"]) < t["half"] - 0.03 and (t["x_min"] - 0.30) < x < (t["ramp_x"] + 0.45))


def trial(lane, drive, zero_hold=1.5, stand=1.6, verbose=True):
    f.reset_lane(lane); f.request("v454"); ups = []
    for _ in range(int(round(drive / 0.02))): ups.append(f.step((1.2, 0, 0))["upright"])
    for _ in range(int(round(zero_hold / 0.02))): ups.append(f.step(np.zeros(3))["upright"])
    f.request("FACTORY_STAND")
    for _ in range(int(round(stand / 0.02))): ups.append(f.step(np.zeros(3))["upright"])
    e = f.telemetry()
    if verbose:
        print("K1012@0.80 %-8s drive=%.2f -> state=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f onplat=%s" % (
            lane, drive, f.state, e["x"], e["y"], e["z"], min(ups), e["upright"], on_plat(lane, e)), flush=True)
    return f.state == "FACTORY_STAND" and min(ups) > 0.7 and on_plat(lane, e)


print("fwd_max=", f.fwd_max, flush=True)
for lane in ("lab", "wide", "long", "flightB", "flightC"):
    f.reset_lane(lane); f.request("v454")
    top = None; ups = []
    for i in range(int(10.0 / 0.02)):
        ups.append(f.step((1.2, 0, 0))["upright"]); p = f.telemetry()
        if top is None and on_plat(lane, p): top = (i + 1) * 0.02
    print("%-8s top_t=%.2f up_min=%.2f" % (lane, top or -1, min(ups)), flush=True)
    if top:
        for extra in (-0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7):
            d = top + extra
            if d > 0.2: trial(lane, d)
