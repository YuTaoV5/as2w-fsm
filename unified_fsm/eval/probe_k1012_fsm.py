import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
from world import LANES, TOPS

f = U.UnifiedFSM(lane="lab", model="v454")


def on_plat(lane, p, relax=0.0):
    t = TOPS[lane]; g = LANES[lane]
    x, y, z = (p["x"], p["y"], p["z"]) if isinstance(p, dict) else (p[0], p[1], p[2])
    return (z > t["top_h"] + 0.30 - relax and abs(y - g["y0"]) < t["half"] - 0.03 and (t["x_min"] - 0.30) < x < (t["ramp_x"] + 0.45))


def trial(lane, drive, zero_hold=1.5, stand=1.6):
    f.reset_lane(lane); f.request("v454")
    ups = []
    for _ in range(int(round(drive / 0.02))):
        ups.append(f.step((1.2, 0, 0))["upright"])
    for _ in range(int(round(zero_hold / 0.02))):
        ups.append(f.step(np.zeros(3))["upright"])
    f.request("FACTORY_STAND")
    for _ in range(int(round(stand / 0.02))):
        ups.append(f.step(np.zeros(3))["upright"])
    e = f.telemetry()
    print("K1012 %-8s drive=%.2f -> state=%s end=(%+.2f,%+.2f,%.2f) yaw=%+.2f up_min=%.2f up_end=%.2f onplat=%s onplat08=%s" % (
        lane, drive, f.state, e["x"], e["y"], e["z"], e["yaw"], min(ups), e["upright"], on_plat(lane, e), on_plat(lane, e, 0.08)), flush=True)


for lane, drives in (("lab", (4.3, 4.5)), ("wide", (7.4, 7.6, 7.8)), ("long", (5.2, 5.4, 5.6)),
                     ("flightB", (2.6, 2.7, 2.8)), ("flightC", (3.2, 3.4, 3.6, 3.9))):
    for d in drives:
        trial(lane, d)
