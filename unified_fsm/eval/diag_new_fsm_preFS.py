"""Realistic GUI usage: after lane reset, user waits in FACTORY_STAND, then presses v/W."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
from world import LANES, lane_top

DUR = {"native4": 4.4, "native10": 6.4, "lab": 4.4, "wide": 8.9, "long": 6.3, "flightB": 4.5, "flightC": 4.6}


def run(lane, yaw, pre, dur=None):
    fsm = U.F160UnifiedFSM(lane=lane, stand_kp=200.0, stand_kd=4.0)
    fsm.reset_lane(lane, yaw_deg=yaw)
    for _ in range(pre):
        fsm.step(np.zeros(3))          # user waits in FACTORY_STAND
    fsm.request("F160WALK")
    ups = []
    for _ in range(int(round((dur or DUR[lane]) / 0.02))):
        tel = fsm.step((1.2, 0, 0)); ups.append(tel["upright"])
    fsm.request("FACTORY_STAND")
    for _ in range(int(2.6 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
    e = fsm.telemetry(); t = lane_top(lane); g = LANES[lane]
    ok = fsm.state == "FACTORY_STAND" and min(ups) > 0.75 and e["upright"] > 0.92 and e["z"] > t["top_h"] + 0.30 and abs(e["y"] - g["y"]) < g["width"] / 2 - 0.03 and (t["x_min"] - 0.3) < e["x"] < (t["plat1"] + 0.45)
    print("lane=%-8s yaw%+.0f pre_FS=%4d ticks (%.1fs) -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (
        lane, yaw, pre, pre * 0.02, "OK" if ok else "FAIL", e["x"], e["y"], e["z"], min(ups), e["upright"]), flush=True)


for pre in (0, 25, 50):
    print("===== pre-FS ticks = %d =====" % pre)
    for lane in ("native4", "native10", "lab", "wide", "long", "flightB", "flightC"):
        run(lane, 0.0, pre)
    run("lab", 10.0, pre, 4.2)
    run("lab", -10.0, pre, 4.4)
