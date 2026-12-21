"""Find FS hold gains that keep the reset-equivalent pose, then test wait-in-FS before walk."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
import harness_mj as H
from world import LANES, lane_top

DUR = {"native4": 4.4, "native10": 6.4, "lab": 4.4, "wide": 8.9, "long": 6.3, "flightB": 4.5, "flightC": 4.6}

print("=== FACTORY_STAND hold: kp/kd sweep, 2 s from reset pose ===")
for kp, kd in ((55.0, 2.0), (200.0, 4.0), (500.0, 10.0), (1000.0, 20.0), (2000.0, 40.0)):
    fsm = U.F160UnifiedFSM(lane="flat", stand_kp=kp, stand_kd=kd)
    fsm.reset_lane("flat")
    ups = []; x0 = fsm.telemetry()["x"]
    for _ in range(int(2.0 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
    e = fsm.telemetry()
    qdev = float(np.max(np.abs(fsm.sim.get_q()[:12] - H.DEFAULT_POS[:12])))
    print("kp=%5.0f kd=%3.0f: end=(%+.3f,%.3f,%.4f) drift=%.3f up_min=%.3f tilt=%.2f qdev=%.4f rad" % (
        kp, kd, e["x"], e["y"], e["z"], abs(e["x"] - x0), min(ups), e["tilt"], qdev), flush=True)


def run(lane, yaw, pre, kp, kd, dur=None):
    fsm = U.F160UnifiedFSM(lane=lane, stand_kp=kp, stand_kd=kd)
    fsm.reset_lane(lane, yaw_deg=yaw)
    for _ in range(pre):
        fsm.step(np.zeros(3))
    if pre:
        z_hold = fsm.telemetry()["z"]
    fsm.request("F160WALK")
    ups = []
    for _ in range(int(round((dur or DUR[lane]) / 0.02))):
        tel = fsm.step((1.2, 0, 0)); ups.append(tel["upright"])
    fsm.request("FACTORY_STAND")
    for _ in range(int(2.6 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
    e = fsm.telemetry(); t = lane_top(lane); g = LANES[lane]
    onplat = fsm.state == "FACTORY_STAND" and min(ups) > 0.75 and e["upright"] > 0.92 and e["z"] > t["top_h"] + 0.30 and abs(e["y"] - g["y"]) < g["width"] / 2 - 0.03 and (t["x_min"] - 0.30) < e["x"] < (t["plat1"] + 0.45)
    print("kp=%5.0f pre=%3d lane=%-8s yaw%+.0f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (
        kp, pre, lane, yaw, "OK" if onplat else "FAIL", e["x"], e["y"], e["z"], min(ups), e["upright"]), flush=True)


for kp, kd in ((500.0, 10.0), (1000.0, 20.0)):
    for pre in (25, 50):
        print("===== FS wait pre=%d ticks, stand kp=%.0f/kd=%.0f =====" % (pre, kp, kd))
        for lane in ("native4", "native10", "lab", "wide", "long", "flightB", "flightC"):
            run(lane, 0.0, pre, kp, kd)
        run("lab", 10.0, pre, kp, kd, 4.2)
        run("lab", -10.0, pre, kp, kd, 4.4)
