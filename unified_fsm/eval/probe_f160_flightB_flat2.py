import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
import harness_mj as H
from world import LANES, TOPS


def place(f, x, y, z, yaw=0.0):
    f.sim.reset(x=x, y=y, z=z, yaw=yaw)
    d = f.sim.data; d.ctrl[:] = 0; d.qacc[:] = 0; d.qacc_warmstart[:] = 0; d.qfrc_applied[:] = 0; d.xfrc_applied[:] = 0; d.time = 0
    mujoco.mj_forward(f.sim.model, d); f.f160.reset(); f.v449.reset(); f.state = "READY"


print("=== F160 flightB: start x sweep, drive sweep ===")
for x0 in (-10.65, -10.5, -10.35, -10.2):
    for drive in (5.8, 6.1, 6.4, 6.7, 7.0):
        f = U.UnifiedFSM(lane="flightB", model="f160")
        place(f, x0, -2.0, H.RESET_Z, 0.0)
        f.lane = "flightB"; f.t = 0.0
        f.request("F160WALK"); ups = []
        for _ in range(int(round(drive / 0.02))):
            tel = f.step((1.2, 0, 0)); ups.append(tel["upright"])
        f.request("FACTORY_STAND")
        for _ in range(int(2.5 / 0.02)):
            tel = f.step(np.zeros(3)); ups.append(tel["upright"])
        e = f.telemetry(); t = TOPS["flightB"]
        ok = f.state == "FACTORY_STAND" and min(ups) > 0.72 and e["upright"] > 0.92 and e["z"] > t["top_h"] + 0.30 and abs(e["y"] + 2.0) < t["half"] - 0.03 and (t["x_min"] - 0.3) < e["x"] < (t["ramp_x"] + 0.45)
        print("F160 flightB x0=%.2f d=%.2f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f state=%s" % (x0, drive, "OK" if ok else "FAIL", e["x"], e["y"], e["z"], min(ups), e["upright"], f.state), flush=True)

print("=== F160 on flat lane (same as old flat checks) ===")
def flat_case(cmd, secs):
    f = U.UnifiedFSM(lane="flat", model="f160"); f.request("F160WALK")
    ups = []; p0 = f.sim.root_xyz().copy(); y0 = f.sim.yaw()
    for _ in range(int(round(secs / 0.02))):
        tel = f.step(np.asarray(cmd, float)); ups.append(tel["upright"])
    p = f.sim.root_xyz()
    print("F160 flat cmd=%s %.1fs -> dx=%+.2f dy=%+.2f dyaw=%+.2f up_min=%.2f state=%s" % (cmd, secs, p[0] - p0[0], p[1] - p0[1], f.sim.yaw() - y0, min(ups), f.state), flush=True)
flat_case((1.2, 0, 0), 2.5)
flat_case((0.0, 0, 0), 2.5)
flat_case((-0.8, 0, 0), 2.0)
flat_case((0, 0, 0.8), 2.0)
flat_case((0, 0.4, 0), 2.0)
