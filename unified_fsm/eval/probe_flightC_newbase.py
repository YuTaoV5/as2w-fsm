import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env"); sys.path.insert(0, "/home/robot/unified_fsm/tests")
import numpy as np, mujoco
import unified_fsm as U
import harness_mj as H
from world import TOPS, LANES
import test_unified_fsm as T


def place(f, x, y, z, yaw=0.0):
    f.sim.reset(x=x, y=y, z=z, yaw=yaw)
    d = f.sim.data; d.ctrl[:] = 0; d.qacc[:] = 0; d.qacc_warmstart[:] = 0; d.qfrc_applied[:] = 0; d.xfrc_applied[:] = 0; d.time = 0
    mujoco.mj_forward(f.sim.model, d); d.qacc_warmstart[:] = 0.0
    f.f160.reset(); f.v449.reset(); f.state = "READY"


print("=== F160 flightC: x0 sweep x drive sweep (fixed warmstart baseline) ===")
for x0 in (-10.65, -10.5, -10.35, -10.2):
    for drive in (7.6, 8.0, 8.4, 8.8, 9.2, 9.6):
        f = U.UnifiedFSM(lane="flightC", model="f160")
        place(f, x0, -6.2, H.RESET_Z, 0.0); f.lane = "flightC"; f.t = 0.0
        f.request("F160WALK"); ups = []
        for _ in range(int(round(drive / 0.02))):
            ups.append(f.step((1.2, 0, 0))["upright"])
        f.request("FACTORY_STAND")
        for _ in range(int(2.5 / 0.02)):
            ups.append(f.step(np.zeros(3))["upright"])
        e = f.telemetry()
        ok = f.state == "FACTORY_STAND" and min(ups) > 0.72 and e["upright"] > 0.92 and T.on_platform("flightC", e)
        print("F160 C x0=%.2f d=%.2f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f state=%s" % (x0, drive, "OK" if ok else "FAIL", e["x"], e["y"], e["z"], min(ups), e["upright"], f.state), flush=True)

print("=== v449 flightC speeds (lane start -10.35) ===")
for vx in (0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2):
    f = U.UnifiedFSM(lane="flightC", model="v449"); f.request("v449")
    ups = []; xs = []; zs = []
    for _ in range(int(12.0 / 0.02)):
        tel = f.step((vx, 0, 0)); ups.append(tel["upright"]); xs.append(tel["x"]); zs.append(tel["z"])
    e = f.telemetry()
    print("v449 C vx=%.1f -> xmax=%+.2f zmax=%.2f end=(%+.2f,%+.2f,%.2f) up_min=%.2f state=%s" % (vx, max(xs), max(zs), e["x"], e["y"], e["z"], min(ups), f.state), flush=True)
