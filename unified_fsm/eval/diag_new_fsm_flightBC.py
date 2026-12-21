"""Diagnose flightB/flightC failure in new unified FSM vs prototype."""
import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import unified_fsm as U
import harness_mj as H
from world import LANES

for stand in ((200.0, 4.0), (55.0, 2.0)):
    for lane, dur in (("flightB", 4.5), ("flightC", 4.6), ("lab", 4.4)):
        fsm = U.F160UnifiedFSM(lane=lane, stand_kp=stand[0], stand_kd=stand[1])
        fsm.request("F160WALK")
        ups = []; xs = []; zs = []
        guard = None
        for k in range(int(round(dur / 0.02))):
            tel = fsm.step((1.2, 0.0, 0.0))
            ups.append(tel["upright"]); xs.append(tel["x"]); zs.append(tel["z"])
            if fsm.state == "PASSIVE" and guard is None:
                guard = (k + 1) * 0.02
        fsm.request("FACTORY_STAND")
        for _ in range(int(2.0 / 0.02)):
            tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
        e = fsm.telemetry()
        print("stand kp=%.0f lane=%s dur=%.1f -> state=%s guard_t=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f x_at_guard=%s" % (
            stand[0], lane, dur, fsm.state, guard, e["x"], e["y"], e["z"], min(ups), e["upright"],
            None if guard is None else round(xs[int(guard / 0.02) - 1], 2)), flush=True)

# compact trajectory of the failing default case
fsm = U.F160UnifiedFSM(lane="flightB")
fsm.request("F160WALK")
print("--- flightB default trajectory (every 0.2 s) ---")
for k in range(int(4.5 / 0.02)):
    tel = fsm.step((1.2, 0.0, 0.0))
    if (k + 1) % 10 == 0:
        print("t=%.2f state=%s x=%+.2f z=%.2f up=%.2f tilt=%.1f settle=%d" % ((k + 1) * 0.02, tel["state"], tel["x"], tel["z"], tel["upright"], tel["tilt"], tel["settle_left"]), flush=True)
    if fsm.state == "PASSIVE":
        print("-> PASSIVE at t=%.2f x=%+.2f z=%.2f up=%.2f" % ((k + 1) * 0.02, tel["x"], tel["z"], tel["upright"]), flush=True)
        break
