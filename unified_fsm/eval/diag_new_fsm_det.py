"""Check determinism / order dependence of flightB/flightC in new FSM."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env"); sys.path.insert(0, "/home/robot/unified_fsm/tests")
import numpy as np
import unified_fsm as U


def go(fsm, lane, dur):
    fsm.reset_lane(lane)
    fsm.request("F160WALK")
    ups = []
    for _ in range(int(round(dur / 0.02))):
        tel = fsm.step((1.2, 0.0, 0.0)); ups.append(tel["upright"])
    fsm.request("FACTORY_STAND")
    for _ in range(int(2.6 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
    e = fsm.telemetry()
    return "state=%s end=(%+.3f,%+.3f,%.3f) up_min=%.3f up_end=%.3f falls=%d" % (fsm.state, e["x"], e["y"], e["z"], min(ups), e["upright"], fsm.falls)


print("=== fresh FSM per run, 3x flightB, 3x flightC ===")
for lane, dur in (("flightB", 4.5), ("flightC", 4.6)):
    for k in range(3):
        fsm = U.F160UnifiedFSM(lane=lane)
        print("fresh %s #%d: %s" % (lane, k, go(fsm, lane, dur)), flush=True)

print("=== reused FSM sequence ===")
fsm = U.F160UnifiedFSM(lane="flat")
for lane, dur in (("native4", 4.4), ("native10", 6.4), ("lab", 4.4), ("wide", 8.9), ("long", 6.3), ("flightB", 4.5), ("flightC", 4.6)):
    print("seq %-8s: %s" % (lane, go(fsm, lane, dur)), flush=True)

print("=== fresh FSM but run flightB after a lab walk (reuse only once) ===")
fsm = U.F160UnifiedFSM(lane="lab")
print("pre lab : %s" % go(fsm, "lab", 4.4), flush=True)
print("then B  : %s" % go(fsm, "flightB", 4.5), flush=True)
