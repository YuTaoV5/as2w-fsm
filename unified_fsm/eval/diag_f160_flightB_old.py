import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env"); sys.path.insert(0, "/home/robot/unified_fsm/tests")
import numpy as np
import unified_fsm as U
from world import TOPS, LANES
import test_unified_fsm as T


def fl(f, d):
    r = T.run_f160(f, "flightB", drive=d)
    e = r["end"]
    print("flightB d=%.2f -> state=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f onplat=%s" % (d, f.state, e["x"], e["y"], e["z"], r["up_min"], e["upright"], T.on_platform("flightB", e)), flush=True)


print("=== fresh FSM, flightB drives ===")
for d in (5.7, 5.8, 5.9, 6.0, 6.1, 6.2):
    fl(U.UnifiedFSM(lane="flightB", model="f160"), d)
print("=== reused FSM: sequence then flightB ===")
f = U.UnifiedFSM(lane="flightB", model="f160")
for lane, d in (("lab", 4.7), ("wide", 9.0), ("long", 6.1)):
    T.run_f160(f, lane, drive=d)
for d in (5.8, 5.9, 6.0, 6.1):
    fl(f, d)
print("=== fresh FSM, flightB again (same process after previous runs) ===")
for d in (5.8, 5.9, 6.0, 6.1):
    fl(U.UnifiedFSM(lane="flightB", model="f160"), d)
