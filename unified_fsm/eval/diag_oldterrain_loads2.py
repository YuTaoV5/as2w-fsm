import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
import harness_mj as H

for lane, model, cmd in (("flat", "v449", (0.6, 0, 0)), ("lab", "f160", (1.2, 0, 0)), ("lab", "v449", (1.2, 0, 0))):
    f = U.UnifiedFSM(lane=lane, model=model)
    f.request(model)
    print("=== %s %s ===" % (lane, model))
    for k in range(150):
        tel = f.step(cmd)
        if k % 15 == 0 or k in (1, 5, 30, 60):
            loads = f.sim.contact_scan()[0]
            print("t=%.2f state=%s x=%+.2f z=%.2f up=%.2f loads=%s sum=%.0f ncon=%d" % (
                tel["t"], tel["state"], tel["x"], tel["z"], tel["upright"], np.round(loads, 0).tolist(), float(loads.sum()), f.sim.data.ncon), flush=True)
