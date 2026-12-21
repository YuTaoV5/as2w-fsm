import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env"); sys.path.insert(0, "/home/robot/unified_fsm/tests")
import numpy as np
import unified_fsm as U
import test_unified_fsm as T

f1 = U.UnifiedFSM(lane="flightB", model="f160")
d1 = f1.sim.data
s1 = dict(qpos=d1.qpos.copy(), qvel=d1.qvel.copy(), ctrl=d1.ctrl.copy(), qacc=d1.qacc.copy(), warm=d1.qacc_warmstart.copy(),
          prev_leg=f1.f160.prev_leg.copy(), last_a=f1.f160.last_a.copy(), hist=f1.f160.obs.hist.copy(), valid=f1.f160.obs.valid,
          gains=f1.sim.model.actuator_gainprm[:, 0].copy(), bias=f1.sim.model.actuator_biasprm[:, :3].copy(), fr=f1.sim.model.actuator_forcerange.copy(),
          cr=f1.sim.model.actuator_ctrlrange.copy(), mass=f1.sim.model.body_mass.copy(), qaccwarm_after=d1.qacc_warmstart.copy())

f2 = U.UnifiedFSM(lane="flightB", model="f160")
for lane, dd in (("lab", 4.7), ("wide", 9.0), ("long", 6.1)):
    T.run_f160(f2, lane, drive=dd)
f2.reset_lane("flightB")
d2 = f2.sim.data
s2 = dict(qpos=d2.qpos.copy(), qvel=d2.qvel.copy(), ctrl=d2.ctrl.copy(), qacc=d2.qacc.copy(), warm=d2.qacc_warmstart.copy(),
          prev_leg=f2.f160.prev_leg.copy(), last_a=f2.f160.last_a.copy(), hist=f2.f160.obs.hist.copy(), valid=f2.f160.obs.valid,
          gains=f2.sim.model.actuator_gainprm[:, 0].copy(), bias=f2.sim.model.actuator_biasprm[:, :3].copy(), fr=f2.sim.model.actuator_forcerange.copy(),
          cr=f2.sim.model.actuator_ctrlrange.copy(), mass=f2.sim.model.body_mass.copy(), qaccwarm_after=d2.qacc_warmstart.copy())
for k in s1:
    a = np.asarray(s1[k]); b = np.asarray(s2[k])
    print("%-10s fresh=%s reused=%s maxdiff=%s" % (k, np.round(a, 4).tolist() if a.size <= 16 else a.shape, np.round(b, 4).tolist() if b.size <= 16 else b.shape, float(np.max(np.abs(a - b))) if a.size else a))

# now enter F160WALK on both and compare after 1 tick and 10 ticks
f1.request("F160WALK"); f2.request("F160WALK")
for k in range(12):
    t1 = f1.step((1.2, 0, 0)); t2 = f2.step((1.2, 0, 0))
    if k in (0, 1, 2, 5, 11):
        print("tick %d diff x=%.2e z=%.2e up=%.2e qpos=%.2e qvel=%.2e" % (k, t1["x"] - t2["x"], t1["z"] - t2["z"], t1["upright"] - t2["upright"],
              float(np.max(np.abs(f1.sim.data.qpos - f2.sim.data.qpos))), float(np.max(np.abs(f1.sim.data.qvel - f2.sim.data.qvel)))))
