"""Find what state differs between fresh FSM and reused FSM at flightB start."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np
import mujoco
import unified_fsm as U


def snap(fsm, tag):
    d = fsm.sim.data; m = fsm.sim.model
    print(tag, "time=%.3f ctrl_norm=%.2f qpos_norm=%.4f qvel_norm=%.4f qacc_norm=%.4f warm=%.4f ncon=%d nefc=%d" % (
        d.time, np.linalg.norm(d.ctrl), np.linalg.norm(d.qpos), np.linalg.norm(d.qvel), np.linalg.norm(d.qacc),
        np.linalg.norm(d.qacc_warmstart), d.ncon, d.nefc), flush=True)
    return dict(qpos=d.qpos.copy(), qvel=d.qvel.copy(), ctrl=d.ctrl.copy(), qacc=d.qacc.copy(), warm=d.qacc_warmstart.copy())


def walk(fsm, lane, dur):
    fsm.reset_lane(lane); fsm.request("F160WALK")
    for _ in range(int(round(dur / 0.02))):
        fsm.step((1.2, 0, 0))
    fsm.request("FACTORY_STAND")
    for _ in range(int(2.6 / 0.02)):
        fsm.step(np.zeros(3))
    return fsm.telemetry()


# fresh
f1 = U.F160UnifiedFSM(lane="flightB")
s1 = snap(f1, "fresh before walk      ")
f1.request("F160WALK")
for k in range(30):
    f1.step((1.2, 0, 0))
s1b = snap(f1, "fresh after settle     ")
for k in range(20):
    f1.step((1.2, 0, 0))
s1c = snap(f1, "fresh after +0.4s      ")

# reused after lab
f2 = U.F160UnifiedFSM(lane="lab")
print("lab:", walk(f2, "lab", 4.4))
f2.reset_lane("flightB")
s2 = snap(f2, "reused reset->before walk")
print("pilot diff prev_leg=%.2e last_a=%.2e hist=%.2e valid=%s" % (
    float(np.max(np.abs(f1.pilot.prev_leg - f2.pilot.prev_leg))), float(np.max(np.abs(f1.pilot.last_a - f2.pilot.last_a))),
    float(np.max(np.abs(f1.pilot.obs.hist - f2.pilot.obs.hist))), (f1.pilot.obs.valid, f2.pilot.obs.valid)))
for nm in ("a_FL_hip", "a_FL_foot"):
    aid = f2.sim.aid[nm]; aid1 = f1.sim.aid[nm]
    print(nm, "gains fresh", f1.sim.model.actuator_gainprm[aid1,0], f1.sim.model.actuator_biasprm[aid1,1:3], f1.sim.model.actuator_forcerange[aid1], "reused", f2.sim.model.actuator_gainprm[aid,0], f2.sim.model.actuator_biasprm[aid,1:3], f2.sim.model.actuator_forcerange[aid])
f2.request("F160WALK")
for k in range(30):
    f2.step((1.2, 0, 0))
s2b = snap(f2, "reused after settle    ")
for k in range(20):
    f2.step((1.2, 0, 0))
s2c = snap(f2, "reused after +0.4s     ")

for nm, a, b in (("pre", s1, s2), ("post-settle", s1b, s2b), ("post0.4", s1c, s2c)):
    print("DIFF %-10s qpos=%.2e qvel=%.2e ctrl=%.2e qacc=%.2e warm=%.2e" % (
        nm, np.max(np.abs(a["qpos"] - b["qpos"])), np.max(np.abs(a["qvel"] - b["qvel"])), np.max(np.abs(a["ctrl"] - b["ctrl"])),
        np.max(np.abs(a["qacc"] - b["qacc"])), np.max(np.abs(a["warm"] - b["warm"]))))
