"""v454: find top/stop timings at cmd vx=0.60 (default full W) + zero-stick parking."""
import sys
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
from world import LANES, TOPS

V454 = "/home/robot/unified_fsm/models/v454_r2/v454r2.onnx"
f = U.UnifiedFSM(lane="flat", model="v449")
pilot = U.V449Pilot(f.sim, U.load_mem_policy(V454), heading_assist=False)


def top_info(lane, p):
    t = TOPS[lane]; g = LANES[lane]
    return (p[2] > t["top_h"] + 0.30 and abs(p[1] - g["y0"]) < t["half"] - 0.03 and (t["x_min"] - 0.30) < p[0] < (t["ramp_x"] + 0.45))


for lane in ("lab", "wide", "long", "flightB", "flightC"):
    f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v449")
    t_top = None; xs = []
    for i in range(int(12.0 / 0.02)):
        pilot.step((0.6, 0, 0)); p = f.sim.root_xyz(); xs.append(float(p[0]))
        if t_top is None and top_info(lane, p):
            t_top = (i + 1) * 0.02
    print("%-8s cmd .6: top_t=%s xmax=%+.2f" % (lane, t_top and round(t_top, 2), max(xs)), flush=True)
    if t_top:
        for extra in (0.2, 0.4, 0.6, 0.8):
            f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v449")
            drive = t_top + extra
            for i in range(int(drive / 0.02)):
                pilot.step((0.6, 0, 0))
            ups = []
            for i in range(int(3.0 / 0.02)):
                pilot.step((0, 0, 0)); ups.append(float(-f.sim.parts()[1][2]))
            p = f.sim.root_xyz()
            print("   stop@%.2f (top+%.1f): end=(%+.2f,%+.2f,%.2f) up_min=%.2f onplat=%s" % (drive, extra, p[0], p[1], p[2], min(ups), top_info(lane, p)), flush=True)
