"""Probe v454r2 (v449 interface: flat/down=v449, up=direct F160) on the new FSM legacy-terrain env."""
import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
from world import LANES, TOPS

V454 = "/home/robot/unified_fsm/models/v454_r2/v454r2.onnx"
f = U.UnifiedFSM(lane="flat", model="v449")
pilot = U.V449Pilot(f.sim, U.load_mem_policy(V454), heading_assist=False)


def run(lane, vx, secs=12.0, vstop=None, lane_y=None):
    f.reset_lane(lane, quiet=True); pilot.reset(); f._set_gains("v449")
    ups = []; xs = []; zs = []; stop_t = None
    for i in range(int(round(secs / 0.02))):
        cmd = (vx, 0, 0) if (vstop is None or i * 0.02 < vstop) else (0, 0, 0)
        pilot.step(cmd)
        p = f.sim.root_xyz(); up = float(-f.sim.parts()[1][2])
        ups.append(up); xs.append(float(p[0])); zs.append(float(p[2]))
        if stop_t is None and f.sim.parts()[1][2] > -0.5:
            stop_t = (i + 1) * 0.02; break
    p = f.sim.root_xyz(); t = TOPS.get(lane); y = LANES[lane]["y0"]
    onplat = ""
    if t and lane != "stones":
        onplat = "onplat=%s" % (p[2] > t["top_h"] + 0.30 and abs(p[1] - y) < t["half"] - 0.03 and (t["x_min"] - 0.3) < p[0] < (t["ramp_x"] + 0.45))
    print("v454 %-8s vx=%.2f %.0fs -> xmax=%+.2f zmax=%.2f end=(%+.2f,%+.2f,%.2f) up_min=%.2f tiltstop=%s %s" % (
        lane, vx, secs, max(xs), max(zs), p[0], p[1], p[2], min(ups), stop_t and round(stop_t, 2), onplat), flush=True)


print("=== v454 flat / steer / reverse / zero hold ===")
for cmd, secs in (((1.2, 0, 0), 3.0), ((0.6, 0, 0), 3.0), ((0.0, 0, 0), 2.0), ((-0.4, 0, 0), 3.0), ((0.0, 0.3, 0), 3.0), ((0.0, 0, 0.5), 3.0), ((0.8, 0, 0.4), 3.0)):
    f.reset_lane("flat", quiet=True); pilot.reset(); f._set_gains("v449")
    p0 = f.sim.root_xyz().copy(); y0 = f.sim.yaw(); ups = []
    for _ in range(int(round(secs / 0.02))):
        pilot.step(cmd); ups.append(float(-f.sim.parts()[1][2]))
    p = f.sim.root_xyz()
    print("v454 flat cmd=%s %.1fs -> dx=%+.2f dy=%+.2f dyaw=%+.2f up_min=%.2f" % (cmd, secs, p[0] - p0[0], p[1] - p0[1], f.sim.yaw() - y0, min(ups)), flush=True)
# zero hold after walking (v449 HOLD_ON_ZERO behaviour preserved?)
f.reset_lane("flat", quiet=True); pilot.reset(); f._set_gains("v449")
for _ in range(int(1.5 / 0.02)): pilot.step((0.8, 0, 0))
x1 = float(f.sim.root_xyz()[0]); ups = []
for _ in range(int(2.5 / 0.02)): pilot.step((0, 0, 0)); ups.append(float(-f.sim.parts()[1][2]))
print("v454 zero hold after walk 2.5s: moved=%+.3f up_min=%.2f" % (float(f.sim.root_xyz()[0]) - x1, min(ups)), flush=True)

print("=== v454 up-stairs speed sweep (lab/wide/long/flightB/flightC) ===")
for lane in ("lab", "wide", "long", "flightB", "flightC"):
    for vx in (0.3, 0.4, 0.45, 0.5, 0.6, 0.7, 0.8, 1.0, 1.2):
        run(lane, vx, 12.0 if lane in ("wide", "long") else 12.0)
print("=== v454 zero-command after climb (lab, 0.45 for 5.5s then zero 3s) ===")
run("lab", 0.45, 8.5, vstop=5.5)
print("=== v454 old stone steps vx=1.2 ===")
run("stones", 1.2, 8.0)
