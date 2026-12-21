"""Probe: F160 8-at-top timings + v449 descending stairs / flightB speeds on legacy terrain (F160 plant)."""
import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
import harness_mj as H
from world import LANES, TOPS


def place(f, x, y, z, yaw):
    f.sim.reset(x=x, y=y, z=z, yaw=yaw)
    d = f.sim.data; d.ctrl[:] = 0; d.qacc[:] = 0; d.qacc_warmstart[:] = 0; d.qfrc_applied[:] = 0; d.xfrc_applied[:] = 0; d.time = 0
    mujoco.mj_forward(f.sim.model, d)
    f.f160.reset(); f.v449.reset(); f.state = "READY"


def f160_key(lane, drive, yaw=None):
    f = U.UnifiedFSM(lane=lane, model="f160")
    if yaw is not None:
        f.reset_lane(lane, yaw_deg=yaw)
    f.request("F160WALK")
    ups = []
    for _ in range(int(round(drive / 0.02))):
        tel = f.step((1.2, 0, 0)); ups.append(tel["upright"])
    f.request("FACTORY_STAND")
    for _ in range(int(2.5 / 0.02)):
        tel = f.step(np.zeros(3)); ups.append(tel["upright"])
    e = f.telemetry(); t = TOPS[lane]; g = LANES[lane]
    ok = f.state == "FACTORY_STAND" and min(ups) > 0.72 and e["upright"] > 0.92 and e["z"] > t["top_h"] + 0.30 and abs(e["y"] - g["y0"]) < t["half"] - 0.03 and (t["x_min"] - 0.30) < e["x"] < (t["ramp_x"] + 0.45)
    print("F160 %-8s yaw%+3.0f drive=%.2f -> %s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f state=%s" % (
        lane, 0.0 if yaw is None else yaw, drive, "OK" if ok else "FAIL", e["x"], e["y"], e["z"], min(ups), e["upright"], f.state), flush=True)


def v449_cmd(lane, cmd, secs, x=None, y=None, z=None, yaw=None):
    f = U.UnifiedFSM(lane=lane, model="v449")
    if x is not None:
        place(f, x, y, z, yaw)
    f.request("v449")
    ups = []; p0 = f.sim.root_xyz().copy()
    for _ in range(int(round(secs / 0.02))):
        tel = f.step(np.asarray(cmd, float)); ups.append(tel["upright"])
    p = f.sim.root_xyz()
    print("v449 %-30s -> end=(%+.2f,%+.2f,%.2f) dx=%+.2f dy=%+.2f up_min=%.2f state=%s" % (
        "%s cmd=%s %.1fs" % (lane, cmd, secs), p[0], p[1], p[2], p[0] - p0[0], p[1] - p0[1], min(ups), f.state), flush=True)


print("=== v449 descending stairs (placed at top platform facing -x) ===")
v449_cmd("wide", (1.2, 0, 0), 3.0, x=6.4, y=-10.2, z=0.80 + H.RESET_Z, yaw=math.pi)
v449_cmd("long", (1.2, 0, 0), 4.0, x=-1.1, y=-5.2, z=1.35 + H.RESET_Z, yaw=math.pi)
v449_cmd("flightB", (1.2, 0, 0), 3.0, x=-7.9, y=-2.0, z=0.24 + H.RESET_Z, yaw=math.pi)
v449_cmd("flightC", (1.2, 0, 0), 3.0, x=-7.9, y=-6.2, z=0.32 + H.RESET_Z, yaw=math.pi)
print("=== v449 flightB speeds ===")
for vx in (0.6, 0.8, 1.0, 1.2):
    v449_cmd("flightB", (vx, 0, 0), 10.0)
print("=== v449 flightC speeds ===")
for vx in (0.6, 0.8, 1.0, 1.2):
    v449_cmd("flightC", (vx, 0, 0), 10.0)
print("=== F160 8-at-top timing (legacy terrain, F160 plant) ===")
for lane, drives in (("lab", (4.5, 4.7, 4.9, 5.1)), ("wide", (8.6, 8.8, 9.0, 9.2, 9.4)), ("long", (5.9, 6.1, 6.3, 6.5)),
                     ("flightB", (5.7, 5.9, 6.1, 6.3, 6.5)), ("flightC", (8.6, 8.8, 9.0, 9.2, 9.4))):
    for d in drives:
        f160_key(lane, d)
for yaw, drives in ((10.0, (5.4, 5.6, 5.8, 6.0)), (-10.0, (4.6, 4.8, 5.0, 5.2))):
    for d in drives:
        f160_key("lab", d, yaw=yaw)
