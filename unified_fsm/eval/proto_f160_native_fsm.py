"""Prototype: new unified FSM on F160 native env assets (delivery sim/robot.xml + harness plant).
Build F160-native stair world (7 lanes) and test F160 walk/stand in it.
"""
import sys, os, math, json
sys.path.insert(0, "/home/robot/AS2W-Agent-1218/handoff-F160-r1/final/AS2W-v453-F160-SIM_ONLY-r1/sim")
import numpy as np, mujoco
import harness_mj as H

PKG = "/home/robot/AS2W-Agent-1218/handoff-F160-r1/final/AS2W-v453-F160-SIM_ONLY-r1"
POLICY = PKG + "/policy.onnx"
WORLD = "/tmp/f160_native_fsm_world.xml"

# lane: x0 (start base x), y, next riser x (first), risers [], tread, width, platform_len, ramp_len, gap
LANES = {
    "native4": dict(x0=0.3, y=0.0, first=1.3, risers=[0.16] * 4, tread=0.30, width=1.6, plen=3.0, ramp=1.5, gap=0.0),
    "native10": dict(x0=0.3, y=4.0, first=1.3, risers=[0.16] * 10, tread=0.30, width=1.6, plen=3.0, ramp=2.0, gap=0.0),
    "lab": dict(x0=0.0, y=-3.0, first=1.0, risers=[0.17, 0.15, 0.15, 0.13], tread=0.30, width=1.2, plen=0.4, ramp=3.0, gap=0.0),
    "long": dict(x0=-5.2, y=-6.0, first=-4.2, risers=[0.15] * 9, tread=0.30, width=1.6, plen=0.8, ramp=2.0, gap=0.0),
    "flightC": dict(x0=-10.35, y=-8.2, first=-9.35, risers=[0.08, 0.16, 0.24], tread=0.30, width=1.6, plen=0.8, ramp=1.5, gap=0.15),
    "flightB": dict(x0=-10.35, y=-10.4, first=-9.35, risers=[0.06, 0.12, 0.18], tread=0.30, width=1.6, plen=0.8, ramp=1.5, gap=0.15),
    "wide": dict(x0=1.5, y=-12.6, first=2.5, risers=[0.16] * 5, tread=0.70, width=2.0, plen=0.8, ramp=2.0, gap=0.0),
    "flat": dict(x0=-6.0, y=0.0, first=1.3, risers=[0.16] * 4, tread=0.30, width=1.6, plen=3.0, ramp=1.5, gap=0.0),
}
MU = 1.0


def build_world():
    import xml.etree.ElementTree as ET
    tree, root, world = H._base_tree()
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05", pos="0 0 0",
                  friction="%f 0.005 0.0001" % MU, rgba="0.30 0.32 0.35 1", contype="1", conaffinity="1", solref="0.007 1")
    for lane, g in LANES.items():
        xk = g["first"]; hk = 0.0; y = g["y"]; w = g["width"]
        for k, dk in enumerate(g["risers"]):
            hk += dk
            H._box(world, "%s_step%d" % (lane, k + 1), xk + g["tread"] / 2, y, hk / 2, g["tread"], w, hk, mu=MU)
            xk += g["tread"]
        top_h = hk
        x0 = xk + g["gap"]
        if g["plen"] > 0:
            H._box(world, "%s_platform" % lane, x0 + g["plen"] / 2, y, top_h / 2, g["plen"], w, top_h, mu=MU, rgba="0.50 0.42 0.30 1")
        if g["ramp"] > 0:
            L = math.hypot(g["ramp"], top_h)
            th = math.atan2(top_h, g["ramp"])
            t = 0.05
            c = (x0 + g["plen"] + g["ramp"] / 2 + math.sin(th) * t / 2, y, top_h / 2 - math.cos(th) * t / 2)
            H._box(world, "%s_ramp" % lane, c[0], c[1], c[2], L, w, t, mu=MU, rgba="0.42 0.36 0.28 1",
                   quat=[math.cos(th / 2), 0.0, math.sin(th / 2), 0.0])
    H._lights(world)
    H._patch_robot(root, MU)
    return H._write(tree, WORLD)


def set_leg_gains(sim, kp, kd):
    eff = {"hip": 60.0, "thigh": 60.0, "calf": 90.0, "foot": 15.0}
    for n in H.LEGS:
        aid = sim.aid[n]
        sim.model.actuator_gainprm[aid, 0] = kp
        sim.model.actuator_biasprm[aid, 1] = -kp
        sim.model.actuator_biasprm[aid, 2] = -kd
        sim.model.actuator_forcerange[aid] = [-eff[n.split("_")[-1]], eff[n.split("_")[-1]]]


def up_of(sim):
    return float(-sim.parts()[1][2])


def lane_run(name, fwd=0.45, yaw=0.0, drive=5.0, secs=None, stand_kp=200.0, stand_kd=4.0, stand_secs=2.5, print_only=False):
    g = LANES[name]
    c = H.CONTRACTS["stair_r1_cmd1"]
    sim = H.StrictRunner(WORLD, c)
    pilot = H.ExpertPilot(sim, POLICY, c)
    sim.reset(x=g["x0"], y=g["y"], z=H.RESET_Z, yaw=yaw)
    pilot.reset()
    upmin = 1.0; tiltmax = 0.0; xmax = -99; zmax = 0.0; top_t = None; fall = None
    xs = []; zs = []
    top_h = sum(g["risers"]); x_min = g["first"] + (len(g["risers"]) - 1) * g["tread"] - 0.15
    # 30 zero settle (contract) with normal walk gains
    for _ in range(30):
        o = pilot.step((0.0, 0.0, 0.0))
        up = up_of(sim); upmin = min(upmin, up)
    yaw_ref = yaw
    nsteps = int(round(drive / 0.02)) if secs is None else int(round(secs / 0.02))
    succ = 0.0
    for k in range(nsteps):
        yaw_now = sim.yaw()
        wz = float(np.clip(1.0 * (yaw_ref - yaw_now), -0.6, 0.6))
        pilot.step((fwd, 0.0, wz))
        p = sim.root_xyz(); up = up_of(sim); tilt = sim.tilt_deg()
        upmin = min(upmin, up); tiltmax = max(tiltmax, tilt); xmax = max(xmax, float(p[0])); zmax = max(zmax, float(p[2]))
        xs.append(float(p[0])); zs.append(float(p[2]))
        wp = sim.wheel_pos()
        top_ok = all(wp[l][2] > top_h + H.WHEEL_R - 0.05 and wp[l][0] > x_min for l in ("FL", "FR", "RL", "RR"))
        succ = succ + 0.02 if top_ok else 0.0
        if succ >= 0.30 - 1e-9 and top_t is None:
            top_t = (k + 1) * 0.02
        if up < 0.45 and fall is None:
            fall = (k + 1) * 0.02
        if fall is not None:
            break
    # handover to stand: kp200/kd4 hold DEFAULT_POS
    set_leg_gains(sim, stand_kp, stand_kd)
    up_min_s = 1.0; end = None
    if not print_only:
        for _ in range(int(round(stand_secs / 0.02))):
            sim.apply_targets(H.DEFAULT_POS.copy(), np.zeros(16))
            sim.step(4)
            up = up_of(sim); upmin = min(upmin, up); up_min_s = min(up_min_s, up); tiltmax = max(tiltmax, sim.tilt_deg())
        end = sim.root_xyz()
    ok = top_t is not None and fall is None and upmin > 0.8
    print("%-9s yaw%+3.0f fwd=%.2f drive=%.1f -> top=%s top_t=%s fall=%s xmax=%+.2f zmax=%.2f up_min=%.2f tilt=%.1f | stand: end=(%+.2f,%+.2f,%.2f) up_start=%.2f up_min=%.2f" % (
        name, np.degrees(yaw), fwd, drive, top_t is not None, top_t and round(top_t, 2), fall,
        xmax, zmax, upmin, tiltmax, *(end if end is not None else (0, 0, 0)), upmin, up_min_s), flush=True)


def stand_hold(kp, kd, secs=3.0):
    c = H.CONTRACTS["stair_r1_cmd1"]
    sim = H.StrictRunner(WORLD, c); pilot = H.ExpertPilot(sim, POLICY, c)
    sim.reset(x=LANES["flat"]["x0"], y=0.0, z=H.RESET_Z, yaw=0.0); pilot.reset()
    set_leg_gains(sim, kp, kd)
    upmin = 1.0; tilt = 0.0
    for _ in range(int(round(secs / 0.02))):
        sim.apply_targets(H.DEFAULT_POS.copy(), np.zeros(16)); sim.step(4)
        upmin = min(upmin, up_of(sim)); tilt = max(tilt, sim.tilt_deg())
    p = sim.root_xyz()
    print("stand hold kp=%.0f kd=%.0f %.1fs: end=(%+.2f,%+.2f,%.2f) up_min=%.3f tilt_max=%.1f" % (kp, kd, secs, p[0], p[1], p[2], upmin, tilt), flush=True)


if __name__ == "__main__":
    build_world()
    print("=== stand hold (new native plant, default pose hold) ===")
    for kp, kd in ((55.0, 2.0), (200.0, 4.0)):
        stand_hold(kp, kd, 3.0)
    print("=== F160 key-walk in new world: fwd sweep ===")
    for lane, drives in (("native4", {0.45: 4.0, 0.60: 3.5}), ("native10", {0.45: 7.0, 0.60: 6.0}),
                         ("lab", {0.45: 4.6, 0.60: 4.3}), ("wide", {0.45: 9.0, 0.60: 8.5}),
                         ("long", {0.45: 6.6, 0.60: 6.2}), ("flightB", {0.45: 7.2, 0.60: 7.0}),
                         ("flightC", {0.45: 6.6, 0.60: 6.2})):
        for fwd, d in drives.items():
            lane_run(lane, fwd=fwd, drive=d, stand_secs=2.6)
    print("=== lab yaw offset ===")
    for yaw in (10.0, -10.0):
        lane_run("lab", fwd=0.45, yaw=math.radians(yaw), drive=4.6)
        lane_run("lab", fwd=0.60, yaw=math.radians(yaw), drive=4.3)
