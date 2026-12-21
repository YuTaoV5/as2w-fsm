"""Sweep key-v F160 + 8-at-top timings in the new F160-native world (all lanes)."""
import sys, math
sys.path.insert(0, "/home/robot")
import numpy as np
import proto_f160_native_fsm as P
import harness_mj as H


def run(name, fwd, yaw_deg, drive, stand_secs=2.6):
    g = P.LANES[name]
    c = H.CONTRACTS["stair_r1_cmd1"]
    sim = H.StrictRunner(P.WORLD, c)
    pilot = H.ExpertPilot(sim, P.POLICY, c)
    yaw = math.radians(yaw_deg)
    sim.reset(x=g["x0"], y=g["y"], z=H.RESET_Z, yaw=yaw); pilot.reset()
    upmin = 1.0; tiltmax = 0.0; top_t = None; fall = None
    top_h = sum(g["risers"]); x_min = g["first"] + (len(g["risers"]) - 1) * g["tread"] - 0.15
    for _ in range(30):
        pilot.step((0.0, 0.0, 0.0)); upmin = min(upmin, P.up_of(sim))
    yaw_ref = yaw; succ = 0.0
    for k in range(int(round(drive / 0.02))):
        wz = float(np.clip(1.0 * (yaw_ref - sim.yaw()), -0.6, 0.6))
        pilot.step((fwd, 0.0, wz))
        up = P.up_of(sim); upmin = min(upmin, up); tiltmax = max(tiltmax, sim.tilt_deg())
        wp = sim.wheel_pos()
        top_ok = all(wp[l][2] > top_h + H.WHEEL_R - 0.05 and wp[l][0] > x_min for l in ("FL", "FR", "RL", "RR"))
        succ = succ + 0.02 if top_ok else 0.0
        if succ >= 0.30 - 1e-9 and top_t is None:
            top_t = (k + 1) * 0.02
        if up < 0.45 and fall is None:
            fall = (k + 1) * 0.02
            break
    # FS handover
    P.set_leg_gains(sim, 200.0, 4.0)
    up_s = 1.0
    if fall is None:
        for _ in range(int(round(stand_secs / 0.02))):
            sim.apply_targets(H.DEFAULT_POS.copy(), np.zeros(16)); sim.step(4)
            up = P.up_of(sim); upmin = min(upmin, up); up_s = min(up_s, up); tiltmax = max(tiltmax, sim.tilt_deg())
    p = sim.root_xyz()
    # platform bounds (for evaluation only)
    xk = g["first"] + len(g["risers"]) * g["tread"]
    plat0 = xk + g["gap"]; plat1 = plat0 + g["plen"]
    on_plat = abs(p[1] - g["y"]) < g["width"] / 2 - 0.03 and p[2] > top_h + 0.30 and (x_min - 0.30) < p[0] < plat1 + 0.45
    ok = top_t is not None and fall is None and upmin > 0.75 and up_s > 0.90 and on_plat
    print("%-8s yaw%+3.0f fwd=%.2f d=%.2f -> %-4s top_t=%s fall=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_fs=%.2f plat=[%.1f,%.1f] ztop=%.2f" % (
        name, yaw_deg, fwd, drive, "OK" if ok else "FAIL", top_t and round(top_t, 2), fall and round(fall, 2),
        p[0], p[1], p[2], upmin, up_s, plat0, plat1, top_h), flush=True)
    return ok


if __name__ == "__main__":
    P.build_world()
    cases = [
        ("native4", 0.0, [3.6, 3.8, 4.0]),
        ("native10", 0.0, [5.6, 5.8, 6.0]),
        ("lab", 0.0, [3.6, 3.8, 4.0]),
        ("lab", 10.0, [3.5, 3.7, 3.9]),
        ("lab", -10.0, [3.6, 3.8, 4.0]),
        ("wide", 0.0, [8.1, 8.3, 8.5, 8.7]),
        ("wide", 10.0, [8.2, 8.4, 8.6]),
        ("long", 0.0, [5.5, 5.7, 5.9, 6.1]),
        ("long", 10.0, [5.6, 5.8, 6.0]),
        ("flightB", 0.0, [3.5, 3.7, 3.9, 4.1]),
        ("flightC", 0.0, [3.5, 3.7, 3.9, 4.1]),
    ]
    for fwd in (0.45, 0.60):
        print("===== FWD=%.2f =====" % fwd)
        for nm, yaw, drives in cases:
            for d in drives:
                run(nm, fwd, yaw, d)
