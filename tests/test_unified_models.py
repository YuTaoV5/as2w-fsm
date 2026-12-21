"""Unified-model ("合一模型") key switching + no-scene-logic audit (SIM_ONLY).

Models (both stick-driven, selected ONLY by key; no approach alignment/centering,
no stair/scene recognition, no auto handover, no world-position gates):
  * v449  : 合一模型 v449 (default; 342 obs + memory 4; flat/steer/reverse/slope/stairs; kd1)
  * F160  : 合一模型 F160 (v453 F160; 342 obs; forward/up-stairs only; kp55/kd2 wheel)
Keys/Labels: 2 / FLATWALK -> v449;  v / R3 / F160WALK -> F160;  8 -> FACTORY_STAND.
F160 model contract: 30 zero-command settle on entry; stick vx 0..1.2 -> F160 vx 0..0.60;
vy/wz not sent (F160 cannot strafe/turn/reverse in the FSM world); body-yaw heading hold
wz=clip(1.0*(entry_yaw - yaw), +-0.6) (IMU yaw only; --no-f160-heading-hold disables).
F160 has no zero-command stop (creeps ~0.47 m/s): stop with 8 (FS; stable at stair tops)
or 2 (v449 holds at zero).
Physics profile: F160WALK switches model.opt to the F160 eval contract (5 ms implicitfast,
elliptic, impratio 10) and restores the FSM default (1.25 ms Euler) on leaving
(--f160-plant fsm forces FSM default for F160).  Wheel contact loads count wheel vs ALL
terrain (world + static stair bodies; robot self-contacts excluded) -- fixed 2026-12-21.

Run on P3: cd /home/robot/as2w_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
           python tests/test_unified_models.py
"""
import io
import json
import os
import sys
import tokenize

import numpy as np
import mujoco

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, _ROOT)
import as2w_fsm as A

F160_DIR = os.path.join(_ROOT, "policies", "f160_v453")
POLICY = os.path.join(F160_DIR, "policy.onnx")
GOLDEN = os.path.join(F160_DIR, "golden.json")

N_OK = 0
N_FAIL = 0


def report(label, ok, msg):
    global N_OK, N_FAIL
    N_OK += int(ok); N_FAIL += int(not ok)
    print("%-48s %-4s %s" % (label, "OK" if ok else "FAIL", msg), flush=True)
    return ok


# ---------------------------------------------------------------- golden
def golden_parity():
    from f160_stair import F160StairPolicy
    cases = json.load(open(GOLDEN, encoding="utf-8"))
    assert len(cases) == 120, len(cases)
    pol = F160StairPolicy(POLICY)
    err = {}
    for r in cases:
        i = r["input"]
        got = pol.act(i["gyro"], i["gravity"], i["cmd"], i["q"], i["dq"], i["load"])
        exp = r["expected"]
        for k in ("obs", "raw", "applied", "q_target", "wheel_target"):
            e = float(np.max(np.abs(np.asarray(got[k]) - np.asarray(exp[k]))))
            err[k] = max(err.get(k, 0.0), e)
    assert all(v < 1e-4 for v in err.values()), err
    print("[f160] GOLDEN PARITY PASS 120 frames; max abs err:",
          {k: round(v, 9) for k, v in err.items()}, flush=True)


# ---------------------------------------------------------------- FSM harness
class Args:
    pass


def build(f160=True):
    a = Args()
    a.root = _ROOT
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = os.environ.get("AS2W_TEST_SCENE", "flat/as2w_scene.xml")
    a.flat_policy = "v449"
    a.no_heading_assist = True
    a.heading_assist = False
    a.no_lateral_feedback = False
    a.no_f160 = not f160
    a.no_f160_heading_hold = False
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    fsm.F160_ENABLED = bool(f160)
    return sim, skills, fsm


def place(sim, x, y, yaw=0.0):
    d = sim.data
    d.qpos[:3] = [x, y, 0.45593]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)


def run_fsm(x0, y0, yaw_deg, events, secs, f160=True):
    """events: list of (t, 'cmd', (vx,vy,wz)) or (t, 'req', state_name)."""
    sim, skills, fsm = build(f160=f160)
    place(sim, x0, y0, np.deg2rad(yaw_deg))
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    ev = sorted(events, key=lambda e: e[0])
    k = 0; cmd = np.zeros(3); states = []; ups = []; xs = []; ys = []; zs = []; yaws = []
    for i in range(int(round(secs / 0.02))):
        t = (i + 1) * 0.02
        while k < len(ev) and ev[k][0] <= t + 1e-9:
            _, kind, val = ev[k]; k += 1
            if kind == "cmd":
                cmd = np.array(val, float)
            elif kind == "req":
                fsm.request(val)
        out = fsm.step(cmd); sim.apply(out); sim.step()
        p = sim.base_pos()
        states.append(fsm.name); ups.append(float(sim.upright()))
        xs.append(float(p[0])); ys.append(float(p[1])); zs.append(float(p[2]))
        yaws.append(np.degrees(fsm.skills[fsm.name]._yaw()) if hasattr(fsm.skills[fsm.name], "_yaw") else 0.0)
    p = sim.base_pos()
    return dict(sim=sim, fsm=fsm, skills=skills, states=states, seen=set(states), ups=ups,
                xs=xs, ys=ys, zs=zs, yaws=yaws, end=(float(p[0]), float(p[1]), float(p[2])),
                up_min=min(ups), up_end=float(sim.upright()), name=fsm.name)


# top geometry is for TEST EVALUATION ONLY (not used by the state machine)
TOPS = {
    "lab": (0.60, 1.75, 2.60, -3.0, 0.60),
    "wide": (0.80, 5.15, 6.80, -10.2, 1.00),
    "long": (1.35, -1.95, -0.70, -5.2, 0.80),
    "flightB": (0.24, -8.90, -7.50, -2.0, 0.80),
    "flightC": (0.32, -8.90, -7.50, -6.2, 0.80),
}


def test_f160_stairs():
    """F160 key -> W forward/up -> 8 at top: state must hand over to FS and stand on plateau."""
    runs = [
        # drive = press 8 just after the top (the state machine has no top detection; timing is
        # the user's job).  Times are from timing sweeps with the native F160 plant profile +
        # full-W=0.60; e.g. flightC at x0=-10.2..-10.65 is accepted for drives 5.8-7.0 s.
        ("lab", -0.3, -3.0, 0.0, 4.50),
        ("lab", -0.3, -3.0, 10.0, 4.50),
        ("lab", -0.3, -3.0, -10.0, 4.50),
        ("wide", 1.2, -10.2, 0.0, 8.90),
        ("wide", 1.2, -10.2, 10.0, 8.90),
        ("long", -5.5, -5.2, 0.0, 6.40),
        ("long", -5.5, -5.2, 10.0, 6.30),
        ("flightB", -10.65, -2.0, 0.0, 7.20),
        ("flightC", -10.50, -6.2, 0.0, 6.60),
        ("flightC", -10.35, -6.2, 0.0, 6.20),
    ]
    for name, x0, y0, yaw, drive in runs:
        top_h, xmin, ramp_x, yc, half = TOPS[name]
        ev = [(0.02, "req", "F160WALK"), (0.02, "cmd", (1.2, 0.0, 0.0)),
              (drive, "req", "FACTORY_STAND"), (drive, "cmd", (0.0, 0.0, 0.0))]
        r = run_fsm(x0, y0, yaw, ev, drive + 2.6)
        p = r["end"]
        ok = ("F160WALK" in r["seen"] and "PASSIVE" not in r["seen"] and r["name"] == "FACTORY_STAND"
              and r["up_min"] > 0.70 and r["up_end"] > 0.95
              and p[2] > top_h + 0.30 and (xmin - 0.45) < p[0] < (ramp_x + 0.15)
              and abs(p[1] - yc) < half - 0.03)
        report("F160 key+W -> 8 on %s (x0=%.1f yaw=%+.0f, drive %.1fs)" % (name, x0, yaw, drive), ok,
               "end=(%+.2f,%+.2f,%.2f) %s up_min=%.2f up_end=%.2f" % (p[0], p[1], p[2], r["name"], r["up_min"], r["up_end"]))


def test_f160_to_v449():
    """F160 at top -> key 2 (v449 model, zero stick): holds position, no fall."""
    ev = [(0.02, "req", "F160WALK"), (0.02, "cmd", (1.2, 0.0, 0.0)),
          (4.5, "req", "FLATWALK"), (4.5, "cmd", (0.0, 0.0, 0.0))]
    r = run_fsm(-0.3, -3.0, 0.0, ev, 7.0)
    p = r["end"]
    moved = abs(p[0] - r["xs"][int(4.5 / 0.02)])
    ok = (r["name"] == "FLATWALK" and "F160WALK" in r["seen"] and r["up_min"] > 0.80
          and r["up_end"] > 0.95 and p[2] > 0.95 and moved < 0.35)
    report("F160 top -> key 2 (v449) zero stick holds", ok,
           "end=(%+.2f,%+.2f,%.2f) %s moved=%.2f up_min=%.2f" % (p[0], p[1], p[2], r["name"], moved, r["up_min"]))


def test_f160_flat():
    """F160 on flat: forward; zero-stick creep (no stop); no reverse/turn/strafe; stable."""
    # forward
    ev = [(0.02, "req", "F160WALK"), (0.02, "cmd", (1.2, 0.0, 0.0))]
    r = run_fsm(4.8, -8.0, 0.0, ev, 3.0)
    p = r["end"]; dx = p[0] - 4.8; dy = p[1] + 8.0
    report("F160 flat forward W 3s", r["name"] == "F160WALK" and r["up_min"] > 0.95 and dx > 0.8 and abs(dy) < 0.15,
           "dx=%+.2f dy=%+.2f z=%.2f up_min=%.2f" % (dx, dy, p[2], r["up_min"]))
    # zero stick: creeps forward (documented: no zero-command stop)
    ev = [(0.02, "req", "F160WALK")]
    r = run_fsm(4.8, -8.0, 0.0, ev, 3.0)
    p = r["end"]; dx = p[0] - 4.8
    report("F160 zero stick creeps forward (no stop; documented)", r["name"] == "F160WALK" and r["up_min"] > 0.95 and dx > 0.5,
           "dx=%+.2f (expected creep ~0.47 m/s) up_min=%.2f" % (dx, r["up_min"]))
    # reverse stick: F160 never reverses; it clamps vx>=0 -> stays stable & no backward motion
    ev = [(0.02, "req", "F160WALK"), (0.02, "cmd", (-0.8, 0.0, 0.0))]
    r = run_fsm(8.0, -8.0, 0.0, ev, 2.5)
    p = r["end"]; dx = p[0] - 8.0
    # native physics profile: zero/reverse stick creeps forward with wobble (up_min ~0.69) but does not fall
    report("F160 reverse stick: no reverse (clamped), no fall", r["name"] == "F160WALK" and r["up_min"] > 0.55 and dx > -0.05 and r["up_end"] > 0.55,
           "dx=%+.2f (forward creep, not reverse) up_min=%.2f up_end=%.2f" % (dx, r["up_min"], r["up_end"]))
    # turn stick: no yaw change (F160 cannot turn) & stable
    ev = [(0.02, "req", "F160WALK"), (0.02, "cmd", (0.0, 0.0, 0.8))]
    r = run_fsm(6.0, -8.0, 0.0, ev, 2.5)
    p = r["end"]; dyaw = r["yaws"][-1] - r["yaws"][0]
    report("F160 turn stick: ignored (no yaw change), stable", r["name"] == "F160WALK" and r["up_min"] > 0.9 and abs(dyaw) < 8.0,
           "dyaw=%+.1fdeg dx=%+.2f up_min=%.2f" % (dyaw, p[0] - 6.0, r["up_min"]))
    # strafe stick: no lateral motion
    ev = [(0.02, "req", "F160WALK"), (0.02, "cmd", (0.0, 0.4, 0.0))]
    r = run_fsm(6.0, -8.0, 0.0, ev, 2.5)
    p = r["end"]; dy = p[1] + 8.0
    report("F160 strafe stick: ignored (no lateral motion), stable", r["name"] == "F160WALK" and r["up_min"] > 0.9 and abs(dy) < 0.15,
           "dy=%+.2f dx=%+.2f up_min=%.2f" % (dy, p[0] - 6.0, r["up_min"]))


def test_v449_to_f160():
    """Model switch while walking: v449 (W) -> key v -> F160; must not fall; stick stays held."""
    ev = [(0.02, "cmd", (1.2, 0.0, 0.0)), (1.4, "req", "F160WALK")]
    r = run_fsm(4.8, -8.0, 0.0, ev, 4.3)
    p = r["end"]
    ok = ("F160WALK" in r["seen"] and "FLATWALK" in r["seen"] and r["name"] == "F160WALK"
          and r["up_min"] > 0.90 and p[0] > 6.2)
    report("v449(W) -> key v -> F160 while walking", ok,
           "end=(%+.2f,%+.2f,%.2f) up_min=%.2f states=%s" % (p[0], p[1], p[2], r["up_min"], sorted(r["seen"])))


def test_v449_raw():
    """v449 model WITHOUT any auto assist: W=1.2 raw; climbs wide/long/flightB and lab x0=-0.3."""
    runs = [("lab", -0.3, -3.0, 10.0, 0.60, 2.6),
            ("wide", 1.2, -10.2, 13.0, 0.80, 6.8),
            ("long", -5.5, -5.2, 11.0, 1.35, -0.7),
            ("flightB", -10.65, -2.0, 12.0, 0.24, -7.5)]
    for name, x0, y0, secs, top_h, x_end in runs:
        ev = [(0.02, "cmd", (1.2, 0.0, 0.0))]
        r = run_fsm(x0, y0, 0.0, ev, secs)
        ok = ("FLATWALK" in r["seen"] and "F160WALK" not in r["seen"] and "PASSIVE" not in r["seen"]
              and max(r["zs"]) > top_h + 0.30 and max(r["xs"]) > (TOPS[name][1] + 0.4))
        report("v449 raw (no assist) %s W=1.2" % name, ok,
               "xmax=%+.2f zmax=%.2f up_min=%.2f state=%s" % (max(r["xs"]), max(r["zs"]), r["up_min"], r["name"]))


def test_plant_profile():
    """F160WALK uses the F160 eval physics profile; leaving restores the FSM default."""
    r = run_fsm(4.8, -8.0, 0.0, [(0.02, "req", "F160WALK")], 0.4)
    o = r["sim"].model.opt
    inside = (abs(o.timestep - 0.005) < 1e-9 and int(o.integrator) == 3 and int(o.cone) == 1 and abs(o.impratio - 10.0) < 1e-9
              and r["name"] == "F160WALK")
    r2 = run_fsm(4.8, -8.0, 0.0, [(0.02, "req", "F160WALK"), (0.20, "req", "FACTORY_STAND")], 0.6)
    o2 = r2["sim"].model.opt
    back = (abs(o2.timestep - 0.00125) < 1e-9 and int(o2.integrator) == 0 and int(o2.cone) == 0 and abs(o2.impratio - 1.0) < 1e-9
            and r2["name"] == "FACTORY_STAND")
    report("F160WALK plant profile (5 ms implicitfast/elliptic/impratio10) + restore", inside and back,
           "F160: dt=%.5f integ=%d cone=%d impr=%.1f | after FS: dt=%.5f integ=%d cone=%d impr=%.1f" % (
               o.timestep, o.integrator, o.cone, o.impratio, o2.timestep, o2.integrator, o2.cone, o2.impratio))


def test_disabled():
    ev = [(0.02, "req", "F160WALK"), (0.02, "cmd", (1.2, 0.0, 0.0))]
    r = run_fsm(4.8, -8.0, 0.0, ev, 2.0, f160=False)
    # v ignored; with W held the default v449 model simply walks on (no F160, no fall).
    report("--no-f160: key v ignored (v449 default, no F160)",
           "F160WALK" not in r["seen"] and r["up_min"] > 0.90 and r["end"][0] > 5.6,
           "states=%s end=(%+.2f,%+.2f) up_min=%.2f" % (sorted(r["seen"]), r["end"][0], r["end"][1], r["up_min"]))


# ---------------------------------------------------------------- static audit
FORBIDDEN = ["_stair_info", "_stair_context", "_stair_assist", "_f160_stair_trigger", "_stair_kind",
             "stair_locked", "zero_latch", "f160_arm", "STAIR_ALIGN", "STAIR_VX", "F160STAIR",
             "F160_TOP", "F160_ENTRY_X", "F160_FIRST_X", "F160_KINDS", "F160_AUTO",
             "F160_APPROACH_VX", "F160_YAW_TOL", "F160_LAT_TOL", "F160_SETTLE_S", "F160_WHEEL_R",
             "approach", "no_stair_assist", "no_f160_auto"]


def _tokens(src):
    toks = []
    for t in tokenize.generate_tokens(io.StringIO(src).readline):
        if t.type in (tokenize.COMMENT, tokenize.STRING, tokenize.NL, tokenize.NEWLINE,
                      tokenize.INDENT, tokenize.DEDENT, tokenize.ENCODING):
            continue
        toks.append(t.string)
    return toks


def _class_block(src, name, next_marker):
    i0 = src.index("class %s" % name)
    i1 = src.index(next_marker, i0 + 1)
    return src[i0:i1]


def test_static_audit():
    src = open(os.path.join(_ROOT, "as2w_fsm.py"), encoding="utf-8").read()
    toks = _tokens(src)
    idents = {t for t in toks if t.isidentifier()}
    bad = sorted(set(FORBIDDEN) & idents)
    # FSM state machine block: no world position / geometry access at all
    fsm_block = _class_block(src, "FSM", "class MotionLog")
    fsm_id = {t for t in _tokens(fsm_block) if t.isidentifier()}
    geo = sorted(fsm_id & {"base_pos", "xpos", "geom_xpos", "geom_pos", "data"})  # 'data' used only for qvel/upright
    geo = [g for g in geo if g in ("base_pos", "xpos", "geom_xpos", "geom_pos")]
    # F160 model block: body-observable only (no world xy / geometry)
    f160_block = _class_block(src, "F160Walk", "class FSM")
    f160_id = {t for t in _tokens(f160_block) if t.isidentifier()}
    f160_geo = sorted(f160_id & {"base_pos", "xpos", "geom_xpos", "geom_pos"})
    f160_worldxy = ("qpos[:3]" in f160_block.replace(" ", ""))
    ok = (not bad) and (not geo) and (not f160_geo) and (not f160_worldxy)
    report("static audit: no scene/geometry/auto identifiers in state machine", ok,
           "forbidden_in_file=%s FSM_geo=%s F160_geo=%s F160_worldxy=%s" % (bad, geo, f160_geo, f160_worldxy))


if __name__ == "__main__":
    print("=== 1) F160 golden parity ===")
    golden_parity()
    print("=== 2) static audit (no scene/approach/auto logic) ===")
    test_static_audit()
    print("=== 3) 合一模型 F160 (key v) on stairs -> 8 stand at top ===")
    test_f160_stairs()
    print("=== 4) 合一模型 switching (F160 -> v449; v449 -> F160) ===")
    test_f160_to_v449()
    test_v449_to_f160()
    print("=== 5) 合一模型 F160 on flat (forward / zero creep / no reverse/turn/strafe) ===")
    test_f160_flat()
    print("=== 6) F160 physics profile + restore; 合一模型 v449 raw (no auto assist) ===")
    test_plant_profile()
    test_v449_raw()
    print("=== 7) --no-f160 ===")
    test_disabled()
    print("=== UNIFIED-MODEL SUMMARY: %d OK / %d FAIL ===" % (N_OK, N_FAIL), flush=True)
    sys.exit(0 if N_FAIL == 0 else 1)
