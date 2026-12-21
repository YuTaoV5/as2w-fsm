"""v453 F160 up-stairs policy integration tests (SIM_ONLY).

Run on P3:  cd /home/robot/as2w_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
            python tests/test_f160_stair.py

1) 120-frame golden interface parity (obs 342 / action 16; offline, no MuJoCo).
2) FSM-world end-to-end (current flat/as2w_scene.xml + FSM robot/PD):
   auto handover FLATWALK -> F160STAIR on lab / flightB / wide / long;
   top -> FACTORY_STAND (stable on plateau, held until stick release);
   flightC + stones stay v449; --no-f160 legacy; manual v/R3; zero_latch.
"""
import json
import os
import sys

import numpy as np
import mujoco

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, _ROOT)
import as2w_fsm as A

F160_DIR = os.path.join(_ROOT, "policies", "f160_v453")
POLICY = os.path.join(F160_DIR, "policy.onnx")
GOLDEN = os.path.join(F160_DIR, "golden.json")


# ---------------------------------------------------------------- golden parity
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


def build(f160=True, auto=True):
    a = Args()
    a.root = _ROOT
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = os.environ.get("AS2W_TEST_SCENE", "flat/as2w_scene.xml")
    a.flat_policy = "v449"
    a.no_heading_assist = True
    a.heading_assist = False
    a.no_lateral_feedback = False
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    fsm.F160_ENABLED = bool(f160)
    fsm.F160_AUTO = bool(f160 and auto)
    return sim, skills, fsm


def place(sim, x, y, yaw=0.0):
    d = sim.data
    d.qpos[:3] = [x, y, 0.45593]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)


SC = {  # top_h, x_min, ramp_x, y_center, half_width
    "lab": (0.60, 1.75, 2.60, -3.0, 0.60),
    "flightB": (0.24, -8.90, -7.50, -2.0, 0.80),
    "wide": (0.80, 5.15, 6.80, -10.2, 1.00),
    "long": (1.35, -1.95, -0.70, -5.2, 0.80),
}
N_OK = 0
N_FAIL = 0


def report(label, ok, msg):
    global N_OK, N_FAIL
    N_OK += int(ok); N_FAIL += int(not ok)
    print("%-46s %-4s %s" % (label, "OK" if ok else "FAIL", msg), flush=True)
    return ok


def run_f160(label, kind, x0, y0, yaw_deg=0.0, v=1.0, secs=10.0, mode="auto", manual_stop=False):
    """Auto (or manual v) F160 climb; require F160STAIR seen, top, stable FS on plateau."""
    sim, skills, fsm = build(f160=True, auto=(mode == "auto"))
    place(sim, x0, y0, np.deg2rad(yaw_deg))
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    states = set(); ups = []; xs = []; zs = []; ys = []
    if mode == "manual":
        fsm.request("F160STAIR")
    for k in range(int(round(secs / 0.02))):
        cmd = np.zeros(3) if mode == "manual" else np.array([v, 0.0, 0.0])
        out = fsm.step(cmd); sim.apply(out); sim.step()
        states.add(fsm.name)
        p = sim.base_pos(); ups.append(float(sim.upright())); xs.append(float(p[0])); ys.append(float(p[1])); zs.append(float(p[2]))
    top_h, x_min, ramp_x, yc, half = SC[kind]
    p = sim.base_pos()
    up_min = min(ups); up_end = float(sim.upright())
    end_ok = (fsm.name == "FACTORY_STAND" and float(p[2]) > top_h + 0.30
              and (x_min - 0.55) < float(p[0]) < (ramp_x - 0.05)
              and abs(float(p[1]) - yc) < half - 0.03 and up_end > 0.95)
    ok = ("F160STAIR" in states and "PASSIVE" not in states and up_min > 0.70 and end_ok
          and max(zs) > top_h + 0.30)
    msg = ("states=%s end=%s (%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f xmax=%+.2f zmax=%.2f" % (
        sorted(states), fsm.name, p[0], p[1], p[2], up_min, up_end, max(xs), max(zs)))
    return report(label, ok, msg)


def run_legacy(label, kind, x0, y0, yaw_deg=0.0, v=1.0, secs=10.0, expect="climb", f160=True):
    """Legacy v449 path: F160STAIR must NOT be used; v449 climbs (or flat stays flat)."""
    sim, skills, fsm = build(f160=f160, auto=f160)
    place(sim, x0, y0, np.deg2rad(yaw_deg))
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    states = set(); ups = []; xs = []; zs = []; ys = []
    for k in range(int(round(secs / 0.02))):
        out = fsm.step(np.array([v, 0.0, 0.0])); sim.apply(out); sim.step()
        states.add(fsm.name)
        p = sim.base_pos(); ups.append(float(sim.upright())); xs.append(float(p[0])); ys.append(float(p[1])); zs.append(float(p[2]))
    fell = ("PASSIVE" in states or "GETUP" in states or min(ups) < 0.5)
    no_f160 = "F160STAIR" not in states
    if kind == "lab":
        climbed = max(zs) > 0.95 and max(xs) > 2.6
    elif kind == "flightB":
        climbed = max(zs) > 0.66 and max(xs) > -7.6
    elif kind == "flightC":
        climbed = max(zs) > 0.74 and max(xs) > -7.6
    elif kind == "stones":
        climbed = max(zs) > 0.72 and max(ys) > 3.4
    else:
        climbed = max(zs) < 0.60 and max(xs) > x0 + 1.0
    ok = (not fell) and no_f160 and (climbed if expect == "climb" else True)
    p = sim.base_pos()
    msg = ("states=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f xmax=%+.2f ymax=%+.2f zmax=%.2f" % (
        sorted(states), p[0], p[1], p[2], min(ups), max(xs), max(ys), max(zs)))
    return report(label, ok, msg)


def run_latch():
    """Top -> FS latched while stick held; release; forward on plateau -> FLATWALK (no re-trigger)."""
    sim, skills, fsm = build()
    place(sim, 0.0, -3.0, 0.0)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    for k in range(int(round(10.0 / 0.02))):
        out = fsm.step(np.array([1.08, 0.0, 0.0])); sim.apply(out); sim.step()
    p = sim.base_pos()
    latched = fsm.name == "FACTORY_STAND" and float(p[2]) > 0.9
    x_hold = float(p[0])
    # hold stick 0.5 s: must stay FS (ignored)
    for _ in range(25):
        out = fsm.step(np.array([1.08, 0.0, 0.0])); sim.apply(out); sim.step()
    held = fsm.name == "FACTORY_STAND" and abs(float(sim.base_pos()[0]) - x_hold) < 0.06
    # release 0.3 s: latch clears, still FS
    for _ in range(15):
        out = fsm.step(np.zeros(3)); sim.apply(out); sim.step()
    # forward again on the plateau: FLATWALK (v449, not F160 auto)
    states = set()
    for _ in range(30):
        out = fsm.step(np.array([1.08, 0.0, 0.0])); sim.apply(out); sim.step(); states.add(fsm.name)
    p2 = sim.base_pos()
    ok = latched and held and ("F160STAIR" not in states) and ("FLATWALK" in states) and float(p2[2]) > 0.85
    report("zero_latch: hold FS -> release -> FLATWALK on top", ok,
           "latched=%s held=%s x_hold=%.2f states_after=%s end=(%+.2f,%.2f) up=%.2f" % (
               latched, held, x_hold, sorted(states), p2[0], p2[2], float(sim.upright())))


def run_manual_flat():
    """Manual v on flat: F160STAIR kind=manual; v again -> FACTORY_STAND stable."""
    sim, skills, fsm = build()
    place(sim, 6.0, -8.0, 0.0)
    for _ in range(25):
        sim.apply(fsm.step(np.zeros(3))); sim.step()
    fsm.request("F160STAIR")
    xs = []
    for k in range(int(round(3.0 / 0.02))):
        out = fsm.step(np.zeros(3)); sim.apply(out); sim.step(); xs.append(float(sim.base_pos()[0]))
    s1 = fsm.name; sk = skills["F160STAIR"]
    moved = max(xs) - 6.0
    fsm.request("F160STAIR")      # toggle off -> FACTORY_STAND
    ups = []
    for k in range(int(round(2.0 / 0.02))):
        out = fsm.step(np.zeros(3)); sim.apply(out); sim.step(); ups.append(float(sim.upright()))
    p = sim.base_pos()
    ok = (s1 == "F160STAIR" and sk.kind == "manual" and moved > 0.5 and fsm.name == "FACTORY_STAND"
          and min(ups) > 0.85 and float(p[2]) > 0.35)
    report("manual v on flat: F160STAIR -> v -> FS stable", ok,
           "kind=%s moved=%.2fm state_after=%s z=%.2f up_min=%.2f" % (sk.kind, moved, fsm.name, p[2], min(ups)))


if __name__ == "__main__":
    print("=== 1) golden interface parity ===")
    golden_parity()
    print("=== 2) FSM-world auto handover (F160STAIR -> top -> FACTORY_STAND) ===")
    run_f160("lab auto x0=0.0 yaw 0", "lab", 0.0, -3.0, 0.0, 1.08, 10.0)
    run_f160("lab auto x0=-1.5 (v449 approach) v=1.08", "lab", -1.5, -3.0, 0.0, 1.08, 12.0)
    run_f160("lab x0=-0.5 yaw +15 v=1.08", "lab", -0.5, -3.0, 15.0, 1.08, 12.0)
    run_f160("lab x0=0.2 yaw -20 v=1.08", "lab", 0.2, -3.0, -20.0, 1.08, 11.0)
    run_f160("wide auto x0=1.0 yaw 0 v=1.0", "wide", 1.0, -10.2, 0.0, 1.0, 13.0)
    run_f160("wide x0=1.0 yaw +10 v=1.0", "wide", 1.0, -10.2, 10.0, 1.0, 14.0)
    run_f160("long auto x0=-5.7 yaw 0 v=1.0", "long", -5.7, -5.2, 0.0, 1.0, 11.0)
    run_f160("long x0=-5.2 yaw -15 v=1.0", "long", -5.2, -5.2, -15.0, 1.0, 12.0)
    print("=== 3) legacy paths (must NOT enter F160STAIR) ===")
    run_legacy("lab close x0=0.75 yaw -10 (v449 legacy)", "lab", 0.75, -3.0, -10.0, 1.08, 10.0)
    run_legacy("flightB x0=-11.2 yaw 0 v=1.0 (v449; F160 fragile)", "flightB", -11.2, -2.0, 0.0, 1.0, 12.0)
    run_legacy("flightB x0=-11.2 yaw +10 v=1.0 (v449)", "flightB", -11.2, -2.0, 10.0, 1.0, 13.0)
    run_legacy("flightB x0=-11.2 yaw -10 v=1.0 (v449)", "flightB", -11.2, -2.0, -10.0, 1.0, 13.0)
    run_legacy("flightB x0=-11.2 v=0.44 (v449)", "flightB", -11.2, -2.0, 0.0, 0.44, 14.0)
    run_legacy("flightC x0=-11.2 yaw 0 v=1.0 (v449)", "flightC", -11.2, -6.2, 0.0, 1.0, 12.0)
    run_legacy("flightC x0=-11.2 yaw +10 v=1.0 (v449)", "flightC", -11.2, -6.2, 10.0, 1.0, 12.0)
    run_legacy("stones yaw 0 v=1.0 (v449)", "stones", -4.2, -0.6, 90.0, 1.0, 10.0)
    run_legacy("--no-f160: lab x0=0.0 v=1.08 (v449)", "lab", 0.0, -3.0, 0.0, 1.08, 10.0, f160=False)
    run_legacy("--no-f160: flightB x0=-11.2 v=1.0 (v449)", "flightB", -11.2, -2.0, 0.0, 1.0, 12.0, f160=False)
    run_legacy("flat x=0 y=-1.6 fwd 1.0 (no hijack)", "flat", 0.0, -1.6, 0.0, 1.0, 5.0, expect="flat")
    print("=== 4) manual / latch ===")
    run_f160("manual v: lab x0=0.0 (no stick)", "lab", 0.0, -3.0, 0.0, 0.0, 9.0, mode="manual")
    run_manual_flat()
    run_latch()
    print("=== F160 SUMMARY: %d OK / %d FAIL ===" % (N_OK, N_FAIL), flush=True)
    sys.exit(0 if N_FAIL == 0 else 1)
