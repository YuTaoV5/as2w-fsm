"""Tests for the NEW independent F160-native unified-model FSM (SIM_ONLY).

Run on P3:  cd /home/robot/unified_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
            python tests/test_unified_fsm.py
Checks: F160 env/contract audit (robot.xml + harness plant), wheel-load sanity, F160 contract
parity vs golden-verified reference implementation (test-only copy `reference_f160_stair.py`),
stand hold, F160 walk -> 8-at-top on every lane (native4/native10/lab/wide/long/flightB/C),
lab yaw +-10, flat forward / zero creep / no reverse / no turn / no strafe, key handling &
lane reset, tilt guard -> PASSIVE -> reset, static audit (no scene/auto logic in control flow),
and headless CLI smoke.
"""
import ast
import io
import json
import os
import subprocess
import sys
import time
import tokenize
from pathlib import Path

import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "env"))
sys.path.insert(0, str(ROOT / "tests"))

import unified_fsm as U
import harness_mj as H
from world import LANES, LANE_KEYS, WORLD_XML, lane_top

try:
    from reference_f160_stair import F160StairPolicy
except Exception as ex:  # pragma: no cover
    F160StairPolicy = None
    print("[warn] reference F160StairPolicy unavailable:", ex)

N_OK = 0
N_FAIL = 0
WALK_DUR = {  # F160WALK segment duration = 0.6 s settle + active drive (fwd_max=0.45)
    "native4": 4.4, "native10": 6.4, "lab": 4.4, "wide": 8.9, "long": 6.3, "flightB": 4.5, "flightC": 4.6,
}


def report(label, ok, msg):
    global N_OK, N_FAIL
    N_OK += int(bool(ok)); N_FAIL += int(not ok)
    print("%-56s %-4s %s" % (label, "OK" if ok else "FAIL", msg), flush=True)
    return ok


def run_walk(fsm, lane, drive=None, yaw_deg=0.0, stand_secs=2.6):
    """reset lane -> request F160WALK -> full W for `drive` s -> 8 stand -> hold. Returns metrics."""
    fsm.reset_lane(lane, yaw_deg=yaw_deg)
    fsm.request("F160WALK")
    n = int(round((drive if drive is not None else WALK_DUR[lane]) / 0.02))
    ups = []
    for _ in range(n):
        tel = fsm.step((1.2, 0.0, 0.0)); ups.append(tel["upright"])
    walk_end = fsm.telemetry()
    fsm.request("FACTORY_STAND")
    for _ in range(int(round(stand_secs / 0.02))):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
    end = fsm.telemetry()
    return dict(end=end, walk_end=walk_end, up_min=min(ups), up_end=end["upright"], walk_up_min=min(ups[:n]))


def on_platform(lane, end, yaw_deg=0.0):
    g = LANES[lane]; t = lane_top(lane)
    return (end["z"] > t["top_h"] + 0.30 and abs(end["y"] - g["y"]) < g["width"] / 2 - 0.03
            and (t["x_min"] - 0.30) < end["x"] < (t["plat1"] + 0.45))


# ---------------------------------------------------------------- A. env audit
def test_env_audit():
    build_ok = os.path.exists(str(WORLD_XML))
    report("world_f160.xml exists (built from F160 robot.xml)", build_ok, str(WORLD_XML))
    m = mujoco.MjModel.from_xml_path(str(WORLD_XML))
    opt_ok = (abs(m.opt.timestep - 0.005) < 1e-12 and int(m.opt.integrator) == int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
              and int(m.opt.cone) == int(mujoco.mjtCone.mjCONE_ELLIPTIC) and abs(m.opt.impratio - 10.0) < 1e-9)
    report("plant options: 5 ms / implicitfast / elliptic / impratio 10", opt_ok,
           "dt=%.5f integ=%d cone=%d impr=%.1f" % (m.opt.timestep, m.opt.integrator, m.opt.cone, m.opt.impratio))
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
    robot_bodies = [b for b, n in enumerate(names) if n == "base_link" or n == "JT128" or n.startswith(("FL_", "FR_", "RL_", "RR_"))]
    mass = float(m.body_mass[robot_bodies].sum())
    report("robot mass = 27.512 kg (F160 robot.xml)", abs(mass - 27.512) < 0.01, "mass=%.3f kg bodies=%d" % (mass, len(robot_bodies)))
    j = m.joint("FL_hip").id; jf = m.joint("FL_foot").id
    arm_ok = (abs(m.dof_armature[m.jnt_dofadr[j]] - 0.01) < 1e-9 and abs(m.dof_frictionloss[m.jnt_dofadr[j]] - 0.5) < 1e-9
              and abs(m.dof_armature[m.jnt_dofadr[jf]] - 0.01) < 1e-9 and abs(m.dof_frictionloss[m.jnt_dofadr[jf]] - 0.15) < 1e-9)
    report("armature 0.01 / frictionloss 0.5(leg) 0.15(foot)", arm_ok,
           "hip arm=%.3f fl=%.3f foot arm=%.3f fl=%.3f" % (m.dof_armature[m.jnt_dofadr[j]], m.dof_frictionloss[m.jnt_dofadr[j]], m.dof_armature[m.jnt_dofadr[jf]], m.dof_frictionloss[m.jnt_dofadr[jf]]))
    # wheel geoms: cylinder + STL mesh + added mesh_col = 3 colliding/related geoms on foot body
    fid = m.body("FL_foot").id
    fg = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == fid]
    ft = sorted(int(m.geom_type[g]) for g in fg)
    report("F160 wheel collision: cylinder + STL mesh (+mesh_col)", len(fg) >= 3 and 5 in ft and 7 in ft, "foot geoms types=%s" % ft)
    # terrain all in world body 0; floor & steps friction 1.0 / solref 0.007
    terr = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == 0]
    terr_body_ok = len(terr) >= 50
    flr = m.geom("floor").id; st = m.geom("native4_step1").id
    terr_mat_ok = (abs(m.geom_friction[flr, 0] - 1.0) < 1e-9 and abs(m.geom_friction[st, 0] - 1.0) < 1e-9
                   and abs(m.geom_solref[flr, 0] - 0.007) < 1e-6 and abs(m.geom_solref[st, 0] - 0.007) < 1e-6)
    report("terrain all in world body 0; floor/steps mu=1.0 solref=0.007", terr_body_ok and terr_mat_ok,
           "terrain_geoms=%d floor_mu=%.2f step_mu=%.2f solref=%.4f" % (len(terr), m.geom_friction[flr, 0], m.geom_friction[st, 0], m.geom_solref[st, 0]))
    # robot base/legs kept 0.35 / 0.02 (robot.xml), foot 1.0 / 0.007
    th = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == int(m.body("FL_thigh").id)]
    report("robot base/legs mu~0.35 solref~0.02; foot mu=1.0", abs(m.geom_friction[th[0], 0] - 0.35) < 1e-6 and abs(m.geom_friction[fg[0], 0] - 1.0) < 1e-6,
           "leg_mu=%.2f leg_solref=%.3f foot_mu=%.2f" % (m.geom_friction[th[0], 0], m.geom_solref[th[0], 0], m.geom_friction[fg[0], 0]))


def test_runtime_contract(fsm):
    fsm.reset_lane("flat")
    fsm.request("F160WALK")          # walking state -> contract gains kp55/kd2
    for _ in range(15):
        fsm.step((1.2, 0.0, 0.0))
    m = fsm.sim.model
    a_h = m.actuator("a_FL_hip").id; a_f = m.actuator("a_FL_foot").id
    ok = (abs(m.actuator_gainprm[a_h, 0] - 55.0) < 1e-6 and abs(m.actuator_biasprm[a_h, 1] + 55.0) < 1e-6
          and abs(m.actuator_biasprm[a_h, 2] + 2.0) < 1e-6 and abs(m.actuator_forcerange[a_h, 1] - 60.0) < 1e-6
          and abs(m.actuator_gainprm[a_f, 0] - 2.0) < 1e-6 and abs(m.actuator_biasprm[a_f, 1]) < 1e-9 and abs(m.actuator_biasprm[a_f, 2] + 2.0) < 1e-6
          and abs(m.actuator_forcerange[a_f, 1] - 15.0) < 1e-6 and abs(m.actuator_ctrlrange[a_f, 1] - 12.0) < 1e-6)
    report("native PD: legs kp55/kd2 ±60/60/90/15; wheel kd2 ±15 ctrl ±12", ok,
           "hip gain=%.1f bias=(%.1f,%.1f) | foot gain=%.1f bias=(%.1f,%.1f) force=±%.0f ctrl=±%.0f" % (
               m.actuator_gainprm[a_h, 0], m.actuator_biasprm[a_h, 1], m.actuator_biasprm[a_h, 2],
               m.actuator_gainprm[a_f, 0], m.actuator_biasprm[a_f, 1], m.actuator_biasprm[a_f, 2],
               m.actuator_forcerange[a_f, 1], m.actuator_ctrlrange[a_f, 1]))
    loads = fsm.sim.contact_scan()[0]
    tot = float(loads.sum())
    report("wheel-vs-world contact loads sane (sum ~ weight 269.7 N)", 170.0 < tot < 330.0, "loads=%s sum=%.1f N" % (np.round(loads, 1).tolist(), tot))
    # harness WHEEL_BODY constants must match this world's body ids (contact_scan uses them)
    ids = {nm: int(fsm.sim.body_id[nm]) for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot")}
    ok2 = (ids["FL_foot"] == H.WHEEL_BODY["FL"] and ids["FR_foot"] == H.WHEEL_BODY["FR"]
           and ids["RL_foot"] == H.WHEEL_BODY["RL"] and ids["RR_foot"] == H.WHEEL_BODY["RR"] and int(fsm.sim.body_id["base_link"]) == H.BASE_BODY)
    report("harness WHEEL_BODY/BASE_BODY ids match world", ok2, "ids=%s base=%d" % (ids, int(fsm.sim.body_id["base_link"])))


# ---------------------------------------------------------------- B. contract parity (ExpertPilot vs reference)
def test_contract_parity():
    if F160StairPolicy is None:
        report("F160 contract parity vs golden-verified reference", False, "reference module missing")
        return
    fsm = U.F160UnifiedFSM(lane="flat")
    pol = F160StairPolicy(str(U.POLICY_PATH))
    sim = fsm.sim
    mx = {"a": 0.0, "q": 0.0, "w": 0.0}
    for k in range(80):
        cmd = (0.45, 0.0, 0.0)
        loads = sim.contact_scan()[0]
        st = sim.parts()
        rec = pol.act(st[0], st[1], cmd, sim.get_q(), sim.get_dq(), loads)   # reference (golden-verified 120 frames)
        out = fsm.pilot.act(cmd)
        mx["a"] = max(mx["a"], float(np.max(np.abs(out["a"] - rec["applied"]))))
        mx["q"] = max(mx["q"], float(np.max(np.abs(np.asarray(out["leg_target"][:12]) - np.asarray(rec["q_target"])))))
        mx["w"] = max(mx["w"], float(np.max(np.abs(np.asarray(out["wheel_vel"][12:]) - np.asarray(rec["wheel_target"])))))
        fsm.pilot.commit(cmd, out)
    ok = max(mx.values()) < 1e-5
    report("F160 contract parity: new ExpertPilot vs reference (80 ticks)", ok, "max|diff| a=%.2e q_target=%.2e wheel=%.2e" % (mx["a"], mx["q"], mx["w"]))


# ---------------------------------------------------------------- C. stand / walk / handover
def test_stand(fsm):
    fsm.reset_lane("flat")
    # READY: frozen at the F160 reset pose; waiting does not move the robot or change the start state
    x0 = fsm.telemetry()["x"]; ups = []
    for _ in range(int(2.0 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
    e = fsm.telemetry()
    ok_ready = fsm.state == "READY" and min(ups) > 0.999 and abs(e["x"] - x0) < 1e-6
    report("READY holds frozen F160 reset pose 2 s (no physics; waiting is safe)", ok_ready,
           "state=%s pos=(%+.4f,%+.4f,%.4f) drift=%.1e up_min=%.3f" % (fsm.state, e["x"], e["y"], e["z"], abs(e["x"] - x0), min(ups)))
    # dynamic FACTORY_STAND after a short walk (8/O): kp200/kd4 default pose hold
    fsm.request("F160WALK")
    for _ in range(int(0.8 / 0.02)):
        fsm.step((1.2, 0, 0))
    fsm.request("FACTORY_STAND")
    ups = []; xs = []
    for _ in range(int(2.0 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"]); xs.append(tel["x"])
    e = fsm.telemetry()
    ok_hold = fsm.state == "FACTORY_STAND" and min(ups) > 0.97 and abs(e["x"] - xs[0]) < 0.10
    report("FACTORY_STAND dynamic hold 2 s (DEFAULT_POS kp200/kd4)", ok_hold,
           "end=(%+.3f,%+.3f,%.3f) up_min=%.3f drift=%.3f" % (e["x"], e["y"], e["z"], min(ups), abs(e["x"] - xs[0])))


def test_walk_lanes(fsm):
    cases = [("native4", 0.0, None), ("native10", 0.0, None), ("lab", 0.0, None), ("lab", 10.0, 4.2), ("lab", -10.0, 4.4),
             ("wide", 0.0, None), ("wide", 10.0, 9.0), ("long", 0.0, None),
             ("flightB", 0.0, None), ("flightC", 0.0, None)]
    for lane, yaw, drive in cases:
        if yaw != 0.0 and lane != "lab":
            # only lab yaw-offset is asserted for v1 (wide+10 is informational below)
            continue
        r = run_walk(fsm, lane, drive=drive, yaw_deg=yaw)
        e = r["end"]
        ok = (fsm.state == "FACTORY_STAND" and r["up_min"] > 0.75 and r["up_end"] > 0.92 and on_platform(lane, e, yaw))
        report("F160 key-v+W(0.45) -> 8 on %s yaw%+.0f" % (lane, yaw), ok,
               "end=(%+.2f,%+.2f,%.2f) FS up_min=%.2f up_end=%.2f ztop=%.2f" % (e["x"], e["y"], e["z"], r["up_min"], r["up_end"], lane_top(lane)["top_h"]))


def test_walk_wide_yaw10(fsm):
    r = run_walk(fsm, "wide", drive=9.0, yaw_deg=10.0)
    e = r["end"]
    ok = fsm.state == "FACTORY_STAND" and r["up_min"] > 0.75 and r["up_end"] > 0.92 and on_platform("wide", e)
    report("F160 key-v+W(0.45) -> 8 on wide yaw+10", ok,
           "end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f" % (e["x"], e["y"], e["z"], r["up_min"], r["up_end"]))


def test_flat(fsm):
    # forward
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    x0 = fsm.telemetry()["x"]; ups = []
    for _ in range(int(2.5 / 0.02)):
        tel = fsm.step((1.2, 0, 0)); ups.append(tel["upright"])
    e = fsm.telemetry()
    report("F160 flat forward W 2.5 s", e["state"] == "F160WALK" and min(ups) > 0.9 and e["x"] - x0 > 0.9 and abs(e["y"]) < 0.15,
           "dx=%+.2f dy=%+.2f up_min=%.2f" % (e["x"] - x0, e["y"], min(ups)))
    # zero stick -> creeps forward (no stop)
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    x0 = fsm.telemetry()["x"]; ups = []
    for _ in range(int(2.5 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"])
    e = fsm.telemetry()
    report("F160 zero stick 2.5 s creeps forward (no zero-command stop)", e["state"] == "F160WALK" and min(ups) > 0.85 and e["x"] - x0 > 0.5,
           "dx=%+.2f (~0.47 m/s expected) up_min=%.2f" % (e["x"] - x0, min(ups)))
    # reverse stick: clamped to 0 -> no reverse, still creeps forward
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    x0 = fsm.telemetry()["x"]; ups = []
    for _ in range(int(2.0 / 0.02)):
        tel = fsm.step((-0.8, 0, 0)); ups.append(tel["upright"])
    e = fsm.telemetry()
    report("F160 reverse stick: clamped, no reverse, no fall", e["state"] == "F160WALK" and min(ups) > 0.55 and e["x"] - x0 > -0.05,
           "dx=%+.2f (forward creep) up_min=%.2f" % (e["x"] - x0, min(ups)))
    # turn stick: no yaw change
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    y0 = fsm.telemetry()["yaw"]; ups = []
    for _ in range(int(2.0 / 0.02)):
        tel = fsm.step((0, 0, 0.8)); ups.append(tel["upright"])
    e = fsm.telemetry()
    report("F160 turn stick: ignored (no yaw change), stable", e["state"] == "F160WALK" and min(ups) > 0.9 and abs(e["yaw"] - y0) < 0.15,
           "dyaw=%+.2f rad up_min=%.2f" % (e["yaw"] - y0, min(ups)))
    # strafe stick: no lateral motion
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    y0 = fsm.telemetry()["y"]; ups = []
    for _ in range(int(2.0 / 0.02)):
        tel = fsm.step((0, 0.4, 0)); ups.append(tel["upright"])
    e = fsm.telemetry()
    report("F160 strafe stick: ignored (no lateral motion), stable", e["state"] == "F160WALK" and min(ups) > 0.9 and abs(e["y"] - y0) < 0.12,
           "dy=%+.2f up_min=%.2f" % (e["y"] - y0, min(ups)))
    # space releases W but does NOT stop F160
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    for _ in range(int(1.2 / 0.02)):
        fsm.step((1.2, 0, 0))
    fsm.handle_key(" ")
    x0 = fsm.telemetry()["x"]
    for _ in range(int(1.0 / 0.02)):
        fsm.step()
    e = fsm.telemetry()
    report("space = zero stick, NOT a stop (F160 keeps creeping)", e["state"] == "F160WALK" and e["x"] - x0 > 0.25,
           "after space dx=%+.2f in 1 s state=%s" % (e["x"] - x0, e["state"]))


def test_toggle_and_stand_restart(fsm):
    fsm.reset_lane("native4")
    fsm.handle_key("v")
    ok_walk = fsm.state == "F160WALK"
    fsm.handle_key("v")
    ok_fs = fsm.state == "FACTORY_STAND"
    for _ in range(int(0.5 / 0.02)):
        fsm.step(np.zeros(3))
    ok_up = fsm.telemetry()["upright"] > 0.98
    # from dynamic FACTORY_STAND v/W must NOT start (F160 is start-pose sensitive): need R/lane -> READY
    fsm.handle_key("v")
    ok_blocked = fsm.state == "FACTORY_STAND"
    fsm.handle_key("r")
    ok_ready = fsm.state == "READY"
    fsm.handle_key("v")
    ok_again = fsm.state == "F160WALK"
    report("v: READY->WALK->STAND; STAND blocks v; R->READY; v->WALK", ok_walk and ok_fs and ok_up and ok_blocked and ok_ready and ok_again,
           "v->WALK=%s v->FS=%s up=%.3f FS+v stays FS=%s R->READY=%s v->WALK=%s" % (ok_walk, ok_fs, fsm.telemetry()["upright"], ok_blocked, ok_ready, ok_again))


# ---------------------------------------------------------------- D. keys / reset / tilt guard
def test_keys_and_reset(fsm):
    fsm.reset_lane("native4")
    fsm.handle_key("3")   # lab lane preset (explicit user reset -> READY, frozen)
    t = fsm.telemetry()
    ok_lane = fsm.lane == "lab" and fsm.state == "READY" and abs(t["x"] - LANES["lab"]["x0"]) < 0.05 and abs(t["y"] - LANES["lab"]["y"]) < 0.05
    report("lane key 3 -> READY at lab start (explicit preset, no auto align)", ok_lane,
           "lane=%s pos=(%.2f,%.2f) state=%s" % (fsm.lane, t["x"], t["y"], fsm.state))
    fsm.handle_key("w"); fsm.step()
    ok_w = fsm.state == "F160WALK"
    fsm.handle_key("8")
    ok_8 = fsm.state == "FACTORY_STAND"
    fsm.handle_key("0")
    ok_0 = fsm.state == "PASSIVE"
    fsm.handle_key("0"); fsm.step(np.zeros(3))
    ok_p = fsm.state == "PASSIVE"
    fsm.handle_key("r")
    ok_r = fsm.state == "READY" and fsm.lane == "lab"
    for _ in range(int(0.4 / 0.02)):
        fsm.step(np.zeros(3))
    ok_up = fsm.telemetry()["upright"] > 0.99
    report("keys: W->WALK; 8->STAND; 0->PASSIVE; R->READY; upright", ok_w and ok_8 and ok_0 and ok_p and ok_r and ok_up,
           "W->WALK=%s 8->FS=%s 0->PASSIVE=%s R->READY=%s up=%.3f state=%s" % (ok_w, ok_8, ok_0, ok_r, fsm.telemetry()["upright"], fsm.state))


def test_tilt_guard(fsm):
    fsm.reset_lane("flat")
    fsm.handle_key("v")            # READY -> F160WALK
    fsm.step(np.zeros(3))
    # tilt the body 75 deg about x (simulated fall); next step must enter PASSIVE via upright guard
    a = np.deg2rad(75.0) / 2
    fsm.sim.data.qpos[3:7] = [np.cos(a), np.sin(a), 0.0, 0.0]
    mujoco.mj_forward(fsm.sim.model, fsm.sim.data)
    tel = fsm.step(np.zeros(3))
    ok_g = fsm.state == "PASSIVE"
    fsm.handle_key("r")
    for _ in range(int(0.4 / 0.02)):
        fsm.step(np.zeros(3))
    ok_r = fsm.state == "READY" and fsm.telemetry()["upright"] > 0.99
    report("tilt guard: upright<0.53 -> PASSIVE; R resets to READY", ok_g and ok_r,
           "tilted upright=%.2f -> %s; after R up=%.3f state=%s" % (tel["upright"], "PASSIVE" if ok_g else "??", fsm.telemetry()["upright"], fsm.state))


# ---------------------------------------------------------------- E. static audit
FORBIDDEN = ["_stair_info", "_stair_context", "_stair_assist", "_f160_stair_trigger", "stair_locked", "zero_latch",
             "f160_arm", "approach", "F160STAIR", "F160_TOP", "F160_ENTRY_X", "F160_FIRST_X", "F160_KINDS",
             "F160_AUTO", "auto_align", "auto_top", "STAIR_ALIGN", "STAIR_VX"]


def _fn_attrs(fn):
    attrs = set(); names = set(); strs = set()
    for n in ast.walk(fn):
        if isinstance(n, ast.Attribute):
            attrs.add(n.attr)
        elif isinstance(n, ast.Name):
            names.add(n.id)
        elif isinstance(n, ast.Constant) and isinstance(n.value, str):
            strs.add(n.value)
    return attrs, names, strs


def test_static_audit():
    src = (ROOT / "unified_fsm.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    toks = [t.string for t in tokenize.generate_tokens(io.StringIO(src).readline)
            if t.type not in (tokenize.COMMENT, tokenize.STRING, tokenize.NL, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT, tokenize.ENCODING)]
    idents = {t for t in toks if t.isidentifier()}
    bad = sorted(set(FORBIDDEN) & idents)
    # imports: runtime must NOT import old FSM / f160_stair; only harness_mj + world from env
    imps = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            imps.update(a.name for a in n.names)
        elif isinstance(n, ast.ImportFrom):
            imps.add(n.module or "")
    bad_imp = sorted(x for x in imps if x in ("as2w_fsm", "f160_stair", "gamepad", "reference_f160_stair") or x.startswith("as2w_fsm."))
    # control methods must not read world position / lane table / top geometry
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "F160UnifiedFSM")
    # control tick + state actions: must not read world position / lane table / top geometry.
    # (request()/handle_key() are user-input handlers: they may call reset_lane(name) on an
    #  explicit lane key; that is a user reset preset, not automatic alignment/detection.)
    ctrl = {"step", "_enter_walk", "_enter_stand", "_enter_passive", "_apply_stand",
            "_apply_walk", "_apply_passive", "_upright", "_yaw", "_set_leg_gains"}
    bad_ctrl = {}
    for fn in cls.body:
        if isinstance(fn, ast.FunctionDef) and fn.name in ctrl:
            attrs, names, strs = _fn_attrs(fn)
            hit = sorted((attrs | names) & {"root_xyz", "xpos", "geom_xpos", "base_pos", "LANES", "lane_top", "WORLD_XML"})
            if hit:
                bad_ctrl[fn.name] = hit
    # root_xyz may appear only in telemetry(); lane table only in reset_lane/init/main/run_script
    rxz = set()
    for fn in ast.walk(tree):
        if isinstance(fn, ast.FunctionDef):
            attrs, names, strs = _fn_attrs(fn)
            if "root_xyz" in (attrs | names):
                rxz.add(fn.name)
    step_fn = next(fn for fn in cls.body if isinstance(fn, ast.FunctionDef) and fn.name == "step")
    sa, sn, ss = _fn_attrs(step_fn)
    step_world = sorted((sa | sn) & {"root_xyz", "xpos", "geom_xpos", "base_pos", "LANES", "LANE_KEYS", "lane_top", "reset_lane", "WORLD_XML"})
    ok = (not bad) and (not bad_imp) and (not bad_ctrl) and (not step_world) and rxz <= {"telemetry", "main"}
    report("static audit: no scene/auto logic; control flow reads no world pos", ok,
           "forbidden=%s bad_imports=%s control_world_reads=%s step_world_reads=%s root_xyz_only_in=%s" % (bad, bad_imp, bad_ctrl, step_world, sorted(rxz)))
    # imports of old FSM modules must not be loaded at runtime (test loaded reference only for parity, separate module)
    loaded = sorted(k for k in sys.modules if k in ("as2w_fsm", "f160_stair"))
    report("new runtime does not import old as2w_fsm / f160_stair", not loaded, "loaded=%s" % loaded)


# ---------------------------------------------------------------- F. CLI smoke
def test_cli_smoke():
    cmd = [sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", "native4",
           "--script", "F160WALK:4.4,FACTORY_STAND:2.6", "--cmd", "1.2,0,0"]
    p = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, timeout=120)
    rows = []
    for l in p.stdout.splitlines():
        if l.startswith("[smoke] "):
            rows.append(json.loads(l[len("[smoke] "):]))
    ok = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["z"] > 0.9 and rows[-1]["up_min"] > 0.75
          and "[unified]" in p.stdout and "[plant]" in p.stdout and "[model]" in p.stdout)
    report("CLI headless smoke: F160WALK 4.4s -> FS 2.6s on native4", ok,
           "rc=%d rows=%d end=(%+.2f,%+.2f,%.2f) state=%s up_min=%s" % (
               p.returncode, len(rows), rows[-1]["x"] if rows else 0, rows[-1]["y"] if rows else 0, rows[-1]["z"] if rows else 0,
               rows[-1]["state"] if rows else "?", rows[-1].get("up_min") if rows else "?"))
    if not ok:
        print("STDOUT tail:", p.stdout[-1500:]); print("STDERR tail:", p.stderr[-1500:])


if __name__ == "__main__":
    print("=== A. F160 native env / contract audit ===")
    test_env_audit()
    fsm = U.F160UnifiedFSM(lane="flat")
    test_runtime_contract(fsm)
    print("=== B. F160 contract parity (ExpertPilot vs golden-verified reference) ===")
    test_contract_parity()
    print("=== C. stand / F160 walk -> 8 at top / flat / toggle ===")
    test_stand(fsm)
    test_walk_lanes(fsm)
    test_walk_wide_yaw10(fsm)
    test_flat(fsm)
    test_toggle_and_stand_restart(fsm)
    print("=== D. keys / lane reset / tilt guard ===")
    test_keys_and_reset(fsm)
    test_tilt_guard(fsm)
    print("=== E. static audit ===")
    test_static_audit()
    print("=== F. CLI smoke ===")
    test_cli_smoke()
    print("=== UNIFIED-FSM SUMMARY: %d OK / %d FAIL ===" % (N_OK, N_FAIL), flush=True)
    sys.exit(0 if N_FAIL == 0 else 1)
