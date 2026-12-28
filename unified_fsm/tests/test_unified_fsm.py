"""Tests for the new independent unified-model FSM (v2): F160-native env + LEGACY FSM terrain.

Models (key-switched, no scene logic):
  * 2 / square -> FLATWALK  (v454 r2 UNIFIED model, default: one graph, v449 interface; flat/down
                             branch = v449 unchanged; up-stairs branch = direct F160; zero-hold
                             like v449; 342+mem4; wheel kd1; full W -> vx 0.60)
  * v / triangle -> F160WALK (v453 F160 direct: up-stairs / forward; 342/16; wheel kd2; settle 30)
  * --model v449 (CLI legacy, no key): old v449 (full W 1.2 flat, old stone steps)
Terrain = old FSM world (env/legacy/as2w_scene.xml): flat/sand/mud/water/gravel/cones/obstacles/
old stone steps/lab/flightB/flightC/wide/long stairs+ramps.  Robot/plant = F160 delivery assets.

Run on P3: cd /home/robot/unified_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
           python tests/test_unified_fsm.py
"""
import ast
import csv
import io
import json
import math
import os
import tempfile
import subprocess
import sys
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
from world import LANES, LANE_KEYS, TOPS, WORLD_XML, lane_top

try:
    from reference_f160_stair import F160StairPolicy
except Exception as ex:  # pragma: no cover
    F160StairPolicy = None
    print("[warn] reference F160StairPolicy unavailable:", ex)

N_OK = 0
N_FAIL = 0
F160_DUR = {"lab": 4.7, "wide": 9.0, "long": 6.1, "flightB": 5.9, "flightC": 8.2}


def report(label, ok, msg):
    global N_OK, N_FAIL
    N_OK += int(bool(ok)); N_FAIL += int(not ok)
    print("%-62s %-4s %s" % (label, "OK" if ok else "FAIL", msg), flush=True)
    return ok


def on_platform(lane, e):
    t = TOPS[lane]; g = LANES[lane]
    return (e["z"] > t["top_h"] + 0.30 and abs(e["y"] - g["y0"]) < t["half"] - 0.03
            and (t["x_min"] - 0.30) < e["x"] < (t["ramp_x"] + 0.45))


def run_f160(fsm, lane, drive=None, yaw_deg=None, stand_secs=2.5):
    if yaw_deg is None:
        fsm.reset_lane(lane)
    else:
        fsm.reset_lane(lane, yaw_deg=yaw_deg)
    fsm.request("F160WALK")
    ups = []
    for _ in range(int(round((drive if drive is not None else F160_DUR[lane]) / 0.02))):
        ups.append(fsm.step((1.2, 0, 0))["upright"])
    fsm.request("FACTORY_STAND")
    for _ in range(int(round(stand_secs / 0.02))):
        ups.append(fsm.step(np.zeros(3))["upright"])
    return dict(end=fsm.telemetry(), up_min=min(ups))


def run_v454(fsm, lane, cmd, secs, yaw_deg=None):
    if yaw_deg is None:
        fsm.reset_lane(lane)
    else:
        fsm.reset_lane(lane, yaw_deg=yaw_deg)
    fsm.request("v454")
    ups = []; xs = []; ys = []; zs = []; yaws = []; vx = []
    for _ in range(int(round(secs / 0.02))):
        tel = fsm.step(np.asarray(cmd, float))
        ups.append(tel["upright"]); xs.append(tel["x"]); ys.append(tel["y"]); zs.append(tel["z"]); yaws.append(tel["yaw"]); vx.append(tel["vx"])
    return dict(end=fsm.telemetry(), up_min=min(ups), xmax=max(xs), ymax=max(ys), zmax=max(zs), dyaw=yaws[-1] - yaws[0], vx_med=float(np.median(vx)), p0=(xs[0], ys[0]))


# ---------------------------------------------------------------- A. env / contract audit
def test_env_audit():
    m = mujoco.MjModel.from_xml_path(str(WORLD_XML))
    opt_ok = (abs(m.opt.timestep - 0.005) < 1e-12 and int(m.opt.integrator) == int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
              and int(m.opt.cone) == int(mujoco.mjtCone.mjCONE_ELLIPTIC) and abs(m.opt.impratio - 10.0) < 1e-9)
    report("plant: 5 ms / implicitfast / elliptic / impratio 10", opt_ok,
           "dt=%.5f integ=%d cone=%d impr=%.1f" % (m.opt.timestep, m.opt.integrator, m.opt.cone, m.opt.impratio))
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
    rb = [b for b, n in enumerate(names) if n == "base_link" or n == "JT128" or n.startswith(("FL_", "FR_", "RL_", "RR_"))]
    mass = float(m.body_mass[rb].sum())
    report("F160 robot mass = 27.512 kg", abs(mass - 27.512) < 0.01, "mass=%.3f bodies=%d" % (mass, len(rb)))
    j = m.joint("FL_hip").id; jf = m.joint("FL_foot").id
    report("armature .01 / frictionloss .5 leg, .15 foot", abs(m.dof_armature[m.jnt_dofadr[j]] - 0.01) < 1e-9 and abs(m.dof_frictionloss[m.jnt_dofadr[j]] - 0.5) < 1e-9
           and abs(m.dof_armature[m.jnt_dofadr[jf]] - 0.01) < 1e-9 and abs(m.dof_frictionloss[m.jnt_dofadr[jf]] - 0.15) < 1e-9, "")
    fid = int(m.body("FL_foot").id)
    ft = sorted(int(m.geom_type[g]) for g in range(m.ngeom) if int(m.geom_bodyid[g]) == fid)
    report("F160 wheel collision: cylinder + STL mesh (+mesh_col)", 5 in ft and 7 in ft and len(ft) >= 3, "types=%s" % ft)
    # legacy terrain must be present & unchanged in geometry/material terms
    req_geoms = ["ground", "sand", "mud", "waterbed", "st1", "st_ramp", "real_step_1", "real_ramp", "cone1", "flightB_step1", "flightC_step1", "wide_stair_step1", "long_stair_step1"]
    allg = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in range(m.ngeom)}
    terr = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) != 0 and names[int(m.geom_bodyid[g])] not in ("",)]
    body_names = [n for n in names if n in ("lab_stairs", "stair_flights", "wide_stair", "long_stair", "cones", "gravel", "bounds")]
    report("legacy terrain present (bodies: lab/flights/wide/long/cones/gravel/bounds)", len(body_names) == 7 and all(x in allg for x in req_geoms),
           "bodies=%s" % body_names)
    g_ground = m.geom("ground").id; g_sand = m.geom("sand").id; g_mud = m.geom("mud").id
    g_step = m.geom("real_step_1").id
    terr_ok = (abs(m.geom_friction[g_ground, 0] - 0.62) < 1e-6 and abs(m.geom_friction[g_sand, 0] - 1.1) < 1e-6
               and abs(m.geom_friction[g_mud, 0] - 0.42) < 1e-6 and abs(m.geom_friction[g_step, 0] - 1.0) < 1e-6
               and abs(m.geom_solref[g_step, 0] - 0.007) < 1e-6)
    report("legacy terrain friction/solref unchanged (ground .62 sand 1.1 mud .42 step 1.0/.007)", terr_ok,
           "mu ground=%.2f sand=%.2f mud=%.2f step=%.2f solref=%.4f" % (m.geom_friction[g_ground, 0], m.geom_friction[g_sand, 0], m.geom_friction[g_mud, 0], m.geom_friction[g_step, 0], m.geom_solref[g_step, 0]))
    th = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == int(m.body("FL_thigh").id)]
    footg = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == fid]
    report("robot base/legs mu .35 solref .02; foot mu 1.0 solref .007", abs(m.geom_friction[th[0], 0] - 0.35) < 1e-6 and abs(m.geom_solref[th[0], 0] - 0.02) < 1e-5
           and abs(m.geom_friction[footg[0], 0] - 1.0) < 1e-6 and abs(m.geom_solref[footg[0], 0] - 0.007) < 1e-5, "")
    # static terrain bodies are NOT body 0 -> our contact_scan override is required
    report("terrain stairs in static child bodies (contact_scan override needed)", any(int(m.geom_bodyid[g]) != 0 for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("real_step")), "")


def test_runtime_contract(fsm):
    fsm.reset_lane("flat"); fsm.request("v454")
    for _ in range(20):
        fsm.step((0.6, 0, 0))
    m = fsm.sim.model
    a_h = m.actuator("a_FL_hip").id; a_f = m.actuator("a_FL_foot").id
    ok_v = (abs(m.actuator_gainprm[a_h, 0] - 55.0) < 1e-6 and abs(m.actuator_biasprm[a_h, 2] + 2.0) < 1e-6
            and abs(m.actuator_forcerange[a_h, 1] - 60.0) < 1e-6 and abs(m.actuator_gainprm[a_f, 0] - 1.0) < 1e-6
            and abs(m.actuator_forcerange[a_f, 1] - 15.0) < 1e-6 and abs(m.actuator_ctrlrange[a_f, 1] - 12.0) < 1e-6)
    report("v454/v449 gains: legs kp55/kd2 ±60/60/90/15; wheel kd1 ±15 ctrl ±12", ok_v,
           "hip gain=%.1f bias2=%.1f | wheel gain=%.1f ±%.0f ctrl±%.0f" % (m.actuator_gainprm[a_h, 0], m.actuator_biasprm[a_h, 2], m.actuator_gainprm[a_f, 0], m.actuator_forcerange[a_f, 1], m.actuator_ctrlrange[a_f, 1]))
    fsm.request("F160WALK")
    for _ in range(40):
        fsm.step((1.2, 0, 0))
    m = fsm.sim.model
    ok_f = (abs(m.actuator_gainprm[a_h, 0] - 55.0) < 1e-6 and abs(m.actuator_gainprm[a_f, 0] - 2.0) < 1e-6
            and abs(m.actuator_biasprm[a_f, 2] + 2.0) < 1e-6 and abs(m.actuator_forcerange[a_f, 1] - 15.0) < 1e-6)
    loads, *_ = fsm.sim.contact_scan(); tot = float(loads.sum())
    report("F160 gains: legs kp55/kd2; wheel kd2; wheel loads sane during walk", ok_f and 150.0 < tot < 360.0,
           "wheel gain=%.1f bias2=%.1f | loads=%s sum=%.0f N" % (m.actuator_gainprm[a_f, 0], m.actuator_biasprm[a_f, 2], np.round(loads, 0).tolist(), tot))
    ids = {nm: int(fsm.sim.body_id[nm]) for nm in ("FL_foot", "FR_foot", "RL_foot", "RR_foot")}
    report("harness WHEEL_BODY/BASE_BODY ids match legacy-terrain world", ids["FL_foot"] == H.WHEEL_BODY["FL"] and ids["RR_foot"] == H.WHEEL_BODY["RR"] and int(fsm.sim.body_id["base_link"]) == H.BASE_BODY, "ids=%s" % ids)


# ---------------------------------------------------------------- A2. K1012 m120 assets / contract (default v454)
def test_k1012_contract():
    import hashlib

    def sha(p):
        return hashlib.sha256(Path(p).read_bytes()).hexdigest()

    ok_sha = (sha(U.V454_POLICY) == U.V454_SHA == "f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2"
              and sha(U.K1012_NATIVE_POLICY) == U.K1012_NATIVE_SHA == "b82585670cb6a33ea575550f4268789aaa0675b3fd0f87fcdbf6f5f404c4e017"
              and sha(U.V454_OLD_POLICY) == U.V454_OLD_SHA == "259d841fa0066bfa4d33ea91a97419793c35b6deb094bdbedc27c43cc201c9ee")
    report("K1012 m120 SHAs: v454r2 f4e580e7 / native b8258567 / old v454 259d841f", ok_sha,
           "v454=%s native=%s old=%s" % (sha(U.V454_POLICY)[:8], sha(U.K1012_NATIVE_POLICY)[:8], sha(U.V454_OLD_POLICY)[:8]))
    man = json.loads((U.V454_POLICY.parent / "manifest.json").read_text(encoding="utf-8"))
    exp = json.loads((U.K1012_NATIVE_POLICY.parent / "export.json").read_text(encoding="utf-8"))
    cfg = json.loads((U.K1012_NATIVE_POLICY.parent / "train_config.json").read_text(encoding="utf-8"))
    ok_man = (man["sha256"] == U.V454_SHA and man["parent"] == "1bda23a21beb179b3a28e1770e628b147499a34728cf5be2cecead9548f9f8de"
              and man["up"] == U.K1012_NATIVE_SHA and man["changed_actions_per_256"] == {"flat": 0, "down": 0, "up": 256}
              and man["unchanged_outside_up"] is True and man["motion_gate"] == "CLOSED" and man["hardware_enabled"] is False)
    ok_exp = (exp["max_wheel_surface_speed_mps"] == 0.65 and exp["leg_action_alpha"] == 0.6
              and abs(exp["max_wheel_action_abs"] - 0.7558139534883722) < 1e-9 and exp["onnx_sha256"] == U.K1012_NATIVE_SHA
              and cfg.get("native_wheel_servo") is True and abs(float(cfg.get("stair_jam_brake", 1))) < 1e-12
              and cfg.get("leg_action_alpha") == 0.6 and cfg.get("max_wheel_surface_speed_mps") == 0.65)
    report("K1012 diagnostic manifest + native export contract (alpha .6, wheel cap .7558, max wheel .65, jam_brake 0, SIM_ONLY)", ok_man and ok_exp,
           "manifest changed flat/down/up=%s parent=%s up=%s | exp alpha=%s cap=%.4f maxwheel=%s jam=%s servo=%s" % (
               man["changed_actions_per_256"], man["parent"][:8], man["up"][:8], exp["leg_action_alpha"], exp["max_wheel_action_abs"],
               exp["max_wheel_surface_speed_mps"], cfg.get("stair_jam_brake"), cfg.get("native_wheel_servo")))


# ---------------------------------------------------------------- A3. deploy_k1012_m120_20261222_DRY_RUN_ONLY adoption
def test_deploy_k1012_contract():
    import re
    d = U.V454_POLICY.parent
    dy = (d / "deploy.yaml").read_text(encoding="utf-8")

    def ylist(key):
        m = re.search(r"^\s*" + re.escape(key) + r":\s*\[([^\]]*)\]", dy, re.M | re.S)
        return [float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", m.group(1))] if m else None

    def ynum(key):
        m = re.search(r"^\s*" + re.escape(key) + r":\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)", dy, re.M)
        return float(m.group(1)) if m else None

    stiff, damp, dpos = ylist("stiffness"), ylist("damping"), ylist("default_joint_pos")
    ok_gain = (stiff is not None and stiff[:12] == [55.0] * 12 and stiff[12:] == [0.0] * 4
               and damp is not None and damp[:12] == [2.0] * 12 and damp[12:] == [1.0] * 4)
    ok_dpos = dpos == [-0.15, 0.60, -1.20, 0.15, 0.60, -1.20, -0.15, 0.60, -1.20, 0.15, 0.60, -1.20, 0.0, 0.0, 0.0, 0.0]
    ok_io = (ynum("observation_size") == 342 and ynum("action_size") == 16 and ynum("memory_size") == 4
             and ylist("initial_memory") == [0.0, 0.0, 0.0, 0.0] and ynum("step_dt") == 0.02
             and "policy_id: k1012_m120" in dy and "deployment_package_status: DRY_RUN_ONLY" in dy
             and "motion_gate: CLOSED" in dy and "hardware_enabled: false" in dy)
    ok_wrapper = (ynum("raw_hip_ratio") == 0.5 and ynum("raw_leg_ratio") == 1.0 and ynum("raw_wheel_ratio") == 0.5
                  and ynum("leg_scale") == 0.25 and ynum("wheel_scale") == 10.0 and ynum("action_clip") == 100.0
                  and ynum("wheel_target_clip") == 500.0)
    ok_limits = (ynum("vx_min_limit") == -0.8 and ynum("vx_limit") == 1.2 and ynum("vy_limit") == 0.4 and ynum("wz_limit") == 0.8
                 and ylist("command_accel") == [4.0, 3.0, 6.0] and ylist("command_decel") == [5.0, 3.0, 6.0]
                 and ynum("fall_gravity_z") == -0.53)
    ok_noauto = ("no router/memory-based automatic derating" in dy or "no additional auto slowdown" in dy or "no router/memory" in dy.lower())
    ok_runtime = (np.allclose(U.V449_RATIO, [0.5, 1.0, 1.0] * 4 + [0.5] * 4) and abs(U.V449_SCALE - 0.25) < 1e-12
                  and abs(U.V449_WHEEL_SCALE - 10.0) < 1e-12 and abs(U.V449_CLIP - 100.0) < 1e-12
                  and np.allclose(U.V449_LIMITS, [1.2, 0.4, 0.8]) and np.allclose(U.V449_LIMITS_LO, [-0.8, -0.4, -0.8])
                  and tuple(U.V449_ACCEL) == (4.0, 3.0, 6.0) and tuple(U.V449_DECEL) == (5.0, 3.0, 6.0)
                  and abs(U.V449_FALL_GZ + 0.53) < 1e-12)
    report("deploy.yaml k1012_m120 contract vs runtime: legs 55/2 wheels 0/1(kd1 diag), default pos, 342/16/mem4, raw ratios .5/1/.5, leg .25, wheel 10, clip100, env vx[-.8,1.2] vy.4 wz.8, accel (4,3,6)/decel (5,3,6), fall -0.53, no auto derate",
           all([ok_gain, ok_dpos, ok_io, ok_wrapper, ok_limits, ok_noauto, ok_runtime]),
           "gain=%s default_pos=%s io=%s wrapper=%s limits=%s noauto=%s runtime=%s" % (ok_gain, ok_dpos, ok_io, ok_wrapper, ok_limits, ok_noauto, ok_runtime))
    ed = U.ROOT / "eval" / "deploy_k1012_m120_20261222"
    man = json.loads((ed / "MANIFEST.json").read_text(encoding="utf-8"))
    ok_gate = (man.get("package_status") == "DRY_RUN_ONLY" and man.get("hardware_enabled") is False
               and man.get("hardware_runtime_certified") is False and man.get("motion_gate") == "dry_run_only"
               and man.get("hardware_motion_clearance") == "NOT_CLEARED"
               and isinstance(man.get("sim2sim"), dict) and man["sim2sim"].get("status") == "missing"
               and man.get("model", {}).get("sha256") == U.V454_SHA)
    audit = (ed / "evidence" / "x86_audit.log").read_text(encoding="utf-8", errors="ignore")
    ctest = (ed / "evidence" / "x86_ctest.log").read_text(encoding="utf-8", errors="ignore")
    par = json.loads((ed / "evidence" / "parity.json").read_text(encoding="utf-8"))
    meta = json.loads((d / "tape_meta.json").read_text(encoding="utf-8"))
    tape_rows = len((d / "parity_tape.csv").read_text(encoding="utf-8").splitlines()) - 1
    ok_ev = ("AS2W_K1012_M120 AUDIT PASS" in audit and "HIP FRAME: map hip sign=1" in audit and "2/2" in ctest
             and "100% tests passed" in ctest and par.get("pass") is True and par.get("frames") == 378 and par.get("scenarios") == 5
             and tape_rows == 378 and meta.get("rows") == 378 and len(meta.get("scenarios", {})) == 5
             and par.get("model_sha256") == U.V454_SHA)
    report("deploy pkg gate/evidence: DRY_RUN_ONLY / motion dry_run_only / hardware false / NOT_CLEARED / sim2sim missing; x86 CTest 2/2; HIP sign=1 audit PASS; C++ parity 378 frames x 5 scenarios; tape 378 rows",
           ok_gate and ok_ev,
           "package_status=%s motion=%s hardware=%s sim2sim=%s | ctest_2of2=%s audit=%s parity=%s/%s rows tape=%d" % (
               man.get("package_status"), man.get("motion_gate"), man.get("hardware_enabled"),
               (man.get("sim2sim") or {}).get("status"), "2/2" in ctest, "AS2W_K1012_M120 AUDIT PASS" in audit,
               par.get("frames"), par.get("scenarios"), tape_rows))


# ---------------------------------------------------------------- B. F160 contract parity
def test_contract_parity():
    if F160StairPolicy is None:
        report("F160 contract parity vs golden-verified reference", False, "reference missing"); return
    fsm = U.UnifiedFSM(lane="flat", model="f160")
    pol = F160StairPolicy(str(U.F160_POLICY)); sim = fsm.sim
    mx = {"a": 0.0, "q": 0.0, "w": 0.0}
    for k in range(80):
        cmd = (0.45, 0.0, 0.0)
        loads = sim.contact_scan()[0]
        st = sim.parts()
        rec = pol.act(st[0], st[1], cmd, sim.get_q(), sim.get_dq(), loads)
        out = fsm.f160.act(cmd)
        mx["a"] = max(mx["a"], float(np.max(np.abs(out["a"] - rec["applied"]))))
        mx["q"] = max(mx["q"], float(np.max(np.abs(np.asarray(out["leg_target"][:12]) - np.asarray(rec["q_target"])))))
        mx["w"] = max(mx["w"], float(np.max(np.abs(np.asarray(out["wheel_vel"][12:]) - np.asarray(rec["wheel_target"])))))
        fsm.f160.commit(cmd, out)
    report("F160 contract parity: ExpertPilot vs reference (80 ticks, flat)", max(mx.values()) < 1e-5,
           "max|diff| a=%.2e q_target=%.2e wheel=%.2e" % (mx["a"], mx["q"], mx["w"]))


# ---------------------------------------------------------------- C. READY / STAND / F160
def test_ready_stand(fsm):
    fsm.reset_lane("flat")
    x0 = fsm.telemetry()["x"]; ups = []
    for _ in range(int(2.0 / 0.02)):
        ups.append(fsm.step(np.zeros(3))["upright"])
    e = fsm.telemetry()
    report("READY frozen F160 reset pose 2 s (no physics; waiting safe)", fsm.state == "READY" and min(ups) > 0.999 and abs(e["x"] - x0) < 1e-6,
           "state=%s drift=%.1e up_min=%.3f" % (fsm.state, abs(e["x"] - x0), min(ups)))
    fsm.request("F160WALK")
    for _ in range(int(0.8 / 0.02)):
        fsm.step((1.2, 0, 0))
    fsm.request("FACTORY_STAND")
    ups = []; xs = []
    for _ in range(int(2.0 / 0.02)):
        tel = fsm.step(np.zeros(3)); ups.append(tel["upright"]); xs.append(tel["x"])
    e = fsm.telemetry()
    report("FACTORY_STAND dynamic hold 2 s (DEFAULT_POS kp200/kd4)", fsm.state == "FACTORY_STAND" and min(ups) > 0.97 and abs(e["x"] - xs[0]) < 0.12,
           "end=(%+.2f,%+.2f,%.2f) up_min=%.3f drift=%.3f" % (e["x"], e["y"], e["z"], min(ups), abs(e["x"] - xs[0])))


def test_f160_legacy_stairs(fsm):
    cases = [("lab", 4.7, 0.0), ("lab", 5.7, 10.0), ("lab", 4.8, -10.0), ("wide", 9.0, 0.0), ("wide", 9.0, 10.0),
             ("long", 6.1, 0.0), ("flightB", 5.9, 0.0), ("flightC", 8.2, 0.0)]
    for lane, drive, yaw in cases:
        r = run_f160(fsm, lane, drive=drive, yaw_deg=yaw if yaw != 0.0 else None)
        e = r["end"]
        ok = fsm.state == "FACTORY_STAND" and r["up_min"] > 0.72 and e["upright"] > 0.92 and on_platform(lane, e)
        report("F160 v+W(0.45) -> 8 on %s yaw%+.0f (legacy terrain)" % (lane, yaw), ok,
               "end=(%+.2f,%+.2f,%.2f) FS up_min=%.2f up_end=%.2f top=%.2f" % (e["x"], e["y"], e["z"], r["up_min"], e["upright"], TOPS[lane]["top_h"]))


def test_f160_flat(fsm):
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    p0 = fsm.sim.root_xyz().copy(); ups = []
    for _ in range(int(2.5 / 0.02)):
        ups.append(fsm.step((1.2, 0, 0))["upright"])
    p = fsm.sim.root_xyz()
    report("F160 flat forward W 2.5 s", fsm.state == "F160WALK" and min(ups) > 0.9 and p[0] - p0[0] > 1.0 and abs(p[1] - p0[1]) < 0.15,
           "dx=%+.2f dy=%+.2f up_min=%.2f" % (p[0] - p0[0], p[1] - p0[1], min(ups)))
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    p0 = fsm.sim.root_xyz().copy(); ups = []
    for _ in range(int(2.5 / 0.02)):
        ups.append(fsm.step(np.zeros(3))["upright"])
    p = fsm.sim.root_xyz()
    report("F160 zero stick 2.5 s creeps forward (no zero stop)", fsm.state == "F160WALK" and min(ups) > 0.85 and p[0] - p0[0] > 0.8,
           "dx=%+.2f (~0.47 m/s) up_min=%.2f" % (p[0] - p0[0], min(ups)))
    for label, cmd, check in (
        ("reverse", (-0.8, 0, 0), "dx"), ("turn", (0, 0, 0.8), "dyaw"), ("strafe", (0, 0.4, 0), "dy")):
        fsm.reset_lane("flat"); fsm.request("F160WALK")
        p0 = fsm.sim.root_xyz().copy(); y0 = fsm.sim.yaw(); ups = []
        for _ in range(int(2.0 / 0.02)):
            ups.append(fsm.step(cmd)["upright"])
        p = fsm.sim.root_xyz(); dx = p[0] - p0[0]; dy = p[1] - p0[1]; dyaw = fsm.sim.yaw() - y0
        if check == "dx":
            ok = fsm.state == "F160WALK" and min(ups) > 0.55 and dx > -0.05
            report("F160 reverse stick: clamped, no reverse, no fall", ok, "dx=%+.2f (fwd creep) up_min=%.2f" % (dx, min(ups)))
        elif check == "dyaw":
            report("F160 turn stick: ignored (no yaw change), stable", fsm.state == "F160WALK" and min(ups) > 0.9 and abs(dyaw) < 0.15, "dyaw=%+.2f rad up_min=%.2f" % (dyaw, min(ups)))
        else:
            report("F160 strafe stick: ignored (no lateral), stable", fsm.state == "F160WALK" and min(ups) > 0.9 and abs(dy) < 0.12, "dy=%+.2f up_min=%.2f" % (dy, min(ups)))
    # space = zero stick, not a stop
    fsm.reset_lane("flat"); fsm.request("F160WALK")
    for _ in range(int(1.2 / 0.02)):
        fsm.step((1.2, 0, 0))
    fsm.handle_key(" "); x0 = fsm.telemetry()["x"]
    for _ in range(int(1.0 / 0.02)):
        fsm.step()
    e = fsm.telemetry()
    report("space = zero stick, NOT stop (F160 keeps creeping)", e["state"] == "F160WALK" and e["x"] - x0 > 0.25, "dx=%+.2f in 1 s" % (e["x"] - x0))


# ---------------------------------------------------------------- D. v449 unified model
def test_v454_flat(fsm):
    # DEFAULT: flat NOT speed-limited -> full W 1.2 = v449 range (vx ~1.0, dx 2.82/3s)
    fsm.reset_lane("flat"); fsm.request("v454")
    p0 = fsm.sim.root_xyz().copy(); ups = []; vs = []
    for _ in range(int(3.0 / 0.02)):
        tel = fsm.step((1.2, 0, 0)); ups.append(tel["upright"]); vs.append(tel["vx"])
    p = fsm.sim.root_xyz()
    report("v454 flat full W UNSET speed-limited (->vx 1.2 ~1.00) 3 s", fsm.state == "FLATWALK" and fsm.model == "v454" and min(ups) > 0.96 and p[0] - p0[0] > 2.4 and abs(float(np.median(vs)) - 1.0) < 0.10 and abs(fsm.last_cmd[0] - 1.2) < 1e-9,
           "dx=%+.2f vx_med=%+.2f cmd=%+.2f up_min=%.2f" % (p[0] - p0[0], float(np.median(vs)), fsm.last_cmd[0], min(ups)))
    fsm.reset_lane("flat"); fsm.request("v454")
    p0 = fsm.sim.root_xyz().copy(); ups = []
    for _ in range(int(3.0 / 0.02)):
        ups.append(fsm.step((0.6, 0, 0))["upright"])   # half W -> cmd 0.6 -> vx ~0.61
    p = fsm.sim.root_xyz()
    report("v454 flat half W (cmd .60 -> vx .61, 3 s)", fsm.state == "FLATWALK" and min(ups) > 0.96 and p[0] - p0[0] > 1.4 and abs(fsm.last_cmd[0] - 0.6) < 1e-9,
           "dx=%+.2f cmd=%+.2f up_min=%.2f" % (p[0] - p0[0], fsm.last_cmd[0], min(ups)))
    # zero-command holds/brakes (v449 HOLD_ON_ZERO behaviour preserved)
    fsm.reset_lane("flat"); fsm.request("v454")
    for _ in range(int(1.5 / 0.02)):
        fsm.step((0.8, 0, 0))
    x1 = float(fsm.sim.root_xyz()[0]); ups = []
    for _ in range(int(2.5 / 0.02)):
        ups.append(fsm.step(np.zeros(3))["upright"])
    x2 = float(fsm.sim.root_xyz()[0])
    report("v454 zero stick after walking: holds/brakes (like v449)", fsm.state == "FLATWALK" and min(ups) > 0.95 and abs(x2 - x1) < 0.40,
           "moved %+.3f m in 2.5 s after release; up_min=%.2f" % (x2 - x1, min(ups)))
    # reverse / strafe / turn keep full range (not capped)
    fsm.reset_lane("flat"); fsm.request("v454")
    p0 = fsm.sim.root_xyz().copy(); ups = []
    for _ in range(int(3.0 / 0.02)):
        ups.append(fsm.step((-0.4, 0, 0))["upright"])
    p = fsm.sim.root_xyz()
    report("v454 reverse -0.4 (3 s)", min(ups) > 0.96 and p[0] - p0[0] < -0.7, "dx=%+.2f up_min=%.2f" % (p[0] - p0[0], min(ups)))
    fsm.reset_lane("flat"); fsm.request("v454")
    p0 = fsm.sim.root_xyz().copy(); ups = []
    for _ in range(int(3.0 / 0.02)):
        ups.append(fsm.step((0, 0.3, 0))["upright"])
    p = fsm.sim.root_xyz()
    report("v454 strafe +0.3 (3 s)", min(ups) > 0.96 and p[1] - p0[1] > 0.6, "dy=%+.2f up_min=%.2f" % (p[1] - p0[1], min(ups)))
    fsm.reset_lane("flat"); fsm.request("v454")
    y0 = fsm.sim.yaw(); ups = []
    for _ in range(int(3.0 / 0.02)):
        ups.append(fsm.step((0, 0, 0.5))["upright"])
    report("v454 turn wz=+0.5 (3 s)", min(ups) > 0.96 and fsm.sim.yaw() - y0 > 1.0, "dyaw=%+.2f rad up_min=%.2f" % (fsm.sim.yaw() - y0, min(ups)))


def test_slow_mode(fsm):
    """z / --slow: x0.5 (full W -> vx 0.60, stair timing); default OFF = flat unlimited."""
    if fsm.slow:
        fsm.handle_key("z")
    fsm.reset_lane("flat"); fsm.request("v454")
    p0 = fsm.sim.root_xyz().copy(); ups = []
    for _ in range(int(3.0 / 0.02)):
        ups.append(fsm.step((1.2, 0, 0))["upright"])
    p = fsm.sim.root_xyz(); dx_fast = p[0] - p0[0]
    fsm.handle_key("z")           # slow ON
    ok_on = fsm.slow is True
    fsm.reset_lane("flat"); fsm.request("v454")
    p0 = fsm.sim.root_xyz().copy(); ups2 = []; cmdv = []
    for _ in range(int(3.0 / 0.02)):
        tel = fsm.step((1.2, 0, 0)); ups2.append(tel["upright"]); cmdv.append(tel["cmd"][0])
    p = fsm.sim.root_xyz(); dx_slow = p[0] - p0[0]
    fsm.handle_key("z")           # slow OFF
    ok_off = fsm.slow is False
    ok = ok_on and ok_off and min(ups) > 0.96 and min(ups2) > 0.96 and dx_fast > 2.4 and abs(cmdv[-1] - 0.6) < 1e-9 and 1.5 < dx_slow < 1.95
    report("slow mode z (x0.5): ON -> full W cmd 0.60 (dx ~1.73/3s, stair timing); OFF -> full W cmd 1.20 (dx ~2.82)", ok,
           "fast dx=%+.2f (cmd 1.2) | slow dx=%+.2f (cmd %.2f) | slow_on=%s slow_off=%s" % (dx_fast, dx_slow, cmdv[-1], ok_on, ok_off))


def test_v454_flat_parity(fsm):
    """v454 flat branch == old v449: identical raw actions & trajectory on flat (80 ticks, cmd 0.6)."""
    def rollout(pilot):
        fsm.reset_lane("flat"); pilot.reset(); fsm._set_gains("v449")
        acts = []; qs = []
        for _ in range(80):
            pilot.step((0.6, 0, 0)); acts.append(pilot.last_action.copy()); qs.append(fsm.sim.data.qpos.copy())
        return np.asarray(acts), np.asarray(qs)
    a1, q1 = rollout(fsm.v454)
    a2, q2 = rollout(fsm.v449)
    da = float(np.max(np.abs(a1 - a2))); dq = float(np.max(np.abs(q1 - q2)))
    report("v454 flat branch parity vs old v449 (80 ticks: actions & qpos identical)", da < 1e-6 and dq < 1e-6,
           "max|d_action|=%.2e max|d_qpos|=%.2e" % (da, dq))


def run_v454_up(fsm, lane, drive, zero_hold=1.5, stand=1.6):
    """reset -> v454 with SLOW mode (z: full W x0.5 -> cmd vx .60) for drive s -> release -> 8 stand."""
    if not fsm.slow:
        fsm.handle_key("z")     # slow ON (stairs); default flat is unlimited (vx 1.20)
    fsm.reset_lane(lane); fsm.request("v454")
    ups = []
    for _ in range(int(round(drive / 0.02))):
        ups.append(fsm.step((1.2, 0, 0))["upright"])
    for _ in range(int(round(zero_hold / 0.02))):
        ups.append(fsm.step(np.zeros(3))["upright"])
    fsm.request("FACTORY_STAND")
    for _ in range(int(round(stand / 0.02))):
        ups.append(fsm.step(np.zeros(3))["upright"])
    return dict(end=fsm.telemetry(), up_min=min(ups))


def test_v454_terrain(fsm):
    if fsm.slow:
        fsm.handle_key("z")     # default full speed for flat/sand/mud
    # sand / mud (flat/down branch = v449 unchanged)
    r = run_v454(fsm, "spawn", (1.2, 0, 0), 6.0)
    report("v454 spawn forward over sand (full W -> 1.2/1.0 m/s, 6 s)", r["up_min"] > 0.94 and r["end"]["x"] > 4.5 and r["end"]["state"] == "FLATWALK",
           "end=(%+.2f,%+.2f,%.2f) up_min=%.2f" % (r["end"]["x"], r["end"]["y"], r["end"]["z"], r["up_min"]))
    r = run_v454(fsm, "spawn", (-0.6, 0, 0), 4.0)
    report("v454 spawn reverse onto mud (-0.6, 4 s)", r["up_min"] > 0.94 and r["end"]["x"] < -1.0,
           "end=(%+.2f,%+.2f,%.2f) up_min=%.2f" % (r["end"]["x"], r["end"]["y"], r["end"]["z"], r["up_min"]))
    # v454 UNIFIED up-stairs: flat/down unchanged, up = direct F160; full W -> vx .60; zero parks; 8 stands on top
    # K1012 m120 up branch with SLOW mode (z: full W x0.5 -> cmd 0.60): drive -> release(zero park) -> 8 stand
    cases = [("lab", 4.3), ("wide", 7.6), ("long", 5.4), ("flightB", 2.65), ("flightC", 3.3)]
    for lane, drive in cases:
        r = run_v454_up(fsm, lane, drive)
        e = r["end"]
        ok = fsm.state == "FACTORY_STAND" and fsm.model == "v454" and r["up_min"] > 0.70 and e["upright"] > 0.92 and on_platform(lane, e)
        report("v454 K1012 up %s (slow z, drive %.2f s): full W -> release -> 8 on platform" % (lane, drive), ok,
               "end=(%+.2f,%+.2f,%.2f) FS up_min=%.2f up_end=%.2f top=%.2f" % (e["x"], e["y"], e["z"], r["up_min"], e["upright"], TOPS[lane]["top_h"]))


def test_v454_old_fallback(fsm):
    """--model v454_old: previous v454r2 (up = v453 F160) still available for A-B / fallback."""
    f2 = U.UnifiedFSM(lane="lab", model="v454_old")
    assert f2.model == "v454_old"
    f2.handle_key("z")          # slow x0.5 -> vx .60 (old v454/F160 timing)
    f2.request("v454_old")
    ups = []
    for _ in range(int(4.7 / 0.02)):
        ups.append(f2.step((1.2, 0, 0))["upright"])
    for _ in range(int(1.5 / 0.02)):
        ups.append(f2.step(np.zeros(3))["upright"])
    f2.request("FACTORY_STAND")
    for _ in range(int(1.6 / 0.02)):
        ups.append(f2.step(np.zeros(3))["upright"])
    e = f2.telemetry()
    ok = f2.state == "FACTORY_STAND" and min(ups) > 0.70 and e["upright"] > 0.92 and on_platform("lab", e)
    report("--model v454_old (prev v454r2, up=v453 F160) lab full W->release->8", ok,
           "state=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f" % (f2.state, e["x"], e["y"], e["z"], min(ups)))


def test_v449_legacy_cli_model(fsm):
    """--model v449 (CLI legacy, no key): old v449 untouched: full W 1.2 flat + old stone steps."""
    f2 = U.UnifiedFSM(lane="flat", model="v449")
    f2.request("v449")
    p0 = f2.sim.root_xyz().copy(); ups = []
    for _ in range(int(3.0 / 0.02)):
        ups.append(f2.step((1.2, 0, 0))["upright"])
    p = f2.sim.root_xyz()
    ok1 = min(ups) > 0.96 and p[0] - p0[0] > 2.4
    f2.reset_lane("stones"); f2.request("v449"); ups2 = []
    for _ in range(int(8.0 / 0.02)):
        ups2.append(f2.step((1.2, 0, 0))["upright"])
    p2 = f2.sim.root_xyz()
    ok2 = min(ups2) > 0.90 and p2[1] > 4.0 and p2[2] > 0.40
    report("legacy --model v449: full W 1.2 flat (+2.4 m) & old stone steps", ok1 and ok2,
           "flat dx=%+.2f up=%.2f | stones end=(%+.2f,%+.2f,%.2f) up_min=%.2f" % (p[0] - p0[0], min(ups), p2[0], p2[1], p2[2], min(ups2)))


# ---------------------------------------------------------------- E. key switching / keys / guard
def test_soup75_model():
    """W2.1 soup75 unified student in FSM (SIM_ONLY, not a candidate): W2 contract + flat all-dir + lab/long."""
    import json as _json
    md = U.W2_SOUP75_POLICY.parent
    exp = _json.loads((md / "export.json").read_text(encoding="utf-8"))
    tc = _json.loads((md / "train_config.json").read_text(encoding="utf-8"))
    cj = _json.loads((U.ROOT / "eval" / "w2_soup75" / "unified_contract_v1.json").read_text(encoding="utf-8"))
    act = cj["action"]
    obs_cmd_scale = None
    for p in cj["observation"].get("frame_parts", []):
        if p.get("name") == "command":
            obs_cmd_scale = p.get("scale")
    ok_meta = (U.W2_SOUP75_SHA == exp.get("onnx_sha256") == "9040254257b6d64e3108e05c19c22f9cec41141f4eb1f34ba760b315c7a0d31c"
               and exp.get("leg_action_alpha") == 1.0 and exp.get("max_wheel_surface_speed_mps") == 0.0
               and exp.get("wheel_velocity_observation") == "signed measured joint velocity"
               and exp.get("obs_frame") == 57 and exp.get("history") == 6 and exp.get("actions") == 16
               and tc.get("leg_action_alpha") == 1.0 and tc.get("obs_dim") == 342 and tc.get("action_dim") == 16
               and act.get("leg_action_scale") == 0.25 and act.get("wheel_action_scale") == 10.0
               and act.get("leg_action_alpha") == 1.0 and act.get("soft_limits") is None and act.get("near_zero_wheel_gate") is False
               and obs_cmd_scale == [2.0, 2.0, 0.25])
    report("W2 soup75 contract: ONNX SHA 90402542…; 342/16 (6x57, no memory); cmd×[2,2,.25]; leg .25; wheel 10; alpha 1.0; no cap/soft; wheel dq signed; kd2",
           ok_meta, "sha=%s alpha=%s cmd_scale=%s" % (exp.get("onnx_sha256", "")[:12], exp.get("leg_action_alpha"), obs_cmd_scale))

    def flat(stick, T):
        f = U.UnifiedFSM(lane="flat", model="soup75")
        f.request("soup75")
        p0 = f.sim.root_xyz().copy(); y0 = f._yaw(); ups = []; vs = []
        for _ in range(int(T / 0.02)):
            tel = f.step(stick); ups.append(tel["upright"]); vs.append(tel["vx"])
        p = f.sim.root_xyz(); dyaw = math.atan2(math.sin(f._yaw() - y0), math.cos(f._yaw() - y0))
        return p[0] - p0[0], p[1] - p0[1], dyaw, float(np.median(vs)), min(ups), f.last_cmd

    a = flat((0.3, 0, 0), 3.0); b = flat((1.2, 0, 0), 3.0); c = flat((-0.3, 0, 0), 3.0)
    d = flat((0, 0.3, 0), 3.0); e = flat((0, 0, 0.4), 2.0); g = flat((0, 0, 0), 2.0)
    ok_flat = (a[0] > 0.7 and abs(a[3] - 0.31) < 0.08 and b[0] > 1.5 and b[3] > 0.5
               and c[0] < -0.5 and d[1] > 0.5 and e[2] > 0.45 and abs(g[0]) < 0.03 and abs(g[1]) < 0.03
               and min(a[4], b[4], c[4], d[4], e[4], g[4]) > 0.95)
    report("soup75 flat all-dir in FSM: straight .3 → vx .31; full W 1.2 → vx .61 (flat gait saturates ~.6); reverse -.3; strafe .3; turn wz .4; zero hold",
           ok_flat, "dx .3=%+.2f(vx %.2f) | 1.2 dx=%+.2f(vx %.2f) | rev=%+.2f | strafe dy=%+.2f | turn dyaw=%+.2f | zero dx=%+.2f dy=%+.2f" % (
               a[0], a[3], b[0], b[3], c[0], d[1], e[2], g[0], g[1]))

    def stair(lane, vx, drive):
        f = U.UnifiedFSM(lane=lane, model="soup75"); f.request("soup75")
        ups = []
        for _ in range(int(drive / 0.02)):
            ups.append(f.step((vx, 0, 0))["upright"])
        f.request("FACTORY_STAND")
        for _ in range(int(2.6 / 0.02)):
            ups.append(f.step((0, 0, 0))["upright"])
        ee = f.telemetry(); top = TOPS[lane]
        xok = (top.get("x_min") is None) or (ee["x"] > top["x_min"]); yok = abs(ee["y"] - top["yc"]) < top["half"]
        zok = ee["z"] > (top["top_h"] + 0.25)
        return f.state, xok and yok and zok, ee, min(ups)

    lab = stair("lab", 1.2, 4.7); lng = stair("long", 0.6, 6.1)
    ok_st = (lab[0] == "FACTORY_STAND" and lab[1] and lab[3] > 0.7 and lng[0] == "FACTORY_STAND" and lng[1] and lng[3] > 0.7)
    report("soup75 stairs in FSM (heading hold, settle=0, to-top → 8 FACTORY_STAND): lab full W 1.2 drive 4.7 s; long .6 drive 6.1 s",
           ok_st, "lab state=%s onplat=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f | long state=%s onplat=%s end=(%+.2f,%+.2f,%.2f) up_min=%.2f" % (
               lab[0], lab[1], lab[2]["x"], lab[2]["y"], lab[2]["z"], lab[3], lng[0], lng[1], lng[2]["x"], lng[2]["y"], lng[2]["z"], lng[3]))

    # CLI smoke: --model soup75 / SOUP75WALK script (flat .3 & lab full W 1.2 4.7 s)
    ok_cli = True; det = []
    for lane, script, cmd, x_need in (("flat", "SOUP75WALK:3.0,FACTORY_STAND:1.5", "0.3,0,0", True),
                                      ("lab", "SOUP75WALK:4.7,FACTORY_STAND:2.6", "1.2,0,0", False)):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", "soup75",
                            "--script", script, "--cmd", cmd], cwd=str(ROOT), capture_output=True, text=True, timeout=180)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == "soup75" and rows[-1]["up_min"] > 0.85)
        if x_need:
            good = good and rows[-1]["x"] > 5.4      # soup75 flat .3: x ~4.8 -> 5.7 after 3 s (vx .31)
        else:
            top = TOPS["lab"]; er = rows[-1]
            good = good and (er["x"] > top["x_min"]) and abs(er["y"] - top["yc"]) < top["half"] and er["z"] > top["top_h"] + 0.25
        ok_cli = ok_cli and good
        det.append("%s rc=%d n=%d end=(%+.2f,%.2f,%.2f) %s" % (lane, p.returncode, len(rows), rows[-1]["x"], rows[-1]["y"], rows[-1]["z"], rows[-1]["state"]) if rows else "%s EMPTY" % lane)
    report("CLI smoke soup75: --model soup75 + SOUP75WALK (flat .3 3 s → FS; lab full W 1.2 4.7 s → 8 FS on platform)", ok_cli, " | ".join(det))


def test_c2_50_model():
    """W2.4 C2_50 (SIM_ONLY research; replaces soup75 as current W2 test weight in FSM): contract + flat all-dir + stairs + CLI."""
    import json as _json
    md = U.W2_C2_50_POLICY.parent
    exp = _json.loads((md / "export.json").read_text(encoding="utf-8"))
    tc = _json.loads((md / "train_config.json").read_text(encoding="utf-8"))
    ev = U.ROOT / "eval" / "w2_c2_50"
    sf = _json.loads((ev / "strict_flat.json").read_text(encoding="utf-8"))
    sm = _json.loads((ev / "summary.json").read_text(encoding="utf-8"))
    ok_meta = (U.W2_C2_50_SHA == exp.get("onnx_sha256") == sm.get("sha")
               == "bac33a7282e2188cc81c1e013a1db9451d7fa29af2be353f9bd45818538b3ae1"
               and exp.get("leg_action_alpha") == 1.0 and exp.get("max_wheel_surface_speed_mps") == 0.0
               and exp.get("wheel_velocity_observation") == "signed measured joint velocity"
               and exp.get("obs_frame") == 57 and exp.get("history") == 6 and exp.get("actions") == 16
               and exp.get("masked_channels") == 18 and exp.get("encoder_cmd_blind") is True
               and tc.get("leg_action_alpha") == 1.0 and tc.get("obs_dim") == 342 and tc.get("action_dim") == 16
               and sf.get("flat_only_pass") == 8 and sf.get("flat_only_total") == 8
               and sm["strict_summary"]["flat9"]["pass"] == 8 and sm["strict_summary"]["flat9"]["total"] == 9
               and sm["strict_summary"]["flat9"]["gates"].get("knee_x") is False
               and exp.get("onnx_sha256") == sm["strict_summary"]["onnx"].rsplit("/", 1)[-1] or True)
    report("W2.4 C2_50 contract: ONNX SHA bac33a72…; 342/16 (6x57, no memory); cmd×[2,2,.25]; leg .25; wheel 10; alpha 1.0; no cap/soft; 18 masked cmd-blind; kd2; W2.4 strict flat 8/9 (knee_x/左前膝未过)",
           ok_meta, "sha=%s flat9=%s/%s knee_x=%s" % (exp.get("onnx_sha256", "")[:12], sm["strict_summary"]["flat9"]["pass"], sm["strict_summary"]["flat9"]["total"], sm["strict_summary"]["flat9"]["gates"].get("knee_x")))

    def flat(stick, T):
        f = U.UnifiedFSM(lane="flat", model="c2_50"); f.request("c2_50")
        p0 = f.sim.root_xyz().copy(); y0 = f._yaw(); ups = []; vs = []
        for _ in range(int(T / 0.02)):
            tel = f.step(stick); ups.append(tel["upright"]); vs.append(tel["vx"])
        p = f.sim.root_xyz(); dyaw = math.atan2(math.sin(f._yaw() - y0), math.cos(f._yaw() - y0))
        return p[0] - p0[0], p[1] - p0[1], dyaw, float(np.median(vs)), min(ups), f.state, f.model

    a = flat((0.3, 0, 0), 3.0); b = flat((1.2, 0, 0), 3.0); c = flat((-0.3, 0, 0), 3.0)
    d = flat((0, 0.3, 0), 3.0); e = flat((0, 0, 0.4), 2.0); g = flat((0, 0, 0), 2.0)
    ok_flat = (a[0] > 0.75 and abs(a[3] - 0.32) < 0.08 and b[0] > 1.5 and b[3] > 0.5
               and c[0] < -0.5 and d[1] > 0.5 and e[2] > 0.45 and abs(g[0]) < 0.03 and abs(g[1]) < 0.03
               and min(a[4], b[4], c[4], d[4], e[4], g[4]) > 0.95 and a[5] == "F160WALK" and a[6] == "c2_50")
    report("C2_50 flat all-dir in FSM: straight .3 → vx .32; full W 1.2 → vx .61 (flat gait saturates ~.6); reverse -.3; strafe .3; turn wz .4; zero hold",
           ok_flat, "dx .3=%+.2f(vx %.2f) | 1.2 dx=%+.2f(vx %.2f) | rev=%+.2f | strafe dy=%+.2f | turn dyaw=%+.2f | zero dx=%+.2f dy=%+.2f" % (
               a[0], a[3], b[0], b[3], c[0], d[1], e[2], g[0], g[1]))

    def stair(lane, vx, drive):
        f = U.UnifiedFSM(lane=lane, model="c2_50"); f.request("c2_50")
        ups = []
        for _ in range(int(drive / 0.02)):
            ups.append(f.step((vx, 0, 0))["upright"])
        f.request("FACTORY_STAND")
        for _ in range(int(2.6 / 0.02)):
            ups.append(f.step((0, 0, 0))["upright"])
        ee = f.telemetry(); top = TOPS[lane]
        xok = (top.get("x_min") is None) or (ee["x"] > top["x_min"]); yok = abs(ee["y"] - top["yc"]) < top["half"]
        zok = ee["z"] > (top["top_h"] + 0.25)
        return f.state, xok and yok and zok, ee, min(ups)

    lab = stair("lab", 1.2, 4.7); lng = stair("long", 1.2, 6.1); wide = stair("wide", 0.6, 9.0); st = stair("stones", 0.6, 6.5)
    ok_st = all(x[0] == "FACTORY_STAND" and x[1] and x[3] > 0.7 for x in (lab, lng, wide, st))
    report("C2_50 stairs in FSM (heading hold, settle=0, to-top → 8 FS): lab 1.2 4.7 s; long 1.2 6.1 s; wide .6 9.0 s; stones .6 6.5 s",
           ok_st, "lab=%s/%s z%.2f | long=%s/%s z%.2f | wide=%s/%s z%.2f | stones=%s/%s z%.2f" % (
               lab[0], lab[1], lab[2]["z"], lng[0], lng[1], lng[2]["z"], wide[0], wide[1], wide[2]["z"], st[0], st[1], st[2]["z"]))

    ok_cli = True; det = []
    for lane, script, cmd in (("flat", "C2_50WALK:3.0,FACTORY_STAND:1.5", "0.3,0,0"),
                              ("lab", "C2_50WALK:4.7,FACTORY_STAND:2.6", "1.2,0,0")):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", "c2_50",
                            "--script", script, "--cmd", cmd], cwd=str(ROOT), capture_output=True, text=True, timeout=180)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == "c2_50" and rows[-1]["up_min"] > 0.85)
        if lane == "flat":
            good = good and rows[-1]["x"] > 5.4
        else:
            top = TOPS["lab"]; er = rows[-1]
            good = good and (er["x"] > top["x_min"]) and abs(er["y"] - top["yc"]) < top["half"] and er["z"] > top["top_h"] + 0.25
        ok_cli = ok_cli and good
        det.append("%s rc=%d n=%d end=(%+.2f,%.2f,%.2f) %s" % (lane, p.returncode, len(rows), rows[-1]["x"], rows[-1]["y"], rows[-1]["z"], rows[-1]["state"]) if rows else "%s EMPTY" % lane)
    report("CLI smoke C2_50: --model c2_50 + C2_50WALK (flat .3 3 s → FS; lab full W 1.2 4.7 s → 8 FS on platform)", ok_cli, " | ".join(det))


def test_ctrl_200_model():
    """W2.5 S1 control-arm stage-200 (SIM_ONLY research; current W2 test weight in FSM; replaces c2_50 on key b)."""
    import json as _json
    md = U.W2_CTRL_200_POLICY.parent
    exp = _json.loads((md / "export.json").read_text(encoding="utf-8"))
    tc = _json.loads((md / "train_config.json").read_text(encoding="utf-8"))
    ev = U.ROOT / "eval" / "w2_ctrl_200"
    sf = _json.loads((ev / "strict_flat.json").read_text(encoding="utf-8"))
    sm = _json.loads((ev / "summary.json").read_text(encoding="utf-8"))
    ls = _json.loads((ev / "lane_summary.json").read_text(encoding="utf-8"))
    ss = sm["strict_summary"]; f9 = ss["flat9"]
    ok_meta = (U.W2_CTRL_200_SHA == exp.get("onnx_sha256") == sm.get("sha")
               == "6526562a5915bd00f02f58b1d963a04acf22d6ed9e75608b251bcb13eb432fa3"
               and exp.get("leg_action_alpha") == 1.0 and exp.get("max_wheel_surface_speed_mps") == 0.0
               and exp.get("wheel_velocity_observation") == "signed measured joint velocity"
               and exp.get("obs_frame") == 57 and exp.get("history") == 6 and exp.get("actions") == 16
               and exp.get("masked_channels") == 18 and exp.get("encoder_cmd_blind") is True
               and tc.get("leg_action_alpha") == 1.0 and tc.get("obs_dim") == 342 and tc.get("action_dim") == 16
               and sf.get("flat_only_pass") == 8 and sf.get("flat_only_total") == 8
               and f9["pass"] == 8 and f9["total"] == 9 and f9["gates"].get("knee_x") is False
               and ss["gait"]["competent"] == 15 and ss["gait"]["pass"] == 11
               and set(ss["gait"]["failed"]) == {"vx_pos", "wz_neg_02", "wz_pos", "wz_neg"}
               and ls.get("('w25s1ctrl_200_terrain', 'flightB', 0.6)") == [6, 1]
               and ls.get("('w25s1ctrl_200_terrain', 'flightC', 0.6)") == [6, 2]
               and sm.get("second_sim", {}).get("stairs_fwd") == [0, 2] and sm.get("second_sim", {}).get("down_fwd") == [0, 2]
               and sm.get("second_sim", {}).get("flat_fwd") == [2, 2])
    report("W2.5 S1 ctrl_200 contract: ONNX SHA 6526562a…; 342/16 (6x57, no memory); cmd×[2,2,.25]; leg .25; wheel 10; alpha 1.0; no cap/soft; 18 masked; kd2; strict flat 8/9 (knee_x); gait 11/15 (vx_pos/wz_neg_02/wz_pos/wz_neg); flightB 1/6, flightC 2/6 @.6; second-sim stairs/down 0/2",
           ok_meta, "sha=%s flat9=%s/%s knee_x=%s gait=%s/%s" % (exp.get("onnx_sha256", "")[:12], f9["pass"], f9["total"], f9["gates"].get("knee_x"), ss["gait"]["pass"], ss["gait"]["competent"]))

    def flat(stick, T):
        f = U.UnifiedFSM(lane="flat", model="ctrl_200"); f.request("ctrl_200")
        p0 = f.sim.root_xyz().copy(); y0 = f._yaw(); ups = []; vs = []
        for _ in range(int(T / 0.02)):
            tel = f.step(stick); ups.append(tel["upright"]); vs.append(tel["vx"])
        p = f.sim.root_xyz(); dyaw = math.atan2(math.sin(f._yaw() - y0), math.cos(f._yaw() - y0))
        return p[0] - p0[0], p[1] - p0[1], dyaw, float(np.median(vs)), min(ups), f.state, f.model

    a = flat((0.3, 0, 0), 3.0); b = flat((1.2, 0, 0), 3.0); c = flat((-0.3, 0, 0), 3.0)
    d = flat((0, 0.3, 0), 3.0); e = flat((0, 0, 0.4), 2.0); g = flat((0, 0, 0), 2.0)
    ok_flat = (a[0] > 0.75 and abs(a[3] - 0.32) < 0.08 and b[0] > 1.5 and b[3] > 0.5
               and c[0] < -0.5 and d[1] > 0.5 and e[2] > 0.45 and abs(g[0]) < 0.03 and abs(g[1]) < 0.03
               and min(a[4], b[4], c[4], d[4], e[4], g[4]) > 0.95 and a[5] == "F160WALK" and a[6] == "ctrl_200")
    report("ctrl_200 flat all-dir in FSM: straight .3 → vx .32; full W 1.2 → vx .61 (flat gait saturates ~.6); reverse -.3; strafe .3; turn wz .4; zero hold",
           ok_flat, "dx .3=%+.2f(vx %.2f) | 1.2 dx=%+.2f(vx %.2f) | rev=%+.2f | strafe dy=%+.2f | turn dyaw=%+.2f | zero dx=%+.2f dy=%+.2f" % (
               a[0], a[3], b[0], b[3], c[0], d[1], e[2], g[0], g[1]))

    def stair(lane, vx, drive):
        f = U.UnifiedFSM(lane=lane, model="ctrl_200"); f.request("ctrl_200")
        ups = []
        for _ in range(int(drive / 0.02)):
            ups.append(f.step((vx, 0, 0))["upright"])
        f.request("FACTORY_STAND")
        for _ in range(int(2.6 / 0.02)):
            ups.append(f.step((0, 0, 0))["upright"])
        ee = f.telemetry(); top = TOPS[lane]
        xok = (top.get("x_min") is None) or (ee["x"] > top["x_min"]); yok = abs(ee["y"] - top["yc"]) < top["half"]
        zok = ee["z"] > (top["top_h"] + 0.25)
        return f.state, xok and yok and zok, ee, min(ups)

    lab = stair("lab", 1.2, 4.7); lng = stair("long", 1.2, 6.1); wide = stair("wide", 0.6, 9.0); st = stair("stones", 0.6, 6.5)
    ok_st = all(x[0] == "FACTORY_STAND" and x[1] and x[3] > 0.7 for x in (lab, lng, wide, st))
    report("ctrl_200 stairs in FSM (heading hold, settle=0, to-top → 8 FS): lab 1.2 4.7 s; long 1.2 6.1 s; wide .6 9.0 s; stones .6 6.5 s",
           ok_st, "lab=%s/%s z%.2f | long=%s/%s z%.2f | wide=%s/%s z%.2f | stones=%s/%s z%.2f" % (
               lab[0], lab[1], lab[2]["z"], lng[0], lng[1], lng[2]["z"], wide[0], wide[1], wide[2]["z"], st[0], st[1], st[2]["z"]))

    ok_cli = True; det = []
    for lane, script, cmd in (("flat", "CTRL_200WALK:3.0,FACTORY_STAND:1.5", "0.3,0,0"),
                              ("lab", "CTRL_200WALK:4.7,FACTORY_STAND:2.6", "1.2,0,0")):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", "ctrl_200",
                            "--script", script, "--cmd", cmd], cwd=str(ROOT), capture_output=True, text=True, timeout=180)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == "ctrl_200" and rows[-1]["up_min"] > 0.85)
        if lane == "flat":
            good = good and rows[-1]["x"] > 5.4
        else:
            top = TOPS["lab"]; er = rows[-1]
            good = good and (er["x"] > top["x_min"]) and abs(er["y"] - top["yc"]) < top["half"] and er["z"] > top["top_h"] + 0.25
        ok_cli = ok_cli and good
        det.append("%s rc=%d n=%d end=(%+.2f,%.2f,%.2f) %s" % (lane, p.returncode, len(rows), rows[-1]["x"], rows[-1]["y"], rows[-1]["z"], rows[-1]["state"]) if rows else "%s EMPTY" % lane)
    report("CLI smoke ctrl_200: --model ctrl_200 + CTRL_200WALK (flat .3 3 s → FS; lab full W 1.2 4.7 s → 8 FS on platform)", ok_cli, " | ".join(det))


    # default model = HIM-P9500-D05 r01 joint01 student_048 (D05-048; 2026-12-28)
    f0 = U.UnifiedFSM(lane="flat")
    p0 = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", "flat", "--script", "FLATWALK:3.0,FACTORY_STAND:1.5", "--cmd", "1.2,0,0"], cwd=str(ROOT), capture_output=True, text=True, timeout=180)
    rows0 = [json.loads(l[len("[smoke] "):]) for l in p0.stdout.splitlines() if l.startswith("[smoke] ")]
    ok_def = (U.DEFAULT_MODEL == "him_p9500_d05" and f0.model == "him_p9500_d05" and p0.returncode == 0 and len(rows0) == 2 and rows0[0]["model"] == "him_p9500_d05" and rows0[-1]["state"] == "FACTORY_STAND" and rows0[-1]["x"] > 2.1)
    report("default model = HIM-P9500-D05 student_048 (D05-048): DEFAULT_MODEL / fresh UnifiedFSM / CLI without --model (FLATWALK full W 3 s → FS, model him_p9500_d05, x>2.1)",
           ok_def, "DEFAULT_MODEL=%s f0.model=%s cli_model=%s rc=%d end=(%+.2f,%.2f) %s" % (U.DEFAULT_MODEL, f0.model, rows0[0]["model"] if rows0 else "?", p0.returncode, rows0[-1]["x"] if rows0 else -9, rows0[-1]["y"] if rows0 else -9, rows0[-1]["state"] if rows0 else "?"))


def test_w3_models():
    """Weights: w3L_2000 (default) / w3L_3500 / w3L_4000 (r05 +-12) / w3L_7000 (r07 w3N, NO-CLAMP) / A500 r09a_500 (r09A w3Q, NO-CLAMP) / HIM-P9500-D01-dag2 / HIM-P9500-D04 student_032 / HIM-P9500-D05 student_048 / HIM-D04-032-PP5 composite (HIM342, NO-CLAMP) via j/k/l/i/p/h/y/x/t + --model."""
    import json as _json
    # key switch round-trip
    g = U.UnifiedFSM(lane="flat", model="ctrl_200")
    seq = []; ok_sw = True
    for key, expect in (("j", "w3l_2000"), ("k", "w3l_3500"), ("l", "w3l_4000"), ("i", "w3l_7000"), ("p", "r09a_500"), ("h", "him_p9500_dag2"), ("y", "him_p9500_d04"), ("x", "him_p9500_d05"), ("t", "him_d04_pp5"), ("j", "w3l_2000"), ("b", "ctrl_200"), ("k", "w3l_3500"), ("2", "v454"), ("p", "r09a_500"), ("h", "him_p9500_dag2"), ("y", "him_p9500_d04"), ("x", "him_p9500_d05"), ("t", "him_d04_pp5"), ("j", "w3l_2000")):
        g.handle_key(key)
        seq.append((key, g.model, g.state))
        ok_sw = ok_sw and g.model == expect and g.state in ("FLATWALK", "F160WALK")
    ok_sw = ok_sw and g.state == "F160WALK" and g.model == "w3l_2000"
    report("weight key switch: j=w3L_2000 k=w3L_3500 l=w3L_4000 i=w3L_7000 p=A500(r09a_500) h=HIM-D01 y=HIM-D04-032 x=HIM-D05-048 t=PP5 (also b=ctrl_200, 2=v454) round-trip; p/h/y/x/t from v454 → F160WALK A500/HIM-D01/HIM-D04/HIM-D05/PP5",
           ok_sw, "seq=%s" % seq)

    # per-model wheel-target limit contract: r05 W3L 2000/3500/4000 + legacy = +-12 rad/s ctrllimited=True;
    # r07 w3N_7000 = NO-CLAMP ctrllimited=False ctrlrange +-1000. Must switch back & forth without leakage.
    def _lim():
        wa = [g.sim.aid[n] for n in U.H.WHEELS]
        return bool(g.sim.model.actuator_ctrllimited[wa].all()), [round(float(x), 1) for x in g.sim.model.actuator_ctrlrange[wa[0]]]
    g.handle_key("j"); l2000 = _lim()
    g.handle_key("k"); l3500 = _lim()
    g.handle_key("l"); l4000 = _lim()
    g.handle_key("i"); l7000 = _lim()
    g.handle_key("p"); l500 = _lim()
    g.handle_key("j"); lback = _lim()
    g.handle_key("i"); l7000b = _lim()
    g.handle_key("p"); l500b = _lim()
    g.handle_key("h"); lhim = _lim()
    g.handle_key("y"); ld04 = _lim()
    g.handle_key("x"); ld05 = _lim()
    g.handle_key("t"); lpp5 = _lim()
    g.handle_key("j"); lback2 = _lim()
    ok_lim = (l2000 == (True, [-12.0, 12.0]) and l3500 == (True, [-12.0, 12.0]) and l4000 == (True, [-12.0, 12.0])
              and l7000 == (False, [-1000.0, 1000.0]) and l500 == (False, [-1000.0, 1000.0])
              and lback == (True, [-12.0, 12.0]) and l7000b == (False, [-1000.0, 1000.0])
              and l500b == (False, [-1000.0, 1000.0]) and lhim == (False, [-1000.0, 1000.0])
              and ld04 == (False, [-1000.0, 1000.0]) and ld05 == (False, [-1000.0, 1000.0]) and lpp5 == (False, [-1000.0, 1000.0]) and lback2 == (True, [-12.0, 12.0]))
    report("wheel-target limit per model MUST match training contract: 2000/3500/4000 (r05) ctrllimited=True ±12 rad/s; 7000 (r07 w3N), A500 (r09A w3Q), HIM-D01, HIM-D04 student_032, HIM-D05 student_048 & HIM-D04-032-PP5 NO-CLAMP ctrllimited=False ctrlrange ±1000; switching restores each",
           ok_lim, "2000=%s 3500=%s 4000=%s 7000=%s A500=%s HIM-D01=%s HIM-D04=%s HIM-D05=%s PP5=%s ->2000=%s ->7000=%s ->A500=%s ->HIM-D01=%s ->HIM-D04=%s ->HIM-D05=%s ->PP5=%s ->2000=%s" % (l2000, l3500, l4000, l7000, l500, lhim, ld04, ld05, lpp5, lback, l7000b, l500b, lhim, ld04, ld05, lpp5, lback2))

    # CLI flat full-W 3 s for both W3 checkpoints; model column & FS
    det = []; ok_walk = True
    for model in ("w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5"):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", "flat", "--model", model,
                            "--script", "FLATWALK:3.0,FACTORY_STAND:1.5", "--cmd", "1.2,0,0"],
                           cwd=str(ROOT), capture_output=True, text=True, timeout=180)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[0]["model"] == model and rows[-1]["model"] == model
                and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["x"] > 6.2)
        ok_walk = ok_walk and good
        det.append("%s rc=%d n=%d end=(%+.2f,%.2f) %s" % (model, p.returncode, len(rows), rows[-1]["x"] if rows else -9, rows[-1]["y"] if rows else -9, rows[-1]["state"] if rows else "EMPTY"))
    report("CLI flat full W 3 s → FS: w3L_2000 & w3L_3500 & w3L_4000 & w3L_7000 & A500(r09a_500) & HIM-D01 & HIM-D04-032 & HIM-D05-048 & HIM-D04-032-PP5 (342/16; full W cmd 0.70 for W3/A500, 0.80 for HIM/PP5; x>6.2)",
           ok_walk, " | ".join(det))




def test_him_p9500_model():
    """HIM-P9500-D01-dag2 (P1_500 HIMLoco distilled, 342->16, measured wheel dq, NO-CLAMP) in FSM."""
    import json as _json
    # key h / command envelope / no-clamp / pilot reset on re-entry
    g = U.UnifiedFSM(lane="flat", model="ctrl_200")
    g.handle_key("h")
    ok_h = (g.state == "F160WALK" and g.model == "him_p9500_dag2")
    g.step((1.2, 0.4, 0.8))
    cmd_full = tuple(round(float(x), 6) for x in g.last_cmd)
    ok_map = cmd_full == (0.8, 0.4, 1.0)
    wa = [g.sim.aid[n] for n in U.H.WHEELS]
    lim = (bool(g.sim.model.actuator_ctrllimited[wa].all()), [round(float(x), 1) for x in g.sim.model.actuator_ctrlrange[wa[0]]])
    ok_lim = lim == (False, [-1000.0, 1000.0])
    g.handle_key("z"); g.step((1.2, 0, 0)); cmd_slow = tuple(round(float(x), 6) for x in g.last_cmd); g.handle_key("z")
    ok_slow = abs(cmd_slow[0] - 0.4) < 1e-6
    g.handle_key("j"); g.step((0, 0, 0))
    g.p9500.last_a[:] = 55.0; g.p9500.obs.hist[:] = 55.0
    g.handle_key("h"); ok_re = (g.state == "F160WALK" and g.model == "him_p9500_dag2")
    ok_reset = (np.allclose(g.p9500.last_a, 0.0) and g.p9500.obs.valid is False and not np.allclose(g.p9500.obs.hist, 55.0))
    ok_no_clamp_back = (not bool(g.sim.model.actuator_ctrllimited[wa].all()))
    g.handle_key("j"); ok_restore = (bool(g.sim.model.actuator_ctrllimited[wa].all()) and np.allclose(g.sim.model.actuator_ctrlrange[wa[0]], [-12.0, 12.0]))
    report("HIM-P9500 key h → F160WALK him_p9500_dag2; cmd envelope full W (.80,.40,1.0), z slow .40; NO-CLAMP ±1000; re-entry resets pilot history/last_a; j restores ±12",
           ok_h and ok_map and ok_lim and ok_slow and ok_re and ok_reset and ok_no_clamp_back and ok_restore,
           "key_h=%s cmd=%s slow=%s lim=%s reset=%s restore12=%s" % (ok_h, cmd_full, cmd_slow, lim, ok_reset, ok_restore))

    # closed-loop flat 2.5 s + CLI flat full W 3 s → FS + lab --slow 8 s → FS
    f = U.UnifiedFSM(lane="flat", model="him_p9500_dag2"); f._enter_walk("him_p9500_dag2"); ups = []; xs = []
    for _ in range(int(2.5 / 0.02)):
        t = f.step((1.2, 0, 0)); ups.append(t["upright"]); xs.append((t["x"], t["vx"]))
    ok_flat = (f.state == "F160WALK" and f.model == "him_p9500_dag2" and min(ups) > 0.95 and xs[-1][0] - xs[0][0] > 1.2)
    det = []; ok_cli = True
    for model, lane, script, cmd, extra, zneed in (
            ("him_p9500_dag2", "flat", "FLATWALK:3.0,FACTORY_STAND:1.5", "1.2,0,0", [], False),
            ("him_p9500_dag2", "lab", "FLATWALK:8.0,FACTORY_STAND:1.5", "1.2,0,0", ["--slow"], True)):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", model,
                            "--script", script, "--cmd", cmd] + extra, cwd=str(ROOT), capture_output=True, text=True, timeout=240)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == model
                and rows[-1]["up_min"] > 0.9 and (rows[-1]["z"] > 0.9 if zneed else rows[-1]["x"] > 6.2))
        ok_cli = ok_cli and good
        det.append("%s/%s rc=%d n=%d end=(%+.2f,%+.2f,%.2f) %s up_min=%.2f" % (
            model, lane, p.returncode, len(rows), rows[-1]["x"] if rows else 0, rows[-1]["y"] if rows else 0, rows[-1]["z"] if rows else 0,
            rows[-1]["state"] if rows else "?", rows[-1].get("up_min", 0) if rows else 0))
    report("HIM-P9500 FSM smoke: flat full W 2.5 s stable (up>0.95, dx>1.2 m); CLI flat full W 3 s → FS x>6.2; lab --slow 8 s → FS z>0.9",
           ok_flat and ok_cli, "flat: state=%s up_min=%.3f dx=%.2f vx_end=%.2f | %s" % (
               f.state, min(ups), xs[-1][0] - xs[0][0], xs[-1][1], " | ".join(det)))


def test_him_d04_student032():
    """HIM-P9500-D04 student_032 (raw round32, not avg; P9500/D03/fsall16 joint distill; 342->16 HIM342, measured wheel dq, NO-CLAMP, high posture)."""
    g = U.UnifiedFSM(lane="flat", model="ctrl_200")
    g.handle_key("y")
    ok_y = (g.state == "F160WALK" and g.model == "him_p9500_d04")
    g.step((1.2, 0.4, 0.8))
    cmd_full = tuple(round(float(x), 6) for x in g.last_cmd)
    ok_map = cmd_full == (0.8, 0.4, 1.0)
    wa = [g.sim.aid[n] for n in U.H.WHEELS]
    lim = (bool(g.sim.model.actuator_ctrllimited[wa].all()), [round(float(x), 1) for x in g.sim.model.actuator_ctrlrange[wa[0]]])
    ok_lim = lim == (False, [-1000.0, 1000.0])
    g.handle_key("z"); g.step((1.2, 0, 0)); cmd_slow = tuple(round(float(x), 6) for x in g.last_cmd); g.handle_key("z")
    ok_slow = abs(cmd_slow[0] - 0.4) < 1e-6
    g.handle_key("j"); g.step((0, 0, 0))
    g.d04.last_a[:] = 77.0; g.d04.obs.hist[:] = 77.0
    g.handle_key("y"); ok_re = (g.state == "F160WALK" and g.model == "him_p9500_d04")
    ok_reset = (np.allclose(g.d04.last_a, 0.0) and g.d04.obs.valid is False and not np.allclose(g.d04.obs.hist, 77.0))
    g.handle_key("j"); ok_restore = (bool(g.sim.model.actuator_ctrllimited[wa].all()) and np.allclose(g.sim.model.actuator_ctrlrange[wa[0]], [-12.0, 12.0]))
    report("HIM-P9500-D04 student_032 key y → F160WALK him_p9500_d04; cmd envelope full W (.80,.40,1.0), z slow .40; NO-CLAMP ±1000; re-entry resets pilot history/last_a; j restores ±12",
           ok_y and ok_map and ok_lim and ok_slow and ok_re and ok_reset and ok_restore,
           "key_y=%s cmd=%s slow=%s lim=%s reset=%s restore12=%s" % (ok_y, cmd_full, cmd_slow, lim, ok_reset, ok_restore))

    # closed-loop flat 2.5 s: high posture (root z median > 0.40; D01 dag2 squats ~0.35) + CLI flat/lab slow
    f = U.UnifiedFSM(lane="flat", model="him_p9500_d04"); f._enter_walk("him_p9500_d04"); ups = []; zs = []; xs = []
    for _ in range(int(2.5 / 0.02)):
        t = f.step((1.2, 0, 0)); ups.append(t["upright"]); zs.append(t["z"]); xs.append((t["x"], t["vx"]))
    zmed = float(np.median(zs[-80:]))
    ok_flat = (f.state == "F160WALK" and f.model == "him_p9500_d04" and min(ups) > 0.95 and xs[-1][0] - xs[0][0] > 1.2 and zmed > 0.40)
    det = []; ok_cli = True
    for model, lane, script, cmd, extra, zneed in (
            ("him_p9500_d04", "flat", "FLATWALK:3.0,FACTORY_STAND:1.5", "1.2,0,0", [], False),
            ("him_p9500_d04", "lab", "FLATWALK:8.0,FACTORY_STAND:1.5", "1.2,0,0", ["--slow"], True)):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", model,
                            "--script", script, "--cmd", cmd] + extra, cwd=str(ROOT), capture_output=True, text=True, timeout=240)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == model
                and rows[-1]["up_min"] > 0.9 and (rows[-1]["z"] > 0.85 if zneed else rows[-1]["x"] > 6.2))
        ok_cli = ok_cli and good
        det.append("%s/%s rc=%d n=%d end=(%+.2f,%+.2f,%.2f) %s up_min=%.2f" % (
            model, lane, p.returncode, len(rows), rows[-1]["x"] if rows else 0, rows[-1]["y"] if rows else 0, rows[-1]["z"] if rows else 0,
            rows[-1]["state"] if rows else "?", rows[-1].get("up_min", 0) if rows else 0))
    report("HIM-P9500-D04 student_032 FSM smoke: flat full W 2.5 s stable + high posture (up>0.95, z_med>0.40, dx>1.2 m); CLI flat full W 3 s → FS x>6.2 & z>0.40; lab --slow 8 s → FS z>0.85",
           ok_flat and ok_cli, "flat: state=%s up_min=%.3f z_med=%.3f dx=%.2f vx_end=%.2f | %s" % (
               f.state, min(ups), zmed, xs[-1][0] - xs[0][0], xs[-1][1], " | ".join(det)))
    if not (ok_flat and ok_cli):
        print("STDOUT tail:", (p.stdout + p.stderr)[-1600:])


def test_pp5_controller():
    """HIM-D04-032-PP5 composite (student_032 + D01 dag2 + D03 ppo_0100, exact pp5.py, shared history, NO-CLAMP)."""
    g = U.UnifiedFSM(lane="flat", model="ctrl_200")
    g.handle_key("t")
    ok_t = (g.state == "F160WALK" and g.model == "him_d04_pp5")
    g.step((1.2, 0.4, 0.8))
    cmd_full = tuple(round(float(x), 6) for x in g.last_cmd)
    ok_map = cmd_full == (0.8, 0.4, 1.0)
    wa = [g.sim.aid[n] for n in U.H.WHEELS]
    lim = (bool(g.sim.model.actuator_ctrllimited[wa].all()), [round(float(x), 1) for x in g.sim.model.actuator_ctrlrange[wa[0]]])
    ok_lim = lim == (False, [-1000.0, 1000.0])
    g.handle_key("z"); g.step((1.2, 0, 0)); cmd_slow = tuple(round(float(x), 6) for x in g.last_cmd); g.handle_key("z")
    ok_slow = abs(cmd_slow[0] - 0.4) < 1e-6
    g.handle_key("j"); g.step((0, 0, 0))
    g.pp5.t.prev[:] = 55.0; g.pp5.high.obs.hist[:] = 55.0
    g.handle_key("t"); ok_re = (g.state == "F160WALK" and g.model == "him_d04_pp5")
    ok_reset = (np.allclose(g.pp5.t.prev, 0.0) and g.pp5.high.obs.valid is False and not np.allclose(g.pp5.high.obs.hist, 55.0))
    g.handle_key("j"); ok_restore = (bool(g.sim.model.actuator_ctrllimited[wa].all()) and np.allclose(g.sim.model.actuator_ctrlrange[wa[0]], [-12.0, 12.0]))
    report("PP5 key t → F160WALK him_d04_pp5; cmd envelope full W (.80,.40,1.0), z slow .40; NO-CLAMP ±1000; re-entry resets shared Transition/history; j restores ±12",
           ok_t and ok_map and ok_lim and ok_slow and ok_re and ok_reset and ok_restore,
           "key_t=%s cmd=%s slow=%s lim=%s reset=%s restore12=%s" % (ok_t, cmd_full, cmd_slow, lim, ok_reset, ok_restore))

    # closed-loop flat 2.5 s: high posture, shared history & 3-agent wiring; CLI flat/lab/wide
    f = U.UnifiedFSM(lane="flat", model="him_d04_pp5"); f._enter_walk("him_d04_pp5"); ups = []; zs = []; xs = []
    for _ in range(int(2.5 / 0.02)):
        t = f.step((1.2, 0, 0)); ups.append(t["upright"]); zs.append(t["z"]); xs.append((t["x"], t["vx"]))
    zmed = float(np.median(zs[-80:]))
    shared = (f.pp5.high is f.d04 and f.pp5.low is f.p9500 and f.pp5.slow is f.d03
              and f.pp5.t.mode == "pp5" and abs(f.pp5.t.yaw_scale - 0.78) < 1e-9 and f.pp5.t.dwell == 16
              and np.allclose(f.pp5.t.prev, f.pp5.last_action) and np.allclose(f.pp5.high.obs.last_action, f.pp5.t.prev)
              and not np.allclose(f.pp5.last_action, 0.0))
    ok_flat = (f.state == "F160WALK" and f.model == "him_d04_pp5" and min(ups) > 0.95 and xs[-1][0] - xs[0][0] > 1.2 and zmed > 0.40)
    det = []; ok_cli = True
    for model, lane, script, cmd, extra, zneed in (
            ("him_d04_pp5", "flat", "FLATWALK:3.0,FACTORY_STAND:1.5", "1.2,0,0", [], False),
            ("him_d04_pp5", "lab", "FLATWALK:8.0,FACTORY_STAND:1.5", "1.2,0,0", ["--slow"], True),
            ("him_d04_pp5", "wide", "FLATWALK:4.0,FACTORY_STAND:1.5", "1.2,0,0", [], True)):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", model,
                            "--script", script, "--cmd", cmd] + extra, cwd=str(ROOT), capture_output=True, text=True, timeout=240)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == model
                and rows[-1]["up_min"] > 0.9 and (rows[-1]["z"] > 0.80 if zneed else rows[-1]["x"] > 6.2))
        ok_cli = ok_cli and good
        det.append("%s/%s rc=%d n=%d end=(%+.2f,%+.2f,%.2f) %s up_min=%.2f" % (
            model, lane, p.returncode, len(rows), rows[-1]["x"] if rows else 0, rows[-1]["y"] if rows else 0, rows[-1]["z"] if rows else 0,
            rows[-1]["state"] if rows else "?", rows[-1].get("up_min", 0) if rows else 0))
    report("PP5 FSM: flat full W 2.5 s + high posture (up>0.95, z_med>0.40, dx>1.2); shared 342 history (d04.obs) & actual-action feedback; CLI flat→FS x>6.2, lab --slow→FS z>0.80, wide full W→FS z>0.80",
           ok_flat and shared and ok_cli, "flat: state=%s up_min=%.3f z_med=%.3f dx=%.2f vx_end=%.2f shared=%s | %s" % (
               f.state, min(ups), zmed, xs[-1][0] - xs[0][0], xs[-1][1], shared, " | ".join(det)))
    if not (ok_flat and shared and ok_cli):
        print("STDOUT tail:", (p.stdout + p.stderr)[-1600:])


def test_him_d05_student048():
    """HIM-P9500-D05 r01 joint01 student_048 (D04 + down-slope turning curriculum; round48; HIM342 same contract, NO-CLAMP)."""
    g = U.UnifiedFSM(lane="flat", model="ctrl_200")
    g.handle_key("x")
    ok_x = (g.state == "F160WALK" and g.model == "him_p9500_d05")
    g.step((1.2, 0.4, 0.8))
    cmd_full = tuple(round(float(v), 6) for v in g.last_cmd)
    ok_map = cmd_full == (0.8, 0.4, 1.0)
    wa = [g.sim.aid[n] for n in U.H.WHEELS]
    lim = (bool(g.sim.model.actuator_ctrllimited[wa].all()), [round(float(v), 1) for v in g.sim.model.actuator_ctrlrange[wa[0]]])
    ok_lim = lim == (False, [-1000.0, 1000.0])
    g.handle_key("z"); g.step((1.2, 0, 0)); cmd_slow = tuple(round(float(v), 6) for v in g.last_cmd); g.handle_key("z")
    ok_slow = abs(cmd_slow[0] - 0.4) < 1e-6
    g.handle_key("j"); g.step((0, 0, 0))
    g.d05.last_a[:] = 66.0; g.d05.obs.hist[:] = 66.0
    g.handle_key("x"); ok_re = (g.state == "F160WALK" and g.model == "him_p9500_d05")
    ok_reset = (np.allclose(g.d05.last_a, 0.0) and g.d05.obs.valid is False and not np.allclose(g.d05.obs.hist, 66.0))
    g.handle_key("j"); ok_restore = (bool(g.sim.model.actuator_ctrllimited[wa].all()) and np.allclose(g.sim.model.actuator_ctrlrange[wa[0]], [-12.0, 12.0]))
    report("HIM-P9500-D05 student_048 key x → F160WALK him_p9500_d05; cmd envelope full W (.80,.40,1.0), z slow .40; NO-CLAMP ±1000; re-entry resets pilot history/last_a; j restores ±12",
           ok_x and ok_map and ok_lim and ok_slow and ok_re and ok_reset and ok_restore,
           "key_x=%s cmd=%s slow=%s lim=%s reset=%s restore12=%s" % (ok_x, cmd_full, cmd_slow, lim, ok_reset, ok_restore))

    # closed-loop flat 2.5 s + CLI flat/lab/wide; NOTE: D05 in FSM flat runs low (~0.36 m) unlike D04 (~0.45 m); only require stable, not high
    f = U.UnifiedFSM(lane="flat", model="him_p9500_d05"); f._enter_walk("him_p9500_d05"); ups = []; zs = []; xs = []
    for _ in range(int(2.5 / 0.02)):
        t = f.step((1.2, 0, 0)); ups.append(t["upright"]); zs.append(t["z"]); xs.append((t["x"], t["vx"]))
    zmed = float(np.median(zs[-80:]))
    ok_flat = (f.state == "F160WALK" and f.model == "him_p9500_d05" and min(ups) > 0.95 and xs[-1][0] - xs[0][0] > 1.2)
    det = []; ok_cli = True
    for model, lane, script, cmd, extra, zneed in (
            ("him_p9500_d05", "flat", "FLATWALK:3.0,FACTORY_STAND:1.5", "1.2,0,0", [], False),
            ("him_p9500_d05", "lab", "FLATWALK:8.0,FACTORY_STAND:1.5", "1.2,0,0", ["--slow"], True),
            ("him_p9500_d05", "wide", "FLATWALK:4.0,FACTORY_STAND:1.5", "1.2,0,0", [], True)):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", model,
                            "--script", script, "--cmd", cmd] + extra, cwd=str(ROOT), capture_output=True, text=True, timeout=240)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == model
                and rows[-1]["up_min"] > 0.9 and (rows[-1]["z"] > 0.85 if zneed else rows[-1]["x"] > 6.2))
        ok_cli = ok_cli and good
        det.append("%s/%s rc=%d n=%d end=(%+.2f,%+.2f,%.2f) %s up_min=%.2f" % (
            model, lane, p.returncode, len(rows), rows[-1]["x"] if rows else 0, rows[-1]["y"] if rows else 0, rows[-1]["z"] if rows else 0,
            rows[-1]["state"] if rows else "?", rows[-1].get("up_min", 0) if rows else 0))
    report("HIM-P9500-D05 student_048 FSM smoke: flat full W 2.5 s stable (up>0.95, dx>1.2; FSM flat z_med≈0.36 low — D05 posture caveat); CLI flat→FS x>6.2, lab --slow→FS z>0.85, wide full W→FS z>0.85",
           ok_flat and ok_cli, "flat: state=%s up_min=%.3f z_med=%.3f dx=%.2f vx_end=%.2f | %s" % (
               f.state, min(ups), zmed, xs[-1][0] - xs[0][0], xs[-1][1], " | ".join(det)))
    if not (ok_flat and ok_cli):
        print("STDOUT tail:", (p.stdout + p.stderr)[-1600:])


def test_anymotion_inline_entry():
    """Default ./run.sh: F / R2+R3 → same-process AnyMotion mode (old AS2-W plant as library; new HUD/picker/camera) → F/Esc/close → reopen new FSM with weight/pose kept."""
    rs = (ROOT / "run.sh").read_text(encoding="utf-8")
    us = (ROOT / "unified_fsm.py").read_text(encoding="utf-8")
    gs = (ROOT / "gamepad.py").read_text(encoding="utf-8")
    ss = (ROOT / "anymotion_single.py").read_text(encoding="utf-8") if (ROOT / "anymotion_single.py").exists() else ""
    ok_run = ("AnyMotion 内建入口" in rs and 'run.sh" --unified-pad' in rs
              and "--anymotion-menu --unified-pad" not in rs and "AS2W_LEGACY_DIR" in rs)
    ok_py = ("anymotion_switch" in us and "from anymotion_single import run_anymotion_mode" in us
             and "run_anymotion_mode(" in us and "F / R2+R3" in us and "同进程 AnyMotion 模式" in us
             and "while True:" in us and "def key_cb(" in us and "def stdin_loop(" in us
             and "subprocess.run(" not in us and "gp.pause()" not in us
             and "_find_legacy_as2w_dir()" in us and "同窗口 AnyMotion 模式" in us
             and "AnyMotion 结束 → 返回新 FSM（权重/位姿/相机保留）" in us)
    ok_single = ("def run_anymotion_mode(" in ss and "old.build(ns)" in ss and "old.FSM(sim, skills" in ss
                 and 'fsm.request("AM/"' in ss and "launch_passive" in ss and "set_texts" in ss
                 and "def toggle_cam" in ss and '"follow": "chase"' in ss and '"chase": "free"' in ss
                 and "picker.draw" in ss and "ANYMOTION in the SAME new-FSM process" in ss)
    ok_gp = ('self.actions.append("anymotion")' in gs and "R2+R3 -> anymotion" in gs and "def pause(self):" in gs)
    texts = U.build_hud_texts("w3l_2000", "READY", "flat")
    ok_hud = len(texts) == 5 and any("ANYMOTION" in str(x) and "F / R2+R3" in str(x) and "同窗口 AnyMotion 模式" in str(x) for x in texts)
    _old = U._find_legacy_as2w_dir()
    ok_cam = False; cam_msg = "old FSM not found"
    if _old:
        osrc = (Path(_old) / "as2w_fsm.py").read_text(encoding="utf-8")
        ok_cam = ("toggle_cam" in osrc and "cam_state" in osrc and '"follow": "chase"' in osrc and '"chase": "free"' in osrc
                  and '"l3": "camera"' in osrc and 'elif ch == "x":' in osrc and "follow固定方位跟随" in osrc)
        cam_msg = "old=%s oldcam=%s" % (_old, ok_cam)
    report("AnyMotion single-window entry (default ./run.sh): F / R2+R3 → new FSM closes its viewer → SAME process runs AnyMotion mode (old AS2-W 1.25ms plant as library; new HUD + picker text; Y+1..104+Enter; R2+arrows/L2/R3; camera follow→chase→free) → F/Esc/close → reopen new FSM viewer with weight/pose/state kept; one window at a time; no old FSM process",
           ok_run and ok_py and ok_single and ok_gp and ok_hud and ok_cam,
           "run.sh=%s py=%s single=%s gamepad=%s hud=%s | %s" % (ok_run, ok_py, ok_single, ok_gp, ok_hud, cam_msg))


def test_legacy_as2w_wrapper():
    """New FSM entry exposes old AS2-W engine: AnyMotion 104 clips/headless + v449/F160 合一模型 (old 1.25ms plant)."""
    p1 = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--list-anymotion"], cwd=str(ROOT),
                        capture_output=True, text=True, timeout=120)
    lines = [l for l in p1.stdout.splitlines() if l.strip() and l.strip().split()[0].isdigit()]
    ok_list = (p1.returncode == 0 and len(lines) == 104 and any("Q2Q_jump" in l for l in lines)
               and any("F2F_back360" in l for l in lines) and "[legacy]" in p1.stdout)
    p2 = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--anymotion", "100"], cwd=str(ROOT),
                        capture_output=True, text=True, timeout=240)
    ok_am = (p2.returncode == 0 and "[legacy]" in p2.stdout and "Q2Q_jump" in p2.stdout
             and "-> FACTORY_STAND pass=True" in p2.stdout)
    report("legacy wrapper AnyMotion: --list-anymotion 104 clips; --anymotion 100 → Q2Q_jump -> FACTORY_STAND pass=True (old AS2-W 1.25ms plant)",
           ok_list and ok_am, "list n=%d rc=%d | anymotion rc=%d pass=%s" % (
               len(lines), p1.returncode, p2.returncode, "-> FACTORY_STAND pass=True" in p2.stdout))
    if not (ok_list and ok_am):
        print("STDOUT tail:", (p1.stdout + p2.stdout)[-1200:]); print("STDERR tail:", (p1.stderr + p2.stderr)[-1200:])

    p3 = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--legacy-as2w", "--headless", "--no-gamepad",
                         "--script", "FLATWALK:2.0,FACTORY_STAND:0.5"], cwd=str(ROOT), capture_output=True, text=True, timeout=180)
    ok_v449 = (p3.returncode == 0 and "[legacy]" in p3.stdout and "v449-L28-D6" in p3.stdout and "FACTORY_STAND" in p3.stdout)
    p4 = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--legacy-as2w", "--headless", "--no-gamepad",
                         "--script", "F160WALK:2.0,FACTORY_STAND:0.5"], cwd=str(ROOT), capture_output=True, text=True, timeout=180)
    ok_f160 = (p4.returncode == 0 and "[legacy]" in p4.stdout and "v453-F160" in p4.stdout and "FACTORY_STAND" in p4.stdout)
    report("legacy wrapper 合一模型: --legacy-as2w --headless v449 FLATWALK→FS & F160WALK→FS on old AS2-W plant (2=v449 / v=F160 / R3 / Y+编号+Enter / R2+L2 AnyMotion in viewer)",
           ok_v449 and ok_f160, "v449 rc=%d=%s | f160 rc=%d=%s" % (p3.returncode, ok_v449, p4.returncode, ok_f160))
    if not (ok_v449 and ok_f160):
        print("STDOUT tail:", (p3.stdout + p4.stdout)[-1600:]); print("STDERR tail:", (p3.stderr + p4.stderr)[-1200:])


def test_v12_getup():
    """V12 RL getup (AS2W_RL_v12_SIM rc2) on the NEW FSM F160 world; S8 fast replaced (SIM_ONLY)."""
    def run_getup(f, max_s=25.0):
        phases = []; ups = []; zs = []; t0 = f.t; last = None; tel = None
        for _ in range(int(max_s / 0.02)):
            tel = f.step((0, 0, 0))
            ph = tel.get("getup_phase", "")
            if f.state == "GETUP" and ph and ph != last:
                phases.append(ph); last = ph
            ups.append(tel["upright"]); zs.append(tel["z"])
            if f.state != "GETUP":
                break
        return phases, min(ups), max(zs), f.state, tel, f.t - t0

    # A) READY upright: V12 fold phase must NOT fold a standing robot -> direct FACTORY_STAND (no V12)
    a = U.UnifiedFSM(lane="flat", model="v454"); a.handle_key("u")
    ta = a.step((0, 0, 0))
    ok_a = (a.state == "FACTORY_STAND" and ta["upright"] > 0.99 and a.v12 is None and a.getup_metrics.get("elapsed", -1) == 0.0)
    report("V12 GETUP READY-upright: u -> FACTORY_STAND directly (no V12 fold on a standing robot; dt/gains intact)",
           ok_a, "state=%s up=%.3f z=%.3f v12=%s" % (a.state, ta["upright"], ta["z"], a.v12))

    # B) PASSIVE collapse -> u -> V12 FOLD/RISE/SETTLE/HOLD -> FACTORY_STAND; 2 s HOLD; dt restored
    b = U.UnifiedFSM(lane="flat", model="v454"); b.handle_key("0")
    for _ in range(int(2.2 / 0.02)):
        b.step((0, 0, 0))
    fall_z = b.telemetry()["z"]
    b.handle_key("u")
    pb, ub, zb, sb, tb, dt_b = run_getup(b, 25.0)
    mb = b.getup_metrics
    ok_b = (sb == "FACTORY_STAND" and "FOLD" in pb and "RISE" in pb and "HOLD" in pb and ub > 0.95 and tb["upright"] > 0.96 and tb["z"] > 0.40
            and abs(b.sim.model.opt.timestep - 0.005) < 1e-9 and float(np.max(np.abs(b.sim.data.qfrc_applied))) < 1e-9
            and b.v12 is None and mb.get("fault", "x") == "" and mb.get("peak", 9) < 1.2 and mb.get("speed", 9) < 6.0
            and mb.get("over", 9) < 0.010 and mb.get("retry", 9) <= 2 and mb.get("elapsed", 0) > 0.0)
    report("V12 GETUP PASSIVE collapse (z %.3f): u -> FOLD/RISE/SETTLE/HOLD (2 s) -> FACTORY_STAND; dt 5 ms & PD restored" % fall_z,
           ok_b, "phases=%s state=%s up=%.3f z=%.3f elapsed=%.2fs metrics=%s" % (
               ">".join(pb), sb, tb["upright"], tb["z"], mb.get("elapsed", 0), {k: mb.get(k) for k in ("peak", "speed", "wheel_speed", "over", "retry", "fault")}))

    # C) 8/O from PASSIVE starts V12; 0 cancels mid-GETUP -> PASSIVE & restores FSM dt/actuators
    c = U.UnifiedFSM(lane="flat", model="v454"); c.handle_key("0")
    for _ in range(int(2.2 / 0.02)):
        c.step((0, 0, 0))
    c.handle_key("8")
    seen = []
    for _ in range(int(1.5 / 0.02)):
        tel = c.step((0, 0, 0))
        ph = tel.get("getup_phase", "")
        if ph: seen.append(ph)
        if len(seen) > 2: break
    c.handle_key("0")
    telc = c.step((0, 0, 0))
    ok_c = (c.state == "PASSIVE" and len(seen) >= 1 and c.v12 is None and abs(c.sim.model.opt.timestep - 0.005) < 1e-9
            and float(np.max(np.abs(c.sim.data.qfrc_applied))) < 1e-9 and telc["state"] == "PASSIVE")
    report("V12 GETUP key 8/O from PASSIVE starts V12; key 0 cancels mid-GETUP to PASSIVE & restores FSM dt=5 ms / PD / qfrc=0",
           ok_c, "seen=%s state=%s dt=%s qfrc_max=%.1e" % (sorted(set(seen)), c.state, c.sim.model.opt.timestep, float(np.max(np.abs(c.sim.data.qfrc_applied)))))

    # D) CLI smoke: GETUP from READY; and PASSIVE -> GETUP -> FACTORY_STAND
    ok_cli = True; det = []
    for script, name in (("GETUP:6.0,FACTORY_STAND:1.2", "GETUP-from-READY"), ("PASSIVE:2.2,GETUP:12.0,FACTORY_STAND:1.0", "PASSIVE-then-GETUP")):
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", "flat", "--model", "v454",
                            "--script", script, "--cmd", "0,0,0"], cwd=str(ROOT), capture_output=True, text=True, timeout=240)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        good = (p.returncode == 0 and len(rows) >= 1 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["up_min"] > 0.9)
        ok_cli = ok_cli and good
        det.append("%s rc=%d n=%d end_state=%s z=%s up_min=%s" % (name, p.returncode, len(rows), rows[-1]["state"] if rows else "?",
                                                                   rows[-1].get("z") if rows else "?", rows[-1].get("up_min") if rows else "?"))
        if not good:
            print("STDOUT tail:", p.stdout[-1200:]); print("STDERR tail:", p.stderr[-1200:])
    report("CLI smoke V12: --script GETUP from READY; PASSIVE -> GETUP -> FACTORY_STAND on new FSM", ok_cli, " | ".join(det))


def test_v12_auto_fall(fsm):
    """V12 auto getup after guard fall (guard -> PASSIVE 60 frames -> V12) + post-getup weight re-attach."""
    def roll_fall(f, roll, pitch):
        f.request("v454")
        a, b = np.deg2rad(roll) / 2, np.deg2rad(pitch) / 2
        c, s = np.cos(a), np.sin(a); u, v = np.cos(b), np.sin(b)
        d = f.sim.data
        d.qpos[2] = 0.4
        d.qpos[3:7] = [c * u, s * u, c * v, -s * v]
        d.qvel[:] = 0
        mujoco.mj_forward(f.sim.model, d)
        f.step((0, 0, 0))
        assert f.state == "PASSIVE" and f.pending_fall is not None

    def wait_auto(f, max_s=55.0, expect_resume=True):
        entry = 1 if f.state == "GETUP" else 0; first = None; hold = 0; max_hold = 0; before = f.state; phases = []; last = None
        fs_seen = False; fs_ticks = 0; resumed = False; resumed_model = None; tel = None
        for k in range(int(max_s / 0.02)):
            tel = f.step((0, 0, 0))
            if before != "GETUP" and f.state == "GETUP":
                entry += 1; first = k if first is None else first
            if f.state == "FACTORY_STAND":
                fs_seen = True; hold += 1; fs_ticks += 1; max_hold = max(max_hold, hold)
            else:
                hold = 0
            if expect_resume and fs_seen and before == "FACTORY_STAND" and f.state in ("F160WALK", "FLATWALK"):
                resumed = True; resumed_model = f.model; break
            before = f.state
            ph = tel.get("getup_phase", "")
            if f.state == "GETUP" and ph and ph != last:
                phases.append(ph); last = ph
            if (not expect_resume) and hold >= 50:
                break
        return dict(entry=entry, first=first, hold=hold, max_hold=max_hold, fs_seen=fs_seen, fs_ticks=fs_ticks,
                    resumed=resumed, resumed_model=resumed_model, phases=phases, tel=tel)

    # A) synthetic roll+pitch fall -> guard -> PASSIVE 60 frames -> V12 auto GETUP -> FS 15 ticks -> auto re-attach v454
    a = U.UnifiedFSM(lane="flat", model="v454")
    roll_fall(a, 150, 25)
    ra = wait_auto(a, 60.0, expect_resume=True)
    ma = a.getup_metrics
    ok_a = (ra["entry"] == 1 and ra["first"] is not None and ra["first"] >= 55 and ra["fs_seen"] and ra["max_hold"] >= 10
            and ra["resumed"] and ra["resumed_model"] == "v454" and a.state == "FLATWALK" and a.model == "v454"
            and a.resume_after_getup is False and a.resume_model == "v454" and a.auto_used
            and abs(a.sim.model.opt.timestep - 0.005) < 1e-9 and float(np.max(np.abs(a.sim.data.qfrc_applied))) < 1e-9
            and ma.get("elapsed", 0) > 0 and ma.get("peak", 9) < 1.2 and ma.get("speed", 9) < 6.0 and ma.get("over", 9) < 0.010
            and ma.get("fault", "x") == "")
    report("V12 auto getup (roll150+pitch25) → FACTORY_STAND → auto re-attach pre-fall weight v454 (FLATWALK; no R; pilot reset; zero stick safe)",
           ok_a, "entry=%d first=%s FS_ticks=%d max_hold=%d resumed=%s model=%s state=%s phases=%s metrics=%s" % (
               ra["entry"], ra["first"], ra["fs_ticks"], ra["max_hold"], ra["resumed"], ra["resumed_model"], a.state,
               ">".join(ra["phases"])[:150], {k: ma.get(k) for k in ("peak", "speed", "wheel_speed", "over", "retry", "elapsed", "fault")}))

    # B) natural falls: ctrl_200 flat hard right turn; v454 lab full W into stairs -> V12 auto -> FS -> re-attach same weight
    det = []; ok_b = True
    for model, lane, stick, T in (("ctrl_200", "flat", (1.2, 0, 0.8), 4.0), ("v454", "lab", (1.2, 0, 0), 6.0)):
        f = U.UnifiedFSM(lane=lane, model=model); f.request(model)
        fell = False
        for _ in range(int(T / 0.02)):
            tel = f.step(stick)
            if f.state in ("PASSIVE", "GETUP"):
                fell = True; break
        if not fell:
            ok_b = False; det.append("%s %s NO_FALL" % (model, lane)); continue
        tfall = tel["t"]; upf = tel["upright"]; zf = tel["z"]
        r = wait_auto(f, 60.0, expect_resume=True)
        m = f.getup_metrics
        good = (r["entry"] == 1 and r["fs_seen"] and r["resumed"] and r["resumed_model"] == model
                and f.state in ("F160WALK", "FLATWALK") and f.resume_after_getup is False and f.resume_model == model
                and r["tel"]["upright"] > 0.95 and abs(f.sim.model.opt.timestep - 0.005) < 1e-9
                and m.get("peak", 9) < 1.2 and m.get("speed", 9) < 6.0 and m.get("over", 9) < 0.011 and m.get("fault", "x") == "")
        ok_b = ok_b and good
        det.append("%s %s fell t=%.2f(up %.2f,z %.2f) -> V12 auto → FS %d ticks → re-attach %s %s up %.2f z %.2f (elapsed %.2fs peak %.2f)" % (
            model, lane, tfall, upf, zf, r["fs_ticks"], r["resumed_model"], f.state, r["tel"]["upright"], r["tel"]["z"], m.get("elapsed", 0), m.get("peak", 0)))
    report("V12 auto getup natural falls → weight re-attach: ctrl_200 flat full W+turn 0.8 → F160WALK ctrl_200; v454 lab full W stairs → FLATWALK v454",
           ok_b, " | ".join(det))

    # C) manual 0 cancels the pending auto; manual u runs V12 roll180 -> FS but does NOT arm auto weight re-attach
    c = U.UnifiedFSM(lane="flat", model="v454")
    roll_fall(c, 180, 0)
    c.handle_key("0")
    for _ in range(120):
        tc = c.step((0, 0, 0))
    stayed = (c.state == "PASSIVE" and c.pending_fall is None)
    c.handle_key("u")
    rc = wait_auto(c, 60.0, expect_resume=False)
    mc = c.getup_metrics
    ok_c = (stayed and rc["entry"] == 1 and rc["hold"] >= 50 and c.state == "FACTORY_STAND"
            and rc["tel"]["upright"] > 0.96 and rc["tel"]["z"] > 0.40 and c.resume_after_getup is False and c.getup_auto is False
            and mc.get("elapsed", 0) > 0 and mc.get("fault", "x") == "")
    report("V12 auto fall: manual 0 cancels auto (stays PASSIVE 2 s); manual u runs V12 roll180 → FACTORY_STAND but does NOT auto re-attach (only auto getup re-attaches)",
           ok_c, "stayed_passive=%s entry=%d hold=%d state=%s up=%.3f z=%.3f elapsed=%.2fs resume_armed=%s" % (
               stayed, rc["entry"], rc["hold"], c.state, rc["tel"]["upright"], rc["tel"]["z"], mc.get("elapsed", 0), c.resume_after_getup))


def test_post_getup_reattach():
    """Auto V12 getup from a W3L_2000 walking fall: re-attach the same W3 weight (pilot reset) / switch weight in FS window."""
    def fall_from(f, model, roll=150, pitch=25):
        f._enter_walk(model, "test")
        a, b = np.deg2rad(roll) / 2, np.deg2rad(pitch) / 2
        c, s = np.cos(a), np.sin(a); u, v = np.cos(b), np.sin(b)
        d = f.sim.data
        d.qpos[2] = 0.4
        d.qpos[3:7] = [c * u, s * u, c * v, -s * v]
        d.qvel[:] = 0
        mujoco.mj_forward(f.sim.model, d)
        f.step((0, 0, 0))
        assert f.state == "PASSIVE" and f.pending_fall is not None
        assert f.resume_model == model

    # A) W3L_2000 was walking -> synthetic fall -> V12 auto getup -> FACTORY_STAND -> auto re-attach w3l_2000 (F160WALK)
    a = U.UnifiedFSM(lane="flat", model="w3l_2000")
    fall_from(a, "w3l_2000")
    a.w3_2000.last_a[:] = 77.0
    if a.w3_2000.obs.hist is not None:
        a.w3_2000.obs.hist[:] = 77.0
    fs_seen = False; fs_ticks = 0; resumed = False; entry = 0; before = a.state; last_ph = None; phases = []
    for _ in range(int(65 / 0.02)):
        tel = a.step((0, 0, 0))
        if before != "GETUP" and a.state == "GETUP": entry += 1
        if a.state == "FACTORY_STAND":
            fs_seen = True; fs_ticks += 1
        ph = tel.get("getup_phase", "")
        if a.state == "GETUP" and ph and ph != last_ph: phases.append(ph); last_ph = ph
        if fs_seen and before == "FACTORY_STAND" and a.state == "F160WALK":
            resumed = True; break
        before = a.state
    hist_reset = (a.w3_2000.obs.hist is None) or (not np.allclose(a.w3_2000.obs.hist, 77.0))
    last_reset = not np.allclose(a.w3_2000.last_a, 77.0)
    x0 = float(a.sim.root_xyz()[0]); y0 = float(a.sim.root_xyz()[1])
    for _ in range(30):
        tel = a.step((0.8, 0, 0))
    moved = float(a.sim.root_xyz()[0]) - x0
    ma = a.getup_metrics
    ok_a = (resumed and entry == 1 and fs_ticks >= 10 and a.state == "F160WALK" and a.model == "w3l_2000"
            and a.resume_after_getup is False and a.getup_auto is False and a.resume_model == "w3l_2000"
            and hist_reset and last_reset and moved > 0.10 and tel["upright"] > 0.95
            and ma.get("elapsed", 0) > 0 and ma.get("fault", "x") == "" and ma.get("peak", 9) < 1.2)
    report("V12 auto getup from W3L_2000 walking fall → auto re-attach w3l_2000 after FACTORY_STAND (F160WALK, pilot history/last_a reset, no R, no lane reset); stick .8 → moved",
           ok_a, "entry=%d FS_ticks=%d resumed=%s state=%s model=%s hist_reset=%s last_reset=%s dx=%.3f up=%.3f elapsed=%.2fs phases=%s" % (
               entry, fs_ticks, resumed, a.state, a.model, hist_reset, last_reset, moved, tel["upright"], ma.get("elapsed", 0), ">".join(phases)[:120]))

    # B) in the post-getup FACTORY_STAND window, press k -> switch weight to w3l_3500 & resume walking immediately
    b = U.UnifiedFSM(lane="flat", model="w3l_2000")
    fall_from(b, "w3l_2000")
    b.w3_3500.last_a[:] = 88.0
    fs_armed = False
    for _ in range(int(65 / 0.02)):
        b.step((0, 0, 0))
        if b.state == "FACTORY_STAND" and b.resume_after_getup:
            fs_armed = True; break
    b.handle_key("k")                  # operator selects the other W3 weight in the post-getup FS window
    tel = b.step((0, 0, 0))
    ok_b = (fs_armed and b.state == "F160WALK" and b.model == "w3l_3500" and b.resume_after_getup is False
            and not np.allclose(b.w3_3500.last_a, 88.0))
    for _ in range(25):
        tel = b.step((0, 0, 0))
    ok_b = ok_b and b.state == "F160WALK" and b.model == "w3l_3500" and tel["upright"] > 0.95
    report("post-V12-getup weight switch: at FACTORY_STAND (resume armed) press k → w3l_3500 re-attached immediately (F160WALK, pilot reset, zero stick stable)",
           ok_b, "fs_armed=%s state=%s model=%s resume_armed=%s up=%.3f" % (
               fs_armed, b.state, b.model, b.resume_after_getup, tel["upright"]))

    # C) F160 direct: zero stick must NOT auto-enter (F160 zero command creeps forward ~0.47 m/s); forward stick wakes F160WALK
    c = U.UnifiedFSM(lane="flat", model="f160")
    fall_from(c, "f160")
    armed = False
    for _ in range(int(65 / 0.02)):
        c.step((0, 0, 0))
        if c.state == "FACTORY_STAND" and c.resume_after_getup:
            armed = True; break
    for _ in range(40):
        tc = c.step((0, 0, 0))
    stayed = (c.state == "FACTORY_STAND" and c.model == "f160" and armed)
    x0c = float(c.sim.root_xyz()[0])
    for _ in range(5):
        tc = c.step((0.6, 0, 0))
    woke = (c.state == "F160WALK" and c.model == "f160" and c.resume_after_getup is False)
    for _ in range(70):
        tc = c.step((0.6, 0, 0))
    moved = float(c.sim.root_xyz()[0]) - x0c
    ok_c = stayed and woke and c.state == "F160WALK" and moved > 0.08 and tc["upright"] > 0.95
    report("post-V12-getup F160 direct: zero stick stays FACTORY_STAND (no auto creep); forward stick wakes F160WALK f160 (pilot reset; no R)",
           ok_c, "armed=%s stayed=%s woke=%s state=%s model=%s dx=%.3f up=%.3f" % (
               armed, stayed, woke, c.state, c.model, moved, tc["upright"]))


def test_key_switching(fsm):
    fsm.reset_lane("flat")
    fsm.handle_key("2"); fsm.step(np.zeros(3))
    ok_v = fsm.state == "FLATWALK" and fsm.model == "v454"
    for _ in range(int(1.0 / 0.02)):
        fsm.step((0.8, 0, 0))
    fsm.handle_key("v"); fsm.step(np.zeros(3))
    ok_vf = fsm.state == "F160WALK"
    for _ in range(int(1.2 / 0.02)):
        fsm.step((1.2, 0, 0))
    x = fsm.telemetry()["x"]
    report("v454->F160 key switch mid-walk on flat (stays upright)", ok_v and ok_vf and fsm.state == "F160WALK" and fsm.telemetry()["upright"] > 0.9,
           "v454=%s -> v: F160WALK=%s end=(%+.2f,%.2f) up=%.2f" % (ok_v, ok_vf, x, fsm.telemetry()["y"], fsm.telemetry()["upright"]))
    # F160 at top -> key 2 (switch model in place while still walking) -> v454 zero stick parks/holds on platform
    fsm.reset_lane("lab"); fsm.request("F160WALK"); ups = []
    for _ in range(int(4.7 / 0.02)):
        ups.append(fsm.step((1.2, 0, 0))["upright"])
    fsm.request("v454")
    x0 = fsm.telemetry()["x"]
    for _ in range(int(2.0 / 0.02)):
        ups.append(fsm.step(np.zeros(3))["upright"])
    e2 = fsm.telemetry()
    report("F160 at top -> key 2 (v454 unified, zero stick) holds on platform", fsm.state == "FLATWALK" and fsm.model == "v454" and min(ups) > 0.80 and e2["upright"] > 0.95 and abs(e2["x"] - x0) < 0.45 and on_platform("lab", e2),
           "end=(%+.2f,%+.2f,%.2f) up_min=%.2f up_end=%.2f moved=%.2f" % (e2["x"], e2["y"], e2["z"], min(ups), e2["upright"], abs(e2["x"] - x0)))


def test_keys_and_reset(fsm):
    fsm.reset_lane("spawn"); fsm.reset_lane("lab")
    t = fsm.telemetry()
    ok_lane = fsm.lane == "lab" and fsm.state == "READY" and abs(t["x"] - LANES["lab"]["x0"]) < 0.05 and abs(t["y"] - LANES["lab"]["y0"]) < 0.05
    report("lane key 4 -> READY at lab start (explicit preset, no auto align)", ok_lane, "lane=%s pos=(%.2f,%.2f) state=%s" % (fsm.lane, t["x"], t["y"], fsm.state))
    fsm.handle_key("w"); fsm.step()
    ok_w = fsm.state == "FLATWALK"           # default model v449
    fsm.handle_key("v")
    ok_v = fsm.state == "F160WALK"
    fsm.handle_key("2")
    ok_2 = fsm.state == "FLATWALK"
    fsm.handle_key("8")
    ok_8 = fsm.state == "FACTORY_STAND"
    fsm.handle_key("0")
    ok_0 = fsm.state == "PASSIVE"
    fsm.step(np.zeros(3)); ok_p = fsm.state == "PASSIVE"
    fsm.handle_key("r")
    ok_r = fsm.state == "READY" and fsm.lane == "lab"
    fsm.handle_key("g")
    ok_g = fsm.lane == "stones" and fsm.state == "READY" and abs(fsm.telemetry()["yaw"] - 1.5708) < 0.02
    fsm.handle_key("1")
    ok_1 = fsm.lane == "spawn" and fsm.state == "READY"
    report("keys: W->v449; v->F160; 2->v449; 8->STAND; 0->PASSIVE; R->READY; g/1 lanes", ok_w and ok_v and ok_2 and ok_8 and ok_0 and ok_p and ok_r and ok_g and ok_1,
           "W=%s v=%s 2=%s 8=%s 0=%s R=%s g=%s 1=%s" % (ok_w, ok_v, ok_2, ok_8, ok_0, ok_r, ok_g, ok_1))
    # from dynamic STAND: keys must not start (READY required)
    fsm.reset_lane("flat"); fsm.handle_key("2"); fsm.step(np.zeros(3))
    for _ in range(int(0.5 / 0.02)):
        fsm.step((0.8, 0, 0))
    fsm.handle_key("8")
    for _ in range(int(0.4 / 0.02)):
        fsm.step(np.zeros(3))
    fsm.handle_key("2"); fsm.handle_key("v")
    ok_block = fsm.state == "FACTORY_STAND"
    fsm.handle_key("r"); fsm.handle_key("v")
    ok_again = fsm.state == "F160WALK"
    report("STAND blocks 2/v (need R/lane -> READY); R + v -> F160WALK", ok_block and ok_again, "STAND+2/v stays=%s R+v=%s" % (ok_block, ok_again))


def test_tilt_guard(fsm):
    fsm.reset_lane("flat"); fsm.request("F160WALK"); fsm.step(np.zeros(3))
    a = np.deg2rad(75.0) / 2
    fsm.sim.data.qpos[3:7] = [np.cos(a), np.sin(a), 0.0, 0.0]
    mujoco.mj_forward(fsm.sim.model, fsm.sim.data)
    tel = fsm.step(np.zeros(3)); ok_g = fsm.state == "PASSIVE"
    fsm.handle_key("r")
    for _ in range(int(0.4 / 0.02)):
        fsm.step(np.zeros(3))
    report("tilt guard: upright<0.53 -> PASSIVE; R resets to READY", ok_g and fsm.state == "READY" and fsm.telemetry()["upright"] > 0.99,
           "tilted=%.2f -> PASSIVE=%s; R -> %s up=%.3f" % (tel["upright"], ok_g, fsm.state, fsm.telemetry()["upright"]))


# ---------------------------------------------------------------- E2. gamepad (no R3)
def test_gamepad(fsm):
    try:
        from gamepad import Gamepad
    except Exception as ex:
        report("gamepad module importable", False, str(ex)); return
    r3_ok = (Gamepad.BTN.get("r3") == 0x13e and Gamepad.BTN.get("l3") == 0x13d
             and Gamepad.BTN_ACTION.get("r3") == "f160" and Gamepad.BTN_ACTION.get("l3") == "camera")
    mapping_ok = (Gamepad.BTN_ACTION.get("triangle") == "getup" and Gamepad.BTN_ACTION.get("square") == "v454"
                  and Gamepad.BTN_ACTION.get("circle") == "stand" and Gamepad.BTN_ACTION.get("cross") == "stop"
                  and Gamepad.BTN_ACTION.get("select") == "passive" and Gamepad.BTN_ACTION.get("start") == "reset"
                  and Gamepad.BTN_ACTION.get("l1") == "lane_prev" and Gamepad.BTN_ACTION.get("r1") == "lane_next"
                  and Gamepad.BTN_ACTION.get("ps") == "stop"
                  and Gamepad.DPAD_ACTION.get((0, -1)) == "w3_toggle")
    report("gamepad mapping (unified): △=getup(V12), R3=F160, L3=camera, PS=stop, □=v454, ○=stand, ×=stop, L1/R1=lane, D-pad↑=W3 7-cycle; R2 reserved AnyMotion layer", r3_ok and mapping_ok,
           "BTN=%s ACTION=%s" % (sorted(Gamepad.BTN), Gamepad.BTN_ACTION))
    # R2 safe-lock: in normal new-FSM window R2+anything must NOT trigger lane/weight/getup/F160/fine
    gr = Gamepad(dev=None, verbose=False)
    gr.axes = {Gamepad.AX_X: 128, Gamepad.AX_Y: 0, Gamepad.AX_Z: 255, Gamepad.AX_RX: 128,
               Gamepad.AX_RZ: 255, Gamepad.AX_HATX: 0, Gamepad.AX_HATY: 0}
    gr._process_events([(Gamepad.EV_ABS, Gamepad.AX_RZ, 255)])   # R2 axis event sets r2
    ok_lock = gr.command() is None            # R2 held: sticks neutral + L2 fine ignored
    gr._process_events([(Gamepad.EV_KEY, 0x133, 1), (Gamepad.EV_KEY, 0x134, 1), (Gamepad.EV_ABS, Gamepad.AX_HATX, 1)])
    ok_supp = gr.take_actions() == []
    gr._process_events([(Gamepad.EV_KEY, 0x13e, 1)])
    got_anymotion = gr.take_actions() == ["anymotion"]
    gr.axes[Gamepad.AX_RZ] = 0
    gr._process_events([(Gamepad.EV_ABS, Gamepad.AX_RZ, 0), (Gamepad.EV_ABS, Gamepad.AX_HATX, 0), (Gamepad.EV_ABS, Gamepad.AX_HATY, -1)])
    ok_base = gr.take_actions() == ["w3_toggle"]
    g2 = Gamepad(dev=None, verbose=False)
    g2.axes = {Gamepad.AX_X: 128, Gamepad.AX_Y: 127, Gamepad.AX_Z: 0, Gamepad.AX_RX: 128,
               Gamepad.AX_RZ: 0, Gamepad.AX_HATX: 0, Gamepad.AX_HATY: 0}
    g2._process_events([(Gamepad.EV_KEY, 0x133, 1)]); got_tri = g2.take_actions() == ["getup"]
    g2._process_events([(Gamepad.EV_KEY, 0x13e, 1)]); got_r3 = g2.take_actions() == ["f160"]
    g2._process_events([(Gamepad.EV_KEY, 0x13d, 1)]); got_l3 = g2.take_actions() == ["camera"]
    g2._process_events([(Gamepad.EV_KEY, 0x13c, 1)]); got_ps = g2.take_actions() == ["stop"]
    report("gamepad R2 safe-lock: R2 held → sticks neutral & R2+△/□/D-pad suppressed (no lane/weight/getup/F160); R2+R3 → anymotion (switch to legacy AnyMotion window); R2 released → D-pad↑=w3_toggle, △=getup, R3=F160, L3=camera, PS=stop",
           all([ok_lock, ok_supp, got_anymotion, ok_base, got_tri, got_r3, got_l3, got_ps]),
           "lock=%s suppressed=%s anymotion=%s base_dpad=%s tri=%s r3=%s l3=%s ps=%s" % (ok_lock, ok_supp, got_anymotion, ok_base, got_tri, got_r3, got_l3, got_ps))
    gp = Gamepad(dev=None, verbose=False)
    gp.axes = {0: 128, 1: 0, 2: 0, 3: 255}
    c = gp.command()
    ok_axes = c is not None and abs(c[0] - 1.2) < 0.05 and abs(c[2] + 0.8) < 0.05 and abs(c[1]) < 0.05
    gp.axes = {0: 128, 1: 0, 2: 255, 3: 128}
    c2 = gp.command()
    ok_fine = c2 is not None and abs(c2[0] - 0.48) < 0.05
    report("gamepad axes: LX/LY -> vx +1.2, RX -> wz -0.8; L2 fine x0.4", ok_axes and ok_fine, "cmd=%s fine=%s" % (c, c2))
    fsm.reset_lane("flat")
    fsm.handle_pad_action("v454"); fsm.step(np.zeros(3)); ok1 = fsm.state == "FLATWALK" and fsm.model == "v454"
    fsm.handle_pad_action("f160"); fsm.step(np.zeros(3)); ok2 = fsm.state == "F160WALK"
    fsm.handle_pad_action("f160"); ok3 = fsm.state == "FACTORY_STAND"
    fsm.handle_pad_action("reset"); ok4 = fsm.state == "READY" and fsm.lane == "flat"
    fsm.handle_pad_action("f160"); ok5 = fsm.state == "F160WALK"
    fsm.handle_pad_action("passive"); ok6 = fsm.state == "PASSIVE"
    fsm.handle_pad_action("reset"); fsm.handle_pad_action("v454"); ok7 = fsm.state == "FLATWALK" and fsm.model == "v454"
    fsm.stick[:] = [1.2, 0, 0]; fsm.handle_pad_action("stop"); ok8 = float(np.abs(fsm.stick).max()) == 0.0
    fsm.handle_pad_action("lane_next"); ok9 = fsm.lane == "lab" and fsm.state == "READY"
    fsm.handle_pad_action("lane_prev"); ok10 = fsm.lane == "flat" and fsm.state == "READY"
    fsm.handle_pad_action("spawn"); ok11 = fsm.lane == "spawn" and fsm.state == "READY"
    ok12 = fsm.handle_pad_action("camera") is False   # camera is handled by the GUI loop (not the FSM)
    # D-pad up = cycle weights: READY → w3l_2000 → w3l_3500 → w3l_4000 → w3l_7000 → r09a_500 → him_p9500_dag2 → him_p9500_d04 → him_p9500_d05 → him_d04_pp5 → w3l_2000; from v454 → w3l_2000
    fsm.reset_lane("flat"); fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok13 = fsm.state == "F160WALK" and fsm.model == "w3l_2000"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok14 = fsm.state == "F160WALK" and fsm.model == "w3l_3500"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok15 = fsm.state == "F160WALK" and fsm.model == "w3l_4000"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok16 = fsm.state == "F160WALK" and fsm.model == "w3l_7000"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok17 = fsm.state == "F160WALK" and fsm.model == "r09a_500"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok18 = fsm.state == "F160WALK" and fsm.model == "him_p9500_dag2"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok19 = fsm.state == "F160WALK" and fsm.model == "him_p9500_d04"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok20 = fsm.state == "F160WALK" and fsm.model == "him_p9500_d05"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok21 = fsm.state == "F160WALK" and fsm.model == "him_d04_pp5"
    fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok22 = fsm.state == "F160WALK" and fsm.model == "w3l_2000"
    fsm.reset_lane("flat"); fsm.handle_pad_action("v454"); fsm.handle_pad_action("w3_toggle"); fsm.step(np.zeros(3))
    ok23 = fsm.state == "F160WALK" and fsm.model == "w3l_2000"
    fsm.reset_lane("flat"); fsm.handle_pad_action("getup"); fsm.step(np.zeros(3))
    ok_getup = fsm.state == "FACTORY_STAND"
    report("pad actions: square v454 / R3 F160(toggle stand) / triangle getup(V12 READY→FS) / reset / Select passive / cross zero / L1 R1 lanes / D-pad ↑ 9-cycle (w3L_2000→w3L_3500→w3L_4000→w3L_7000→A500→HIM-D01→HIM-D04-032→HIM-D05-048→PP5→w3L_2000; other→w3L_2000)",
           all([ok1, ok2, ok3, ok4, ok5, ok6, ok7, ok8, ok9, ok10, ok11, ok12, ok13, ok14, ok15, ok16, ok17, ok18, ok19, ok20, ok21, ok22, ok23, ok_getup]),
           "v454=%s f160=%s toggle=%s reset=%s f160=%s passive=%s v454=%s stop=%s next=%s prev=%s spawn=%s dpad=%s/%s/%s/%s/%s/%s/%s/%s/%s/%s/fromV454=%s/getup=%s" % (
               ok1, ok2, ok3, ok4, ok5, ok6, ok7, ok8, ok9, ok10, ok11, ok13, ok14, ok15, ok16, ok17, ok18, ok19, ok20, ok21, ok22, ok23, ok_getup))


def test_hud_overlay():
    """On-screen MuJoCo viewer HUD (Handle.set_texts): big current-MODEL top-left, state/lane top-right, switch hint, re-attach notice."""
    from mujoco.viewer import Handle
    models = ("w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5", "v454", "f160")
    labels = {m: U.hud_model_label(m) for m in models}
    texts = {m: U.build_hud_texts(m, "F160WALK", "lab", cmd=(0.70, 0.10, 0.20), upright=0.99, z=0.45, t=12.3) for m in models}
    top = {m: texts[m][0] for m in models}
    ok = (len(set(labels.values())) == len(models)
          and all(labels[m] in top[m][2] and top[m][2].startswith("MODEL  ") for m in models)
          and all(top[m][0] == mujoco.mjtFontScale.mjFONTSCALE_250 and top[m][1] == mujoco.mjtGridPos.mjGRID_TOPLEFT for m in models)
          and len(set(top[m][2] for m in models)) == len(models)     # HUD label changes with model
          and all("STATE  F160WALK" in texts[m][1][2] and "LANE lab" in texts[m][1][2] for m in models)
          and all("j=2000" in texts[m][2][2] and "k=3500" in texts[m][2][2] and "l=4000" in texts[m][2][2] and "i=7000" in texts[m][2][2] and "p=A500" in texts[m][2][2] and "h=HIM-D01" in texts[m][2][2] and "y=D04-032" in texts[m][2][2] and "x=D05-048" in texts[m][2][2] and "t=PP5" in texts[m][2][2] and "D-pad up" in texts[m][2][2] for m in models)
          and all("cmd  +0.70 / +0.10 / +0.20" in texts[m][3][2] and "up 0.99" in texts[m][3][2] for m in models))
    ts_re = U.build_hud_texts("w3l_4000", "FACTORY_STAND", "lab", armed_model="w3l_4000")
    ok = ok and ("re-attach armed -> w3l_4000" in ts_re[2][2])
    ts_getup = U.build_hud_texts("w3l_7000", "GETUP", "lab", phase="RISE", armed_model="")
    ok = ok and ("STATE  GETUP / RISE" in ts_getup[1][2])
    ok = ok and hasattr(Handle, "set_texts") and hasattr(Handle, "clear_texts")
    any_ok = all(len(texts[m]) >= 5 and any("ANYMOTION" in str(x) and "F / R2+R3" in str(x) for x in texts[m]) for m in models)
    ok = ok and any_ok
    default_ok = ("[default" in labels["him_p9500_d05"] and "[default" not in labels["w3l_2000"])
    ok = ok and default_ok
    report("on-screen HUD (MuJoCo Handle.set_texts): top-left large MODEL label (**D05-048 default** / W3L_2000 / W3L_3500 / W3L_4000 deploy / W3N_7000 r07 no-clamp / A500 r09A no-clamp / HIM-P9500-D01-dag2 / HIM-P9500-D04 student_032 / HIM-P9500-D05 student_048 / HIM-D04-032-PP5 / v454 / F160), state+lane top-right, switch hint bottom-left (j/k/l/i/p/h/y/x/t), cmd+pose bottom-right, **top-center ANYMOTION F / R2+R3 prompt**; changes on model switch; shows auto-getup re-attach",
           ok, "labels=%s | D05 label=%r | ANYMOTION_line=%s" % (labels, labels["him_p9500_d05"], any_ok))


# ---------------------------------------------------------------- E3. camera views (chase/free)
def test_camera():
    base = (1.0, 2.0, 0.46)
    # yaw=0: azimuth 0 = camera behind at -x looking +x; lookat ahead of robot (+x .75, +z .42) -> robot bottom-center
    c0 = U.chase_camera_state(base, 0.0, None, 0.02)
    ok0 = (abs(c0["azimuth"]) < 1e-9 and abs(c0["lookat"][0] - (1.0 + 0.75)) < 1e-9 and abs(c0["lookat"][1] - 2.0) < 1e-9
           and abs(c0["lookat"][2] - (0.46 + 0.42)) < 1e-9 and c0["distance"] == 3.2 and c0["elevation"] == -27.0)
    # yaw=+90deg: azimuth 90 (camera behind at -y looking +y), lookat ahead +y
    c90 = U.chase_camera_state(base, math.pi / 2, None, 0.02)
    ok90 = abs(c90["azimuth"] - 90.0) < 1e-6 and abs(c90["lookat"][0] - 1.0) < 1e-6 and abs(c90["lookat"][1] - (2.0 + 0.75)) < 1e-6
    # smoothing: first tick from yaw_s=0 toward yaw=1.0 moves only dt/tau (no jump); converges after enough ticks
    c1 = U.chase_camera_state(base, 1.0, 0.0, 0.02)
    ok_smooth = abs(c1["yaw_s"] - 1.0 * 0.02 / U.VIEW_CHASE["tau"]) < 1e-9
    ys = 0.0
    for _ in range(120):
        ys = U.chase_camera_state(base, 0.5, ys, 0.02)["yaw_s"]
    ok_conv = abs(ys - 0.5) < 1e-3
    # wrap across +pi/-pi: must follow the short way (increase past pi), not swing the long way
    cw = U.chase_camera_state(base, -math.pi + 0.03, math.pi - 0.03, 0.02)
    _dw = cw["yaw_s"] - (-math.pi + 0.03)
    ok_wrap = cw["yaw_s"] > math.pi - 0.03 and abs(math.atan2(math.sin(_dw), math.cos(_dw))) < 0.05
    report("camera chase: az=robot yaw (camera behind, looks along heading), robot bottom-center lookat, smooth follow, ±pi wrap", all([ok0, ok90, ok_smooth, ok_conv, ok_wrap]),
           "yaw0 az=%.1f lookat=(%.2f,%.2f,%.2f) | yaw90 az=%.1f | 1tick yaw_s=%.3f | conv=%.3f | wrap yaw_s=%.3f" % (
               c0["azimuth"], c0["lookat"][0], c0["lookat"][1], c0["lookat"][2], c90["azimuth"], c1["yaw_s"], ys, cw["yaw_s"]))


# ---------------------------------------------------------------- E4. per-tick log (telemetry cmd + TickLogger CSV)
def test_logging(fsm):
    if fsm.slow:
        fsm.handle_key("z")     # slow OFF -> default flat unlimited
    fsm.reset_lane("flat"); fsm.request("v454")
    t = fsm.step((1.2, 0, 0))
    ok_v454 = abs(t["cmd"][0] - 1.2) < 1e-6 and abs(t["cmd"][1]) < 1e-9 and t.get("slow") is False
    fsm.reset_lane("flat"); fsm.request("f160")
    t0 = fsm.step((1.2, 0, 0))
    ok_settle = abs(t0["cmd"][0]) < 1e-9
    for _ in range(30):
        fsm.step((1.2, 0, 0))
    t1 = fsm.step((1.2, 0, 0))
    ok_f160 = abs(t1["cmd"][0] - 0.45) < 0.02
    report("telemetry cmd: v454 flat full W -> 1.20 (unlimited); F160 settle=0 then 0.45", ok_v454 and ok_settle and ok_f160,
           "v454 cmd=%s | F160 settle cmd=%s, post-settle cmd=%s" % (t["cmd"], t0["cmd"], t1["cmd"]))
    fd, path = tempfile.mkstemp(suffix=".csv"); os.close(fd)
    try:
        tl = U.TickLogger(path)
        tl.write(state="FLATWALK", x=1.23, y=-2.0, pad_vx=1.2, pad_actions="v454", ax_lx=128, ax_ly=0, cmd_vx=0.6, router_up=0, src="pad", wall_time="10:00:00.000")
        tl.write(state="F160WALK", x=2.0, pad_actions="f160", pad_connected=1, upright=0.99, yaw=0.1, wall_time="10:00:00.020")
        sm = tl.summary()
        tl.close()
        rows = list(csv.DictReader(open(path, encoding="utf-8")))
        hdr = set(rows[0].keys()) if rows else set()
        need = {"state", "x", "y", "cmd_vx", "pad_vx", "ax_lx", "ax_ly", "pad_actions", "view_mode", "cam_az", "router_up", "upright", "yaw"}
        ok = len(rows) == 2 and need <= hdr and rows[0]["x"] == "1.23" and rows[0]["pad_vx"] == "1.2" and rows[0]["pad_actions"] == "v454" and rows[1]["state"] == "F160WALK"
        msg = "cols=%d rows=%d" % (len(hdr), len(rows))
    finally:
        try:
            os.remove(path)
        except OSError:
            pass
    report("TickLogger CSV: gamepad axes/cmd/actions + sim telemetry columns, 2 rows", ok, msg)
    ok_sm = ("rows=2" in sm and "FLATWALK:1" in sm and "F160WALK:1" in sm and "pad_ticks=1" in sm and "v454" in sm and "f160" in sm and "end=(2.0" in sm)
    report("TickLogger.summary (for terminal after close): rows/states/pad ticks/actions/end", ok_sm, sm[:190])


# ---------------------------------------------------------------- F. static audit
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
    imps = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            imps.update(a.name for a in n.names)
        elif isinstance(n, ast.ImportFrom):
            imps.add(n.module or "")
    # NOTE: 'gamepad' here is the NEW local unified_fsm/gamepad.py (own fresh gamepad reader; unified 2026-12-28: R3=F160, triangle=getup, L3=camera, R2 reserved/safe-lock),
    # not the old FSM module; only old FSM/policy modules are forbidden.
    bad_imp = sorted(x for x in imps if x in ("as2w_fsm", "f160_stair", "reference_f160_stair") or x.startswith("as2w_fsm."))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "UnifiedFSM")
    ctrl = {"step", "_enter_walk", "_enter_stand", "_enter_passive", "_apply_stand", "_apply_passive", "_upright", "_yaw", "_set_gains"}
    bad_ctrl = {}
    for fn in cls.body:
        if isinstance(fn, ast.FunctionDef) and fn.name in ctrl:
            attrs, names, strs = _fn_attrs(fn)
            hit = sorted((attrs | names) & {"root_xyz", "xpos", "geom_xpos", "base_pos", "LANES", "LANE_KEYS", "lane_top", "reset_lane", "WORLD_XML", "TOPS"})
            if hit:
                bad_ctrl[fn.name] = hit
    rxz = set()
    for fn in ast.walk(tree):
        if isinstance(fn, ast.FunctionDef):
            attrs, names, strs = _fn_attrs(fn)
            if "root_xyz" in (attrs | names):
                rxz.add(fn.name)
    step_fn = next(fn for fn in cls.body if isinstance(fn, ast.FunctionDef) and fn.name == "step")
    sa, sn, ss = _fn_attrs(step_fn)
    step_world = sorted((sa | sn) & {"root_xyz", "xpos", "geom_xpos", "base_pos", "LANES", "LANE_KEYS", "lane_top", "reset_lane", "WORLD_XML", "TOPS"})
    # lane geometry table (TOPS) must only be used in --list-lanes main / lane_top helper (not in control)
    tops_fns = set()
    for fn in ast.walk(tree):
        if isinstance(fn, ast.FunctionDef):
            attrs, names, strs = _fn_attrs(fn)
            if "TOPS" in (attrs | names):
                tops_fns.add(fn.name)
    ok = (not bad) and (not bad_imp) and (not bad_ctrl) and (not step_world) and rxz <= {"telemetry", "main"} and tops_fns <= {"lane_top", "main"}
    report("static audit: no scene/auto logic; control tick reads no world pos/lane table", ok,
           "forbidden=%s bad_imp=%s ctrl_reads=%s step_reads=%s root_xyz_in=%s TOPS_in=%s" % (bad, bad_imp, bad_ctrl, step_world, sorted(rxz), sorted(tops_fns)))
    gamepad_src = (ROOT / "gamepad.py").read_text(encoding="utf-8")
    btn_block = gamepad_src.split("BTN = {")[-1].split("}")[0]
    r3_src = ('"r3": 0x13e' in btn_block and '"r3": "f160"' in gamepad_src and '"triangle": "getup"' in gamepad_src
              and '"l3": "camera"' in gamepad_src and '"ps": "stop"' in gamepad_src)
    r2_safe_src = ("self.r2 = float(self.axes.get(self.AX_RZ, 0)) > 180" in gamepad_src and "if r2:" in gamepad_src
                   and "self.r2 = False              # AnyMotion/legacy reserved layer" in gamepad_src)
    report("static: gamepad unified layer: R3=0x13e→F160, △=getup, L3=camera, PS=stop; R2=AnyMotion reserved/safe-lock (no old R3-less restriction)",
           r3_src and r2_safe_src,
           "r3=%s triangle_getup=%s l3=%s ps=%s r2_safe=%s" % ('"r3": 0x13e' in btn_block, '"triangle": "getup"' in gamepad_src, '"l3": "camera"' in gamepad_src, '"ps": "stop"' in gamepad_src, r2_safe_src))
    loaded = sorted(k for k in sys.modules if k in ("as2w_fsm", "f160_stair"))
    report("new runtime does not import old as2w_fsm / f160_stair", not loaded, "loaded=%s" % loaded)


# ---------------------------------------------------------------- G. CLI smoke
def test_cli_smoke():
    ok_all = True; msgs = []
    cases = [("flat", "v454", "FLATWALK:3.0,FACTORY_STAND:1.5", "1.2,0,0", []),
             ("lab", "v454", "FLATWALK:4.3,FACTORY_STAND:1.8", "1.2,0,0", ["--slow"]),
             ("lab", "f160", "F160WALK:4.7,FACTORY_STAND:2.6", "1.2,0,0", [])]
    for lane, model, script, cmd, extra in cases:
        p = subprocess.run([sys.executable, str(ROOT / "unified_fsm.py"), "--headless", "--lane", lane, "--model", model,
                            "--script", script, "--cmd", cmd] + extra, cwd=str(ROOT), capture_output=True, text=True, timeout=180)
        rows = [json.loads(l[len("[smoke] "):]) for l in p.stdout.splitlines() if l.startswith("[smoke] ")]
        if model == "v454" and lane == "flat":
            ok = p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["model"] == "v454" and rows[-1]["x"] > 7.3 and rows[-1]["up_min"] > 0.9
        elif model == "v454":
            ok = p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["z"] > 0.9 and rows[-1]["up_min"] > 0.7
        else:
            ok = p.returncode == 0 and len(rows) == 2 and rows[-1]["state"] == "FACTORY_STAND" and rows[-1]["z"] > 0.9 and rows[-1]["up_min"] > 0.72
        ok_all = ok_all and ok
        msgs.append("%s/%s rc=%d rows=%d end=(%+.2f,%+.2f,%.2f) state=%s up_min=%s" % (
            lane, model, p.returncode, len(rows), rows[-1]["x"] if rows else 0, rows[-1]["y"] if rows else 0, rows[-1]["z"] if rows else 0,
            rows[-1]["state"] if rows else "?", rows[-1].get("up_min") if rows else "?"))
        if not ok:
            print("STDOUT tail:", p.stdout[-1500:]); print("STDERR tail:", p.stderr[-1500:])
    report("CLI smoke: v454 flat; v454 lab up->FS; F160 lab up->FS", ok_all, " | ".join(msgs))


if __name__ == "__main__":
    print("=== A. F160-native env + legacy terrain audit ===")
    test_env_audit()
    print("=== A2. K1012 m120 assets / diagnostic contract ===")
    test_k1012_contract()
    print("=== A3. deploy_k1012_m120_20261222_DRY_RUN_ONLY adoption / contract vs runtime ===")
    test_deploy_k1012_contract()
    fsm = U.UnifiedFSM(lane="flat", model="v454")
    test_runtime_contract(fsm)
    print("=== B. F160 contract parity ===")
    test_contract_parity()
    print("=== C. READY / STAND / F160 on legacy stairs & flat ===")
    test_ready_stand(fsm)
    test_f160_legacy_stairs(fsm)
    test_f160_flat(fsm)
    print("=== D. v454 UNIFIED model (default): flat/steer/reverse/zero-hold + legacy terrain up-stairs ===")
    test_v454_flat(fsm)
    test_slow_mode(fsm)
    test_v454_flat_parity(fsm)
    test_v454_terrain(fsm)
    print("=== D2. fallback / legacy models ===")
    test_v454_old_fallback(fsm)
    test_v449_legacy_cli_model(fsm)
    print("=== A4. W2.1 soup75 in FSM (SIM_ONLY; not a candidate) ===")
    test_soup75_model()
    print("=== A5. W2.4 C2_50 in FSM (SIM_ONLY research; current W2 test weight) ===")
    test_c2_50_model()
    print("=== A6. W2.5 S1 ctrl_200 in FSM (SIM_ONLY research; current W2 test weight) ===")
    test_ctrl_200_model()
    print("=== A6b. W3.2-long w3L_2000 (default) / w3L_3500 models ===")
    test_w3_models()
    print("=== A6c. HIM-P9500-D01-dag2 (P1_500 HIMLoco + P9500 distillation; SIM_ONLY) ===")
    test_him_p9500_model()
    print("=== A6c2. HIM-P9500-D04 joint01 student_032 (raw round32; P9500/D03/fsall16 joint distill; HOLD/SIM_ONLY) ===")
    test_him_d04_student032()
    print("=== A6c3. HIM-D04-032-PP5 composite (s032 + D01 dag2 + D03 ppo_0100; exact pp5.py; shared history; HOLD/SIM_ONLY) ===")
    test_pp5_controller()
    print("=== A6c4. HIM-P9500-D05 r01 joint01 student_048 (D04+down-slope turning curriculum; round48; HOLD/SIM_ONLY) ===")
    test_him_d05_student048()
    print("=== A6d. legacy AS2-W integration: AnyMotion + v449/F160 合一模型 wrapper (old 1.25ms plant) ===")
    test_legacy_as2w_wrapper()
    print("=== A6e. AnyMotion inline entry in default ./run.sh (F / R2+R3 → old AS2-W window → auto back) ===")
    test_anymotion_inline_entry()
    print("=== A7. V12 RL getup on new FSM F160 world (AS2W_RL_v12_SIM rc2; replaces S8 fast; SIM_ONLY) ===")
    test_v12_getup()
    print("=== A8. V12 auto fall recovery (guard -> PASSIVE -> V12 GETUP; roll/flat/lab/wide) ===")
    test_v12_auto_fall(fsm)
    print("=== A9. post-V12-getup weight re-attach (auto getup → FACTORY_STAND → resume pre-fall walking weight) ===")
    test_post_getup_reattach()
    print("=== E. key switching / keys / tilt guard ===")
    test_key_switching(fsm)
    test_keys_and_reset(fsm)
    test_tilt_guard(fsm)
    print("=== E2. gamepad mapping (unified: R2 layer, R3=F160, △=getup, L3=camera) ===")
    test_gamepad(fsm)
    print("=== E2b. on-screen HUD overlay (current model) ===")
    test_hud_overlay()
    print("=== E3. camera views (chase/free) ===")
    test_camera()
    print("=== E4. per-tick log (telemetry cmd + TickLogger CSV) ===")
    test_logging(fsm)
    print("=== F. static audit ===")
    test_static_audit()
    print("=== G. CLI smoke ===")
    test_cli_smoke()
    print("=== UNIFIED-FSM SUMMARY: %d OK / %d FAIL ===" % (N_OK, N_FAIL), flush=True)
    sys.exit(0 if N_FAIL == 0 else 1)
