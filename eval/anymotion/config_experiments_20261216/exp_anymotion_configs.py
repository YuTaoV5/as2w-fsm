"""Experiment: which config should AnyMotion run under?

Runs the official AnyMotion robot inside the combined world model (flat/as2w_scene_any.xml)
with our robot standing in the same world, under 4 environment-config variants:

  A: official AnyMotion config   (dt=5 ms, implicitfast, iters 10/ls 20; mu=1.0; solref (0.02,1))
  B: official options + FSM contact config (mu=0.62; solref (0.007,1))
  C: FSM options (dt=1.25 ms, Euler, iters 100/ls 50) + official contacts
  D: FSM options + FSM contacts  (i.e. run AnyMotion with the FSM's own env config)

Robot model always = official `robot/*` subtree + official PD / PMSM clip (per substep).
Reports full/strict counts over all 104 clips and metric diffs vs the standalone official scene.
"""
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

FSM_ROOT = Path("/home/robot/as2w_fsm")
sys.path.insert(0, str(FSM_ROOT / "tools"))
import anymotion_core as C  # noqa: E402

PAD = (6.0, -8.0)
STAND = np.array([-0.15, 0.60, -1.20] * 4 + [0.0] * 4)
EFFORT = np.array([60.0, 60.0, 90.0] * 4 + [15.0] * 4)
SPEED = np.array([25.0, 25.0, 16.67] * 4 + [98.47] * 4)
OUR_KP = np.array([200.0] * 12 + [0.0] * 4)
OUR_KD = np.array([4.0] * 12 + [4.0] * 4)

VARIANTS = {
    "A_official_all": dict(opt="official", contacts="official"),
    "B_official_opt_fsm_contacts": dict(opt="official", contacts="fsm"),
    "C_fsm_opt_official_contacts": dict(opt="fsm", contacts="official"),
    "D_fsm_all": dict(opt="fsm", contacts="fsm"),
}


def our_torque(q, dq, tgt):
    tau = OUR_KP * (tgt - q) - OUR_KD * dq
    tau[12:] = OUR_KD[12:] * (tgt[12:] - dq[12:])
    over = (np.abs(dq) > SPEED) & (tau * dq > 0.0)
    tau[over] = 0.0
    return np.clip(tau, -EFFORT, EFFORT)


def build(mujoco):
    m = mujoco.MjModel.from_xml_path(str(FSM_ROOT / "flat" / "as2w_scene_any.xml"))
    d = mujoco.MjData(m)
    meta = C.load_meta(FSM_ROOT)
    jn = ["robot/" + n for n in meta["jn"]]
    jid = [m.joint(n).id for n in jn]
    qadr = np.array([int(m.jnt_qposadr[j]) for j in jid])
    dadr = np.array([int(m.jnt_dofadr[j]) for j in jid])
    aidx = np.array([int(m.actuator("robot/" + n).id) for n in meta["jn"]])
    qlo = np.array([m.jnt_range[j][0] for j in jid])
    qhi = np.array([m.jnt_range[j][1] for j in jid])
    rj = m.joint("robot/root")
    rq, rd = int(rj.qposadr[0]), int(rj.dofadr[0])
    kp = np.array([float(m.actuator_gainprm[u, 0]) if m.actuator_biastype[u] == 1
                   and m.actuator_biasprm[u, 1] != 0 else 0.0 for u in aidx])
    kd = np.array([float(-m.actuator_biasprm[u, 2]) for u in aidx])
    tau_max = np.array([float(m.actuator_forcerange[u, 1]) for u in aidx])
    legs = [i for i in range(meta["J"]) if not meta["vel"][i]]
    canon = [f"{leg}_{j}" for leg in ("FL", "FR", "RL", "RR") for j in ("hip", "thigh", "calf")] + \
            ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]
    ours = dict(qadr=np.array([m.joint(n).qposadr[0] for n in canon]),
                vadr=np.array([m.joint(n).dofadr[0] for n in canon]),
                act=np.array([m.actuator(n).id for n in canon]))
    official = set()
    for bi in range(m.nbody):
        bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, bi) or ""
        if bn.startswith("robot/"):
            official.add(bi)
    official_geoms = np.array([gi for gi in range(m.ngeom) if int(m.geom_bodyid[gi]) in official])
    orig_cont = m.geom_contype.copy(), m.geom_conaffinity.copy()
    # our-robot + terrain geoms whose solref the FSM Sim stiffens to (0.007, 1.0)
    stiff = [gi for gi in range(m.ngeom) if int(m.geom_bodyid[gi]) not in official
             and abs(m.geom_solref[gi, 0] - 0.02) < 1e-9 and abs(m.geom_solref[gi, 1] - 1.0) < 1e-9]
    stiff = np.array(stiff, int)
    ground = int(m.geom("ground").id)
    return dict(m=m, d=d, meta=meta, qadr=qadr, dadr=dadr, aidx=aidx, qlo=qlo, qhi=qhi, rq=rq, rd=rd,
                kp=kp, kd=kd, tau_max=tau_max, legs=legs, ours=ours, official_geoms=official_geoms,
                orig_cont=orig_cont, stiff=stiff, ground=ground, mu0=m.geom_friction[ground, 0].copy(),
                sr0=m.geom_solref[stiff].copy())


def set_env(mujoco, cfg, opt, contacts):
    m = cfg["m"]
    if opt == "official":
        m.opt.timestep = 0.005
        m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        m.opt.iterations = 10
        m.opt.ls_iterations = 20
        m.opt.tolerance = 1e-8
        cfg["sub"] = 4
    else:
        m.opt.timestep = 0.00125
        m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_EULER)
        m.opt.iterations = 100
        m.opt.ls_iterations = 50
        m.opt.tolerance = 1e-8
        cfg["sub"] = 16
    if contacts == "official":
        m.geom_friction[cfg["ground"], 0] = 1.0
        m.geom_solref[cfg["stiff"]] = cfg["sr0"]          # (0.02, 1.0)
    else:
        m.geom_friction[cfg["ground"], 0] = 0.62
        m.geom_solref[cfg["stiff"]] = (0.007, 1.0)


def run_clip(mujoco, cfg, ref, clip):
    m, d, meta = cfg["m"], cfg["d"], cfg["meta"]
    m.geom_contype[cfg["official_geoms"]] = cfg["orig_cont"][0][cfg["official_geoms"]]
    m.geom_conaffinity[cfg["official_geoms"]] = cfg["orig_cont"][1][cfg["official_geoms"]]
    px, py = PAD
    L = len(ref["rp"])
    mujoco.mj_resetData(m, d)
    d.qpos[0:3] = [0.0, 0.0, 0.45]
    d.qpos[3:7] = [1.0, 0, 0, 0]
    d.qpos[cfg["ours"]["qadr"]] = STAND
    d.qpos[cfg["rq"]:cfg["rq"] + 3] = np.array([px, py, ref["rp"][0][2]])
    d.qpos[cfg["rq"] + 3:cfg["rq"] + 7] = ref["rquat"][0]
    d.qvel[cfg["rd"]:cfg["rd"] + 3] = ref["rv"][0]
    d.qvel[cfg["rd"] + 3:cfg["rd"] + 6] = ref["rR"][0].T @ ref["rw"][0]
    q = np.clip(ref["rq"][0], cfg["qlo"], cfg["qhi"])
    q[meta["vel"]] = 0.0
    d.qpos[cfg["qadr"]] = q
    d.qvel[cfg["dadr"]] = ref["rqd"][0]
    d.ctrl[:] = 0.0
    for i in range(meta["J"]):
        if not meta["vel"][i]:
            d.ctrl[cfg["aidx"][i]] = q[i]
    mujoco.mj_forward(m, d)
    d.qacc_warmstart[:] = 0.0
    sess = cfg["sess"]
    f, a_prev, fail, hist = 0, np.zeros(meta["J"]), -1, None
    tr = {k: [] for k in ("p", "quat", "q", "f")}
    sqd, stau = [], []
    up_min = 1.0

    def obs(fi):
        R_ = C.quat_to_mat(d.qpos[cfg["rq"] + 3:cfg["rq"] + 7])
        qj = d.qpos[cfg["qadr"]].copy()
        qj[meta["vel"]] = 0.0
        rel = R_.T @ ref["rR"][fi]
        return np.concatenate((qj - meta["q0"], d.qvel[cfg["dadr"]].copy(),
                               d.qvel[cfg["rd"] + 3:cfg["rd"] + 6].copy(), -R_[2, :], a_prev,
                               rel[:, :2].reshape(6)))

    while True:
        ob = obs(f)
        hist = np.repeat(ob[None], meta["H"], 0) if hist is None else np.concatenate((hist[1:], ob[None]), 0)
        act = sess.run(["action"], {"obs_hist": hist.astype(np.float32)[None],
                                     "goal": ref["goal"][f].astype(np.float32)[None]})[0][0].astype(float)
        for k_, v_ in (("p", d.qpos[cfg["rq"]:cfg["rq"] + 3].copy()),
                       ("quat", d.qpos[cfg["rq"] + 3:cfg["rq"] + 7].copy()),
                       ("q", d.qpos[cfg["qadr"]].copy()), ("f", f)):
            tr[k_].append(v_)
        u_des = np.where(meta["vel"], np.clip(meta["alpha"] * act, -meta["vlim"], meta["vlim"]),
                         meta["q0"] + meta["alpha"] * act)
        for _ in range(cfg["sub"]):
            qo = d.qpos[cfg["ours"]["qadr"]].copy()
            d.ctrl[cfg["ours"]["act"]] = our_torque(qo, d.qvel[cfg["ours"]["vadr"]].copy(), STAND)
            q_now, qd_now = d.qpos[cfg["qadr"]].copy(), d.qvel[cfg["dadr"]].copy()
            d.ctrl[cfg["aidx"]] = C._pmsm_clip_ctrl(u_des, q_now, qd_now, cfg["kp"], cfg["kd"],
                                                    meta["vel"], cfg["tau_max"], meta["w_max"], meta["knee"])
            sqd.append(qd_now)
            mujoco.mj_step(m, d)
            stau.append(d.actuator_force[cfg["aidx"]].copy())
            up_min = min(up_min, float(C.quat_to_mat(d.qpos[3:7])[2, 2]))
        f1 = f + 1
        p1 = d.qpos[cfg["rq"]:cfg["rq"] + 3].copy()
        R1 = C.quat_to_mat(d.qpos[cfg["rq"] + 3:cfg["rq"] + 7])
        term = abs(ref["rp"][f1, 2] - p1[2]) > meta["th_h"] or abs(ref["rR"][f1, 2, 2] - R1[2, 2]) > meta["th_t"]
        if not term and meta["th_o"] > 0:
            term = np.arccos(np.clip((np.trace(ref["rR"][f1].T @ R1) - 1) / 2, -1 + 1e-6, 1 - 1e-6)) > meta["th_o"]
        a_prev, f = act, f1
        if term:
            fail = f
        if term or f >= L - 1:
            for k_, v_ in (("p", d.qpos[cfg["rq"]:cfg["rq"] + 3].copy()),
                           ("quat", d.qpos[cfg["rq"] + 3:cfg["rq"] + 7].copy()),
                           ("q", d.qpos[cfg["qadr"]].copy()), ("f", f)):
                tr[k_].append(v_)
            break
    tr = {k: np.array(v) for k, v in tr.items()}
    p_rel = tr["p"] - np.array([px, py, 0.0])
    met = C.clip_metrics(p_rel[:-1], tr["quat"][:-1], tr["q"][:-1],
                         ref["rp"][tr["f"][:-1]], ref["rR"][tr["f"][:-1]], ref["rq"][tr["f"][:-1]],
                         cfg["legs"], L, fail < 0, init_height=meta["init_height"])
    met["failed_at"] = int(fail)
    met["steps"] = int(len(tr["p"]) - 1)
    met["pmsm"] = C.pmsm_audit(stau, sqd, cfg["tau_max"], meta["w_max"], knee=meta["knee"])
    met["our_upright_min"] = up_min
    return met


def main():
    import mujoco
    import onnxruntime as ort
    cfg = build(mujoco)
    opt = ort.SessionOptions(); opt.intra_op_num_threads = opt.inter_op_num_threads = 1
    cfg["sess"] = ort.InferenceSession(str(FSM_ROOT / "assets" / "anymotion" / "policy.onnx"), opt,
                                       providers=["CPUExecutionProvider"])
    meta = cfg["meta"]
    clips = list(meta["clips"].keys())
    refs = {n: C.clip_rows(FSM_ROOT / "assets" / "anymotion" / "reference" / f"{n}.bin", meta["spec"]) for n in clips}
    base = {r["clip"]: r for r in csv.DictReader(open("/tmp/any323.csv", encoding="utf-8"))}
    outdir = Path("/tmp/exp_anymotion_cfg"); outdir.mkdir(exist_ok=True)
    summary = {}
    for vname, v in VARIANTS.items():
        set_env(mujoco, cfg, v["opt"], v["contacts"])
        rows = []
        t0 = time.time()
        for n in clips:
            met = run_clip(mujoco, cfg, refs[n], n)
            b = base[n]
            rows.append(dict(clip=n, family=meta["clips"][n]["family"], full=bool(met["full"]),
                             strict=bool(met["task_success"]), failed_at=met["failed_at"],
                             drot=round(met["drot"], 4), ori_end=round(met["ori_end"], 4),
                             z_max=round(met["z_max"], 4), xy_end=round(met["xy_end"], 4),
                             env=met["pmsm"]["max_pmsm_env"], our_up=round(met["our_upright_min"], 4),
                             ref_strict=b["task_success"] == "True",
                             d_drot=round(met["drot"] - float(b["drot"]), 4),
                             d_ori=round(met["ori_end"] - float(b["ori_end"]), 4),
                             d_z=round(met["z_max"] - float(b["z_max"]), 4),
                             d_xy=round(met["xy_end"] - float(b["xy_end"]), 4)))
        sec = round(time.time() - t0, 1)
        with open(outdir / f"{vname}.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        full = sum(1 for r in rows if r["full"])
        strict = sum(1 for r in rows if r["strict"])
        agree = sum(1 for r in rows if r["strict"] == r["ref_strict"])
        fails = [r["clip"] for r in rows if not r["strict"]]
        summary[vname] = dict(full=full, strict=strict, agree=agree, fails=fails[:12], nfail=len(fails),
                              max_abs=dict(drot=max(abs(r["d_drot"]) for r in rows),
                                           ori=max(abs(r["d_ori"]) for r in rows),
                                           z=max(abs(r["d_z"]) for r in rows),
                                           xy=max(abs(r["d_xy"]) for r in rows)),
                              our_up_min=min(r["our_up"] for r in rows), sec=sec)
        print(f"[{vname}] full={full}/104 strict={strict}/104 agree_vs_official={agree}/104 "
              f"nfail={len(fails)} fails={fails[:8]} maxdiff={summary[vname]['max_abs']} "
              f"our_up_min={summary[vname]['our_up_min']} ({sec}s)", flush=True)
    (outdir / "summary.json").write_text(json.dumps(summary, indent=1))
    print("done ->", outdir)


if __name__ == "__main__":
    main()
