#!/usr/bin/env python3
"""AnyMotion 官方 AS2-W 技能运行器（104 个 clip，供 FSM 组合键调用 / 离线批量复验）。

背景与来源
----------
AnyMotion v0.1.0（commit 5c5a24dd）官方 Release 的 as2w 只有一份 `best.pt` 与一份
`web/policy.onnx`；104 个技能（pitch 35 / twist 18 / roll 18 / jump 27 / transition 6）
在 FSM 的 `--flat-policy` 体系之外：它们训练于 mjlab 的 AS2-W 模型（默认站姿
`[0, 0.9, -1.8, 0]`、位置 PD kp≈102.6/150、轮速度限 98.47 rad/s，与 `flat/as2w_scene.xml`
里我们自己的站姿/增益不同），因此**不能**塞进 `Sim`/`FLATWALK` 的观测合同里；
本运行器按官方 web 部署合同在**官方场景**（`assets/anymotion/scene.xml` +
`flat/meshes`，网格与官方逐字节一致）里原生运行：
  obs_hist [1,10,60] + goal [1,470]  ->  action [1,16]
  obs = (q - q0)[16] | dq[16] | base_ang_vel_b[3] | -R[2,:] (gravity)[3]
        | a_prev[16] | (R_ref^T R)[:, :2].reshape(6)              = 60
  goal 来自 reference/<clip>.bin（515 列/帧：goal 470 + ref_root_pos 3 + quat 4
        + v 3 + w 3 + q 16 + qd 16）
  action: 腿 = q0 + alpha*a（位置目标）；轮 = clip(alpha*a, +-98.47)（速度目标）；
          每个 20 ms 控制帧 = 4 个 5 ms 物理子步，每子步按 PMSM 包络裁剪控制目标
          （knee=0.70, tau_max 60/60/90/15）。
  该实现逐行对齐官方 `anyflip/mimic/scripts/export_web_reuse.py::_rollout_cpu`、
  `anyflip/mimic/scripts/eval.py::clip_metrics/pmsm_audit`；参数全部读自
  `assets/anymotion/policy_spec.json`（不再依赖 anymotion-src / torch / mjlab）。

用法（P3 上用 `/home/robot/venvs/supermimic/bin/python`，该 venv 有 mujoco 3.11 + ort 1.32）:
  python tools/anymotion_run.py --list
  python tools/anymotion_run.py --index 17            # 带窗口回放（实时，50 Hz）
  python tools/anymotion_run.py --index 17 --headless # 只跑并打印结果 JSON
  python tools/anymotion_run.py --all --headless --out /tmp/anymotion_all.csv --compare eval/anymotion/official_skills.csv
  python tools/anymotion_run.py --clip Q2Q_jump --headless

FSM 里：交互模式按 `y` 再输入编号（1-104）+ 回车即可（见 as2w_fsm.py 的组合键）。
SIM_ONLY：仅仿真回放，不下发 LowCmd、不碰真机；GPU/训练任务不涉及。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


# ---------------------------------------------------------------------------
# 数学 / 指标（对齐 anyflip/mimic/scripts/eval.py）
# ---------------------------------------------------------------------------
def quat_to_mat(q):
    w, x, y, z = np.moveaxis(np.asarray(q, np.float64), -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def _rotvec(R):
    th = np.arccos(np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1))
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0],
                  R[..., 1, 0] - R[..., 0, 1]], -1)
    s = np.sin(th)
    return v * np.where(s > 1e-6, th / (2 * np.maximum(s, 1e-12)), 0.5)[..., None]


def _cum_rot(R):
    return _rotvec(R[1:] @ np.swapaxes(R[:-1], -1, -2)).sum(0)


def _geo(Ra, Rb):
    return np.degrees(np.arccos(np.clip(
        (np.trace(np.swapaxes(Ra, -1, -2) @ Rb, axis1=-2, axis2=-1) - 1) / 2, -1, 1)))


MAX_DROT, MAX_ORI_END, MAX_DZ = 30.0, 30.0, 0.10


def clip_metrics(root_p, root_quat, q, ref_p, ref_R, ref_q, legs, clip_len,
                 never_failed=True, init_height=None):
    """与 eval.py::clip_metrics 相同：drot / ori_end / z_max / xy_end / strict。"""
    T, Rr = len(root_p), quat_to_mat(root_quat)
    cr, cf = _cum_rot(Rr), _cum_rot(ref_R)
    axis, ref_turn = cf / max(np.linalg.norm(cf), 1e-9), float(np.degrees(np.linalg.norm(cf)))
    drot = float(np.degrees(np.linalg.norm(cr - cf) if ref_turn < 30 else (cr @ axis - cf @ axis)))
    ori, dz = _geo(Rr, ref_R), np.abs(root_p[:, 2] - ref_p[:, 2])
    dxy = np.linalg.norm(root_p[-1, :2] - ref_p[-1, :2])
    dq, full = np.degrees(np.abs(q[:, legs] - ref_q[:, legs]).mean()), T >= clip_len - 1 and never_failed
    h0 = float(init_height) if init_height is not None else None
    max_dz = min(MAX_DZ, 0.25 * h0) if h0 is not None else MAX_DZ
    max_xy = max(0.35, 0.75 * h0) if h0 is not None else max(0.35, 0.75 * float(ref_p[0, 2]))
    ok = full and abs(drot) < MAX_DROT and ori[-1] < MAX_ORI_END and dz.max() < max_dz and dxy < max_xy
    return dict(ref_turn=ref_turn, drot=drot, ori_max=float(ori.max()), ori_end=float(ori[-1]),
                z_max=float(dz.max()), xy_end=float(dxy), q_mean=float(dq),
                max_dz_m=float(max_dz), max_xy_m=float(max_xy), full=bool(full), task_success=bool(ok))


def pmsm_audit(tau, qd, tau_max, w_max, knee=0.70):
    tau_a = np.asarray(tau, np.float64)
    qd_a = np.asarray(qd, np.float64)
    tmax = np.maximum(np.asarray(tau_max, np.float64), 1e-6)
    wmax = np.asarray(w_max, np.float64)
    if tau_a.size == 0:
        return dict(max_tau_ratio=0.0, max_pmsm_env=0.0, pct_env_over_1=0.0)
    u = tau_a / tmax
    fin = np.isfinite(wmax) & (wmax > 0.0)
    w = np.where(fin, qd_a / np.where(fin, wmax, 1.0), 0.0)
    env = np.abs((1.0 - knee) * u + w)
    return dict(max_tau_ratio=round(float(np.abs(u).max()), 4),
                max_pmsm_env=round(float(env.max()), 4),
                pct_env_over_1=round(float(100.0 * (env > 1.0).mean()), 3))


# ---------------------------------------------------------------------------
# 合同元数据（从 policy_spec.json / scene / reference 读取）
# ---------------------------------------------------------------------------
def load_meta(root: Path, spec_path: Path | None = None):
    spec_path = spec_path or (root / "assets" / "anymotion" / "policy_spec.json")
    spec = json.loads(Path(spec_path).read_text(encoding="utf-8"))
    j = spec["joints"]
    a = spec["action"]
    jn = list(j["names"])
    J = len(jn)
    q0 = np.asarray(a["default_q"], np.float64)
    alpha = np.asarray(a["action_scale"], np.float64)
    vel = np.zeros(J, bool)
    for w in j["velocity_joints"]:
        vel[jn.index(w)] = True
    vlim = np.full(J, np.inf)
    for w, lim in zip(j["velocity_joints"], a["velocity_limit"]):
        if lim is not None:
            vlim[jn.index(w)] = float(lim)
    # PMSM envelope speed scale = per-joint joint_velocity_limit (hip 25 / thigh 25 /
    # calf 16.67 / wheel 98.47); action.velocity_limit only lists the wheels and is
    # used for action clipping.
    jl = a.get("joint_velocity_limit")
    if jl:
        w_max = np.asarray(jl, np.float64)
    else:
        w_max = np.full(J, np.inf)
        for w, lim in zip(j["velocity_joints"], a["velocity_limit"]):
            if lim is not None:
                w_max[jn.index(w)] = float(lim)
    return dict(spec=spec, jn=jn, J=J, q0=q0, alpha=alpha, vel=vel, vlim=vlim, w_max=w_max,
                qadr=list(j["qpos_adr"]), dadr=list(j["dof_adr"]), aidx=list(j["actuator"]),
                rq=int(j["root_qpos_adr"]), rd=int(j["root_dof_adr"]),
                H=int(spec["history"]["length"]), G=int(spec["goal"]["dim"]),
                dec=int(spec["timing"]["decimation"]), dt=float(spec["timing"]["physics_dt"]),
                th_h=float(spec["termination"]["height_m"]), th_t=float(spec["termination"]["tilt"]),
                th_o=float(spec["termination"]["ori_rad"]), init_height=float(spec["init_height_m"]),
                knee=float(a.get("motor_knee", 0.70)), pmsm_clip=bool(a.get("pmsm_clip", True)),
                clips=spec["reference"]["clips"])


def clip_rows(bin_path: Path, spec: dict):
    """读 reference/<clip>.bin -> (goal, rp, rquat, rv, rw, rq, rqd)。"""
    cols = spec["reference"]["columns"]
    row_size = int(spec["reference"]["row_size"])
    raw = np.fromfile(str(bin_path), dtype="<f4").reshape(-1, row_size).astype(np.float64)
    out, o = {}, 0
    for c in cols:
        n, sz = c["name"], int(c["size"])
        out[n] = raw[:, o:o + sz].copy()
        o += sz
    qt = out["ref_root_quat_wxyz"]
    qt = qt / np.maximum(np.linalg.norm(qt, axis=1, keepdims=True), 1e-12)
    rR = quat_to_mat(qt)
    return dict(goal=out["goal"], rp=out["ref_root_pos"], rquat=qt, rR=rR,
                rv=out["ref_root_v_world"], rw=out["ref_root_w_world"],
                rq=out["ref_q"], rqd=out["ref_qd"])


def _pmsm_clip_ctrl(u_des, q, qd, kp, kd, vel, tau_max, w_max, knee):
    k_m = 1.0 - knee
    fin = np.isfinite(w_max) & (w_max > 0.0)
    w_r = np.where(fin, qd / np.where(fin, w_max, 1.0), 0.0)
    tau_lo = tau_max * np.clip((-1.0 - w_r) / k_m, -1.0, 1.0)
    tau_hi = tau_max * np.clip((1.0 - w_r) / k_m, -1.0, 1.0)
    u_lo = np.where(vel, qd + tau_lo / np.maximum(kd, 1e-6), q + (tau_lo + kd * qd) / np.maximum(kp, 1e-6))
    u_hi = np.where(vel, qd + tau_hi / np.maximum(kd, 1e-6), q + (tau_hi + kd * qd) / np.maximum(kp, 1e-6))
    return np.clip(u_des, u_lo, u_hi)


def _scene_model(mujoco, scene_path: Path, meta: dict):
    m = mujoco.MjModel.from_xml_path(str(scene_path))
    names = ["robot/" + n for n in meta["jn"]]
    jid = []
    for n in names:
        try:
            jid.append(m.joint(n).id)
        except Exception:
            jid.append(m.joint(n.replace("robot/", "")).id)
    qadr = [int(m.jnt_qposadr[j]) for j in jid]
    dadr = [int(m.jnt_dofadr[j]) for j in jid]
    act_of = {int(m.actuator_trnid[u, 0]): u for u in range(m.nu)}
    aidx = [act_of[j] for j in jid]
    qlo = np.array([m.jnt_range[j][0] for j in jid], np.float64)
    qhi = np.array([m.jnt_range[j][1] for j in jid], np.float64)
    free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    rq, rd = int(m.jnt_qposadr[free[0]]), int(m.jnt_dofadr[free[0]])
    # PD / torque limits from the official actuators (general affine, same numbers as spec)
    kp = np.array([float(m.actuator_gainprm[u, 0]) if m.actuator_biastype[u] == 1
                   and m.actuator_biasprm[u, 1] != 0 else 0.0 for u in aidx], np.float64)
    kd = np.array([float(-m.actuator_biasprm[u, 2]) for u in aidx], np.float64)
    tau_max = np.array([float(m.actuator_forcerange[u, 1]) for u in aidx], np.float64)
    meta = dict(meta)
    meta.update(qadr=qadr, dadr=dadr, aidx=aidx, rq=rq, rd=rd, qlo=qlo, qhi=qhi,
                kp=kp, kd=kd, tau_max=tau_max,
                legs=[i for i in range(meta["J"]) if not meta["vel"][i]])
    return m, meta


# ---------------------------------------------------------------------------
# 闭环 rollout（对齐 export_web_reuse.py::_rollout_cpu，去掉 torch/记录开销）
# ---------------------------------------------------------------------------
def _obs(cfg, d, a_prev, f, ref):
    rq, rd, qadr, dadr, vel, q0 = cfg["rq"], cfg["rd"], cfg["qadr"], cfg["dadr"], cfg["vel"], cfg["q0"]
    p_ = d.qpos[rq:rq + 3].copy()
    q_ = d.qpos[rq + 3:rq + 7].copy()
    R_ = quat_to_mat(d.qpos[rq + 3:rq + 7])
    qj = d.qpos[qadr].copy()
    qj[vel] = 0.0
    rel = R_.T @ ref["rR"][f]
    ob = np.concatenate((qj - q0, d.qvel[dadr].copy(), d.qvel[rd + 3:rd + 6].copy(),
                         -R_[2, :], a_prev, rel[:, :2].reshape(6)))
    return ob, (p_, q_, R_, qj)


def rollout(mujoco, m, d, act_fn, ref, cfg, *, viewer=None, real_time=False, hold_s=0.0):
    """跑一条 clip；返回 (metrics dict, traj)。viewer 非 None 时实时回放。"""
    rq, rd, qadr, dadr, aidx, J, H, vel, q0, alpha, vlim = (
        cfg[k] for k in ("rq", "rd", "qadr", "dadr", "aidx", "J", "H", "vel", "q0", "alpha", "vlim"))
    dec, th_h, th_t, th_o = cfg["dec"], cfg["th_h"], cfg["th_t"], cfg["th_o"]
    kp, kd, tau_max, w_max = cfg["kp"], cfg["kd"], cfg["tau_max"], cfg["w_max"]
    knee = cfg["knee"]
    rp_c, rquat_c, rR_c, rv_c, rw_c, rq_c, rqd_c = (ref[k] for k in ("rp", "rquat", "rR", "rv", "rw", "rq", "rqd"))
    goal_c = ref["goal"]
    L = len(rp_c)
    mujoco.mj_resetData(m, d)
    f = 0
    d.qpos[rq:rq + 3] = rp_c[0]
    d.qpos[rq + 3:rq + 7] = rquat_c[0]
    d.qvel[rd:rd + 3] = rv_c[0]
    d.qvel[rd + 3:rd + 6] = rR_c[0].T @ rw_c[0]
    q = np.clip(rq_c[0], cfg["qlo"], cfg["qhi"])
    q[vel] = 0.0
    d.qpos[qadr] = q
    d.qvel[dadr] = rqd_c[0]
    d.ctrl[:] = 0.0
    for i in range(J):
        if not vel[i]:
            d.ctrl[aidx[i]] = q[i]
    mujoco.mj_forward(m, d)
    a_prev, hist, fail = np.zeros(J), None, -1
    traj = {k: [] for k in ("p", "quat", "q", "f", "sub_qd", "sub_tau")}

    def record(state, fi):
        p_, q_, R_, qj = state
        for k_, v_ in (("p", p_), ("quat", q_), ("q", qj), ("f", fi)):
            traj[k_].append(v_)

    def step_view(w, t_next):
        if w is None:
            return
        w.cam.lookat[:] = [float(d.qpos[0]), float(d.qpos[1]), 0.35]
        w.sync()
        if real_time:
            dt = t_next - time.time()
            if dt > 0:
                time.sleep(dt)

    t_start = time.time()
    t_next = t_start
    closed = False
    while True:
        if viewer is not None and not viewer.is_running():
            closed = True
            break
        ob, state = _obs(cfg, d, a_prev, f, ref)
        hist = np.repeat(ob[None], H, 0) if hist is None else np.concatenate((hist[1:], ob[None]), 0)
        g = goal_c[f]
        act = act_fn(hist, g).astype(float)
        record(state, f)
        u_des = np.where(vel, np.clip(alpha * act, -vlim, vlim), q0 + alpha * act)
        for _s in range(dec):
            q_now, qd_now = d.qpos[qadr].copy(), d.qvel[dadr].copy()
            u_app = _pmsm_clip_ctrl(u_des, q_now, qd_now, kp, kd, vel, tau_max, w_max, knee) \
                if cfg["pmsm_clip"] else u_des
            d.ctrl[aidx] = u_app
            traj["sub_qd"].append(qd_now)
            mujoco.mj_step(m, d)
            traj["sub_tau"].append(d.actuator_force[aidx].copy())
        f1 = f + 1
        p1 = d.qpos[rq:rq + 3].copy()
        R1 = quat_to_mat(d.qpos[rq + 3:rq + 7])
        term = abs(rp_c[f1, 2] - p1[2]) > th_h or abs(rR_c[f1, 2, 2] - R1[2, 2]) > th_t
        if not term and th_o > 0:
            term = np.arccos(np.clip((np.trace(rR_c[f1].T @ R1) - 1) / 2, -1 + 1e-6, 1 - 1e-6)) > th_o
        a_prev, f = act, f1
        if term:
            fail = f
        # viewer: advance at 50 Hz wall-clock
        t_next += 1.0 / 50.0
        if t_next < time.time() - 0.25:
            t_next = time.time()
        if viewer is not None:
            step_view(viewer, t_next)
        if term or f >= L - 1:
            ob, state = _obs(cfg, d, a_prev, f, ref)
            record(state, f)
            break
    traj = {k: np.array(v) for k, v in traj.items()}
    met = clip_metrics(traj["p"][:-1], traj["quat"][:-1], traj["q"][:-1],
                       rp_c[traj["f"][:-1]], rR_c[traj["f"][:-1]], rq_c[traj["f"][:-1]],
                       cfg["legs"], L, fail < 0, init_height=cfg["init_height"])
    met["failed_at"] = int(fail)
    met["steps"] = int(len(traj["p"]) - 1)
    met["clip_frames"] = int(L)
    met["pmsm"] = pmsm_audit(traj["sub_tau"], traj["sub_qd"], tau_max, w_max, knee=knee)
    return met, traj, closed


# ---------------------------------------------------------------------------
# 加载（模型 / 策略 / 参考）
# ---------------------------------------------------------------------------
def load_all(root: Path, scene=None, onnx=None, spec=None, refs=None):
    try:
        import mujoco
        import onnxruntime as ort
    except Exception as e:  # pragma: no cover
        raise SystemExit(f"[anymotion] 需要 mujoco(>=3.11) 与 onnxruntime: {e}")
    meta = load_meta(root, spec)
    a = root / "assets" / "anymotion"
    scene_path = Path(scene) if scene else (a / "scene.xml")
    onnx_path = Path(onnx) if onnx else (a / "policy.onnx")
    refs_dir = Path(refs) if refs else (a / "reference")
    m, cfg = _scene_model(mujoco, scene_path, meta)
    d = mujoco.MjData(m)
    opt = ort.SessionOptions()
    opt.intra_op_num_threads = opt.inter_op_num_threads = 1
    sess = ort.InferenceSession(str(onnx_path), opt, providers=["CPUExecutionProvider"])

    def act_fn(hist, g):
        return sess.run(["action"], {"obs_hist": hist.astype(np.float32)[None],
                                     "goal": g.astype(np.float32)[None]})[0][0]
    return mujoco, m, d, cfg, meta, refs_dir, act_fn


def run_one(loaded, clip, index, *, viewer=False, real_time=True, hold_s=0.8, heads_up=True):
    mujoco, m, d, cfg, meta, refs_dir, act_fn = loaded
    bin_path = refs_dir / f"{clip}.bin"
    if not bin_path.is_file():
        raise SystemExit(f"[anymotion] 找不到参考: {bin_path}")
    ref = clip_rows(bin_path, meta["spec"])
    t0 = time.time()
    w = None
    if viewer:
        import mujoco.viewer as mview
        w = mview.launch_passive(m, d)
        try:
            w.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            w.cam.distance = 2.6
            w.cam.azimuth = 135.0
            w.cam.elevation = -15.0
            w.cam.lookat[:] = [0.0, 0.0, 0.35]
            for fl in ("mjVIS_ACTUATOR", "mjVIS_JOINT", "mjVIS_CONTACTFORCE",
                       "mjVIS_TENDON", "mjVIS_RANGEFINDER"):
                if hasattr(mujoco.mjtVisFlag, fl):
                    w.opt.flags[getattr(mujoco.mjtVisFlag, fl)] = 0
        except Exception:
            pass
    try:
        met, traj, closed = rollout(mujoco, m, d, act_fn, ref, cfg,
                                    viewer=w, real_time=real_time, hold_s=hold_s)
        if viewer and w is not None and not closed and hold_s > 0:
            time.sleep(hold_s)
    finally:
        if w is not None:
            try:
                w.close()
            except Exception:
                pass
    res = dict(index=index, clip=clip, family=meta["clips"].get(clip, {}).get("family", "?"),
               frames=met["clip_frames"], steps=met["steps"],
               tracked_to_end=bool(met["full"]), task_success=bool(met["task_success"]),
               failed_at=met["failed_at"], drot=round(met["drot"], 4),
               ori_end=round(met["ori_end"], 4), z_max=round(met["z_max"], 4),
               xy_end=round(met["xy_end"], 4), q_mean=round(met["q_mean"], 4),
               ref_turn=round(met["ref_turn"], 4),
               max_tau_ratio=met["pmsm"]["max_tau_ratio"],
               max_pmsm_env=met["pmsm"]["max_pmsm_env"],
               seconds=round(time.time() - t0, 2),
               closed_early=bool(closed), viewer=bool(viewer))
    return res


def main():
    ap = argparse.ArgumentParser(description="AnyMotion official AS2-W 104-clip runner")
    ap.add_argument("--list", action="store_true", help="列出 104 个 clip（编号从 1 开始）")
    ap.add_argument("--index", type=int, default=0, help="1-104 的编号")
    ap.add_argument("--clip", default="", help="clip 名称（如 Q2Q_jump）")
    ap.add_argument("--all", action="store_true", help="批量跑全部 104 个 clip（离线，用于复验）")
    ap.add_argument("--headless", action="store_true", help="不开窗口（离线/批量自动开启）")
    ap.add_argument("--hold", type=float, default=0.8, help="窗口模式结束后停留秒数")
    ap.add_argument("--out", default="", help="--all 时写 CSV 的路径")
    ap.add_argument("--compare", default="", help="--all 时与 official_skills.csv 对比")
    ap.add_argument("--root", default=str(ROOT), help="项目根目录（默认仓库根）")
    ap.add_argument("--scene", default="", help="scene.xml 路径")
    ap.add_argument("--onnx", default="", help="policy.onnx 路径")
    ap.add_argument("--spec", default="", help="policy_spec.json 路径")
    ap.add_argument("--refs", default="", help="reference/*.bin 目录")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    root = Path(a.root).resolve()
    loaded = load_all(root, a.scene or None, a.onnx or None, a.spec or None, a.refs or None)
    _, _, _, cfg, meta, refs_dir, act_fn = loaded
    clips = list(meta["clips"].keys())

    if a.list:
        for i, n in enumerate(clips, 1):
            print(f"{i:3d}  {meta['clips'][n]['family']:<10} {n:<34} frames={meta['clips'][n]['frames']}")
        return
    if a.all:
        rows = []
        for i, n in enumerate(clips, 1):
            r = run_one(loaded, n, i, viewer=False, real_time=False)
            rows.append(r)
            if not a.quiet:
                print(f"[{i:3d}/{len(clips)}] {n:<34} {r['family']:<10} full={int(r['tracked_to_end'])} strict={int(r['task_success'])} "
                      f"dz={r['z_max']:.3f} ori_end={r['ori_end']:.1f} drot={r['drot']:.1f} env={r['max_pmsm_env']:.2f} {r['seconds']:.1f}s", flush=True)
        nfull = sum(r["tracked_to_end"] for r in rows)
        nstrict = sum(r["task_success"] for r in rows)
        fams = {}
        for r in rows:
            f = fams.setdefault(r["family"], [0, 0])
            f[0] += int(r["tracked_to_end"]); f[1] += int(r["task_success"])
        print(f"[anymotion] total {len(rows)} | tracked_to_end={nfull}/{len(rows)} | strict={nstrict}/{len(rows)} "
              f"| by_family={ {k: (v[0], v[1]) for k, v in fams.items()} }")
        if a.compare:
            cmp_rows = {x["clip"]: x for x in csv.DictReader(open(a.compare, encoding="utf-8"))}
            bad = []
            for r in rows:
                c = cmp_rows.get(r["clip"])
                if c is None:
                    bad.append((r["clip"], "missing")); continue
                exp_full = (c.get("bestpt_full", "").lower() == "true")
                exp_ok = (c.get("bestpt_task_success", "").lower() == "true")
                if exp_full != r["tracked_to_end"] or exp_ok != r["task_success"]:
                    bad.append((r["clip"], f"exp full={exp_full} strict={exp_ok}; got full={r['tracked_to_end']} strict={r['task_success']}"))
            print(f"[compare] vs {a.compare}: {len(rows) - len(bad)}/{len(rows)} pass/fail agree" + (f"; MISMATCH {bad[:8]}" if bad else ""))
        if a.out:
            out = Path(a.out)
            out.parent.mkdir(parents=True, exist_ok=True)
            with open(out, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
            print(f"[anymotion] wrote {out}")
        return
    if a.clip:
        idx = clips.index(a.clip) + 1 if a.clip in clips else (a.index or 0)
    elif a.index:
        idx = a.index
    else:
        ap.error("需要 --list / --index / --clip / --all 之一")
        return
    if not (1 <= idx <= len(clips)):
        ap.error(f"编号超出范围 1..{len(clips)}")
        return
    clip = clips[idx - 1]
    viewer = not a.headless and bool(os.environ.get("DISPLAY"))
    if not viewer and not a.headless:
        print("[anymotion] 无 DISPLAY，自动改为 --headless", flush=True)
    res = run_one(loaded, clip, idx, viewer=viewer, real_time=True)
    print("[anymotion] " + json.dumps(res, ensure_ascii=False), flush=True)
    if viewer:
        if not a.quiet:
            print(f"[anymotion] {clip}: tracked_to_end={res['tracked_to_end']} strict={res['task_success']} "
                  f"(窗口已关闭)", flush=True)
        # MuJoCo 3.11 passive-viewer teardown can segfault on this box after the
        # window is closed; everything is already printed/flushed, so exit cleanly.
        sys.stdout.flush()
        os._exit(0)


if __name__ == "__main__":
    main()
