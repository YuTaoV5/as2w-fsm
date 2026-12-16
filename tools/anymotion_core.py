"""Shared AnyMotion (official as2w) contracts + in-world player.

Used by:
  * tools/anymotion_run.py  — standalone runner (official scene; viewer / --all / --compare)
  * as2w_fsm.py             — in-FSM player: official robot inside OUR world map
                              (flat/as2w_scene_any.xml), same viewer, queue/loop/repeat.

Contract (AnyMotion v0.1.0, official `web/policy.onnx` + `reference/*.bin`):
  obs_hist [1,10,60] + goal [1,470] -> action [1,16]
  obs = (q-q0)[16] | dq[16] | base_ang_vel_b[3] | -R[2,:] (gravity)[3]
        | a_prev[16] | (R_ref^T R)[:, :2].reshape(6)
  action: legs = q0 + alpha*a (position targets); wheels = clip(alpha*a, ±98.47) (velocity);
          20 ms control frame = 4 x 5 ms physics substeps, PMSM torque/speed envelope clipped
          every substep; reset = reference frame 0; terminate on height/tilt/orientation;
          strict success = tracked_to_end and |drot|<30° and ori_end<30° and z_max<0.0874 m
          and xy_end<0.35 m (init_height 0.3495).
Aligned with official `anyflip/mimic/scripts/export_web_reuse.py::_rollout_cpu` and
`eval.py::clip_metrics/pmsm_audit`; parameters come from `policy_spec.json` only.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


# ---------------------------------------------------------------------------
# maths / metrics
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
# contract metadata / reference
# ---------------------------------------------------------------------------
def load_meta(root, spec_path=None):
    root = Path(root)
    spec_path = Path(spec_path) if spec_path else (root / "assets" / "anymotion" / "policy_spec.json")
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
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
    # calf 16.67 / wheel 98.47); action.velocity_limit only lists the wheels.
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


def clip_rows(bin_path, spec):
    """Read reference/<clip>.bin -> goal, rp, rquat, rR, rv, rw, rq, rqd."""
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


# ---------------------------------------------------------------------------
# Official robot (names `robot/*`) player inside an arbitrary model/data pair
# ---------------------------------------------------------------------------
class OfficialAnyMotion:
    """Drives the official mjlab AS2-W robot (bodies/joints `robot/*`) in `model`/`data`.

    The host model may also contain our Y23 robot + the world map (flat/as2w_scene_any.xml).
    The caller controls option switching (enter_mode/leave_mode), contacts of the official
    robot (Sim.set_official_robot) and the stepping loop (begin_frame / pre_step / mj_step /
    post_step / end_frame).
    """
    ROBOT = "robot/"

    def __init__(self, mujoco, model, data, root, policy_path=None, refs_dir=None, spec_path=None):
        self.mj = mujoco
        self.m = model
        self.d = data
        self.root = Path(root)
        self.meta = load_meta(self.root, spec_path)
        spec = self.meta["spec"]
        jn = [self.ROBOT + n for n in self.meta["jn"]]
        self.jn = jn
        self.jid = [model.joint(n).id for n in jn]
        self.qadr = np.array([int(model.jnt_qposadr[j]) for j in self.jid], int)
        self.dadr = np.array([int(model.jnt_dofadr[j]) for j in self.jid], int)
        self.aidx = np.array([int(model.actuator(n).id) for n in jn], int)
        self.qlo = np.array([model.jnt_range[j][0] for j in self.jid], float)
        self.qhi = np.array([model.jnt_range[j][1] for j in self.jid], float)
        rj = model.joint(self.ROBOT + "root")
        self.rq, self.rd = int(rj.qposadr[0]), int(rj.dofadr[0])
        self.kp = np.array([float(model.actuator_gainprm[u, 0]) if model.actuator_biastype[u] == 1
                            and model.actuator_biasprm[u, 1] != 0 else 0.0 for u in self.aidx], float)
        self.kd = np.array([float(-model.actuator_biasprm[u, 2]) for u in self.aidx], float)
        self.tau_max = np.array([float(model.actuator_forcerange[u, 1]) for u in self.aidx], float)
        self.legs = [i for i in range(self.meta["J"]) if not self.meta["vel"][i]]
        self.policy_path = Path(policy_path) if policy_path else (self.root / "assets" / "anymotion" / "policy.onnx")
        self.refs_dir = Path(refs_dir) if refs_dir else (self.root / "assets" / "anymotion" / "reference")
        self.clips = list(self.meta["clips"].keys())
        self._sess = None
        self._refs = {}
        self.park_xy = (40.0, 0.0)
        self.opt_save = None
        self.ground = None
        self.mu_save = None
        self.reset_state()

    # ---- clip / policy / options
    def clip_name(self, idx):
        idx = int(idx)
        if not (1 <= idx <= len(self.clips)):
            return None
        return self.clips[idx - 1]

    def clip_info(self, idx):
        n = self.clip_name(idx)
        if n is None:
            return None
        c = self.meta["clips"][n]
        return dict(index=int(idx), clip=n, family=c.get("family", "?"), frames=int(c["frames"]))

    def _reference(self, idx):
        n = self.clip_name(idx)
        if n not in self._refs:
            self._refs[n] = clip_rows(self.refs_dir / f"{n}.bin", self.meta["spec"])
        return self._refs[n]

    def _session(self):
        if self._sess is None:
            import onnxruntime as ort
            opt = ort.SessionOptions()
            opt.intra_op_num_threads = opt.inter_op_num_threads = 1
            opt.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
            self._sess = ort.InferenceSession(str(self.policy_path), opt,
                                              providers=["CPUExecutionProvider"])
        return self._sess

    def _act(self, hist, goal):
        sess = self._session()
        return sess.run(["action"], {"obs_hist": hist.astype(np.float32)[None],
                                     "goal": goal.astype(np.float32)[None]})[0][0]

    def enter_mode(self, ground_id):
        """Switch model options + ground friction to the official AnyMotion contract."""
        m = self.m
        self.opt_save = (m.opt.timestep, m.opt.integrator, m.opt.iterations, m.opt.ls_iterations,
                         m.opt.tolerance)
        self.ground = int(ground_id)
        self.mu_save = m.geom_friction[self.ground].copy()
        m.opt.timestep = 0.005
        m.opt.integrator = int(self.mj.mjtIntegrator.mjINT_IMPLICITFAST)
        m.opt.iterations = 10
        m.opt.ls_iterations = 20
        m.opt.tolerance = 1e-8
        m.geom_friction[self.ground, 0] = 1.0

    def leave_mode(self):
        m = self.m
        if self.opt_save is not None:
            (m.opt.timestep, m.opt.integrator, m.opt.iterations, m.opt.ls_iterations,
             m.opt.tolerance) = self.opt_save
            self.opt_save = None
        if self.ground is not None and self.mu_save is not None:
            m.geom_friction[self.ground] = self.mu_save
            self.ground = None

    def park(self):
        """Teleport the official robot far away (parked; contacts are turned off by the caller)."""
        d = self.d
        px, py = self.park_xy
        d.qpos[self.rq:self.rq + 3] = [px, py, 0.5]
        d.qpos[self.rq + 3:self.rq + 7] = [1.0, 0.0, 0.0, 0.0]
        d.qvel[self.rd:self.rd + 6] = 0.0
        d.qpos[self.qadr] = self.meta["q0"]
        d.qvel[self.dadr] = 0.0
        d.ctrl[self.aidx] = 0.0
        self.mj.mj_forward(self.m, d)

    def reset_state(self):
        self.cur = None
        self.f = 0
        self.done = False
        self.fail = -1
        self.hist = None
        self.a_prev = np.zeros(self.meta["J"])
        self.act = None
        self.u_des = None
        self.sub_qd = []
        self.sub_tau = []
        self.traj = {k: [] for k in ("p", "quat", "q", "f")}
        self.metrics = None
        self.pad = (0.0, 0.0)
        self.L = 0

    def place(self, idx, pad):
        """Reset the official robot to reference frame 0 over the world pad (px, py)."""
        name = self.clip_name(idx)
        if name is None:
            raise ValueError(f"AnyMotion clip index out of range: {idx}")
        ref = self._reference(idx)
        self.reset_state()
        self.cur = int(idx)
        self.pad = (float(pad[0]), float(pad[1]))
        self.L = len(ref["rp"])
        self.ref = ref
        d, mj = self.d, self.mj
        d.qpos[self.rq:self.rq + 3] = [self.pad[0] + ref["rp"][0][0], self.pad[1] + ref["rp"][0][1],
                                       ref["rp"][0][2]]
        d.qpos[self.rq + 3:self.rq + 7] = ref["rquat"][0]
        d.qvel[self.rd:self.rd + 3] = ref["rv"][0]
        d.qvel[self.rd + 3:self.rd + 6] = ref["rR"][0].T @ ref["rw"][0]
        q = np.clip(ref["rq"][0], self.qlo, self.qhi)
        q[self.meta["vel"]] = 0.0
        d.qpos[self.qadr] = q
        d.qvel[self.dadr] = ref["rqd"][0]
        d.ctrl[self.aidx] = 0.0
        for i in range(self.meta["J"]):
            if not self.meta["vel"][i]:
                d.ctrl[self.aidx[i]] = q[i]
        mj.mj_forward(self.m, d)
        # cold start like the standalone official scene: the solver must not reuse a
        # warmstart from the previous clip / from the parked fall state.
        d.qacc_warmstart[:] = 0.0
        self.a_prev = np.zeros(self.meta["J"])
        return self.clip_info(idx)

    def _obs(self, fi, a_prev):
        d = self.d
        R_ = quat_to_mat(d.qpos[self.rq + 3:self.rq + 7])
        qj = d.qpos[self.qadr].copy()
        qj[self.meta["vel"]] = 0.0
        rel = R_.T @ self.ref["rR"][fi]
        return np.concatenate((qj - self.meta["q0"], d.qvel[self.dadr].copy(),
                               d.qvel[self.rd + 3:self.rd + 6].copy(), -R_[2, :], a_prev,
                               rel[:, :2].reshape(6)))

    # ---- one control frame (50 Hz; 4 x 5 ms substeps)
    def begin_frame(self):
        d = self.d
        ob = self._obs(self.f, self.a_prev)
        self.hist = (np.repeat(ob[None], self.meta["H"], 0) if self.hist is None
                     else np.concatenate((self.hist[1:], ob[None]), 0))
        act = self._act(self.hist, self.ref["goal"][self.f]).astype(float)
        self.act = act
        for k_, v_ in (("p", d.qpos[self.rq:self.rq + 3].copy()),
                       ("quat", d.qpos[self.rq + 3:self.rq + 7].copy()),
                       ("q", d.qpos[self.qadr].copy()), ("f", self.f)):
            self.traj[k_].append(v_)
        self.u_des = np.where(self.meta["vel"],
                              np.clip(self.meta["alpha"] * act, -self.meta["vlim"], self.meta["vlim"]),
                              self.meta["q0"] + self.meta["alpha"] * act)

    def pre_step(self):
        d = self.d
        q_now = d.qpos[self.qadr].copy()
        qd_now = d.qvel[self.dadr].copy()
        u_app = _pmsm_clip_ctrl(self.u_des, q_now, qd_now, self.kp, self.kd, self.meta["vel"],
                                self.tau_max, self.meta["w_max"], self.meta["knee"]) \
            if self.meta["pmsm_clip"] else self.u_des
        d.ctrl[self.aidx] = u_app
        self.sub_qd.append(qd_now)

    def post_step(self):
        self.sub_tau.append(self.d.actuator_force[self.aidx].copy())

    def end_frame(self):
        d = self.d
        f1 = self.f + 1
        p1 = d.qpos[self.rq:self.rq + 3].copy()
        R1 = quat_to_mat(d.qpos[self.rq + 3:self.rq + 7])
        term = abs(self.ref["rp"][f1, 2] - p1[2]) > self.meta["th_h"] or \
            abs(self.ref["rR"][f1, 2, 2] - R1[2, 2]) > self.meta["th_t"]
        if not term and self.meta["th_o"] > 0:
            term = np.arccos(np.clip((np.trace(self.ref["rR"][f1].T @ R1) - 1) / 2,
                                     -1 + 1e-6, 1 - 1e-6)) > self.meta["th_o"]
        self.a_prev, self.f = self.act, f1
        if term:
            self.fail = self.f
        if term or self.f >= self.L - 1:
            for k_, v_ in (("p", d.qpos[self.rq:self.rq + 3].copy()),
                           ("quat", d.qpos[self.rq + 3:self.rq + 7].copy()),
                           ("q", d.qpos[self.qadr].copy()), ("f", self.f)):
                self.traj[k_].append(v_)
            tr = {k: np.array(v) for k, v in self.traj.items()}
            p_rel = tr["p"] - np.array([self.pad[0], self.pad[1], 0.0])
            m = clip_metrics(p_rel[:-1], tr["quat"][:-1], tr["q"][:-1],
                             self.ref["rp"][tr["f"][:-1]], self.ref["rR"][tr["f"][:-1]],
                             self.ref["rq"][tr["f"][:-1]], self.legs, self.L,
                             self.fail < 0, init_height=self.meta["init_height"])
            m["failed_at"] = int(self.fail)
            m["steps"] = int(len(tr["p"]) - 1)
            m["clip_frames"] = int(self.L)
            m["pmsm"] = pmsm_audit(self.sub_tau, self.sub_qd, self.tau_max,
                                   self.meta["w_max"], knee=self.meta["knee"])
            self.metrics = m
            self.done = True
        return self.done
