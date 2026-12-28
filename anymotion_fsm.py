"""AnyMotion v0.1.0 on the live AS2-W MuJoCo motor plant. SIM_ONLY."""

import hashlib
from pathlib import Path

import mujoco
import numpy as np
from tools.anymotion_core import OfficialAnyMotion, load_meta, quat_to_mat, _pmsm_clip_ctrl

POLICY_ID = "as2w-am-v010-fsm-live-r4"
FILES = {
    "release_v010.onnx": "6dd593acf9028d9e390d266f5d801d7cc5ccddc3a5dd65d886efa930fe4390a5",
    "release_v010.json": "12f3f64113794c141e89e2d13709e96291090abfdeaccbdc59c9753a321921bd",
    "reference_v010.sha256": "0f28e2824bed1643475987c368e20f66e3238bc93a49e6e7fb8e030ac30ce70f",
}


def checked(path, expected):
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError(f"AnyMotion SHA256 mismatch: {path}")
    return path


def catalog(root):
    base = Path(root) / "assets" / "anymotion"
    path = checked(base / "release_v010.json", FILES["release_v010.json"])
    meta = load_meta(root, path)
    # The human-readable spec rounds init_height_m. Use the unrounded
    # clip_metrics threshold from the same release for strict comparisons.
    strict = meta["spec"]["golden"]["clips"]["Q2Q_jump"]["strict"]
    meta["init_height"] = 4 * strict["max_dz_m"]
    return meta


def smooth(x):
    t = min(1.0, max(0.0, x))
    return t * t * (3 - 2 * t)


class LiveMotion(OfficialAnyMotion):
    """Reuse observation, history, ONNX and strict metrics, never place or park a robot."""

    name = "ANYMOTION"

    def __init__(self, sim, root, canon, stand, factory):
        self.sim, self.m, self.d = sim, sim.model, sim.data
        self.root = Path(root)
        self.base = self.root / "assets" / "anymotion"
        self.meta = meta = catalog(root)
        self.policy_path = checked(self.base / "release_v010.onnx", FILES["release_v010.onnx"])
        self.refs_dir = self.base / "reference"
        manifest = checked(self.base / "reference_v010.sha256", FILES["reference_v010.sha256"])
        self.hashes = {name: sha for sha, name in map(str.split, manifest.read_text().splitlines())}
        self.clips = list(meta["clips"])
        if len(self.clips) != 104 or set(self.hashes) != {f"reference/{n}.bin" for n in self.clips}:
            raise ValueError("AnyMotion clip manifest")
        self._sess, self._refs = None, {}
        self.rq, self.rd = meta["rq"], meta["rd"]
        self.order = idx = np.array([canon.index(j.removesuffix("_joint")) for j in meta["jn"]])
        self.qadr, self.dadr, self.aidx = sim.qadr[idx], sim.vadr[idx], sim.act[idx]
        self.legs = np.flatnonzero(~meta["vel"])
        a = meta["spec"]["action"]
        self.K, self.D, self.tau_max = (np.array(a[k]) for k in ("kp", "kd", "effort_limit"))
        self.stand = stand[idx].copy()
        self.to_canon = np.argsort(idx)
        self.kp, self.kd = factory.kp.copy(), factory.kd.copy()
        self.fk, self.fd = self.kp[idx], self.kd[idx]
        self.sub = int(round(meta["dt"] / self.m.opt.timestep))
        if not (
            sim.torque
            and self.m.nq == 23
            and self.m.nv == 22
            and self.m.nu == 16
            and self.m.opt.cone == mujoco.mjtCone.mjCONE_PYRAMIDAL
            and self.m.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON
            and self.m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
            and len(set(idx)) == 16
            and np.array_equal(meta["vel"], idx >= 12)
            and np.all(meta["vlim"][meta["vel"]] == 98.47)
            and meta["pmsm_clip"]
            and np.array_equal(
                self.m.actuator_ctrlrange[self.aidx], np.c_[-self.tau_max, self.tau_max]
            )
            and self.sub == 4
            and self.sub * meta["dec"] == sim.decim
            and np.isclose(self.m.opt.timestep * self.sub, meta["dt"])
        ):
            raise ValueError("AnyMotion requires the single AS2-W 1.25 ms torque FSM scene")
        self.reset_state()
        self.phase = "idle"
        self.results = []
        self.outcome = None

    def prepare(self, token):
        name = str(token)
        if name.isdecimal() and 1 <= int(name) <= len(self.clips):
            name = self.clips[int(name) - 1]
        if name not in self.clips:
            raise ValueError(f"Unknown AnyMotion clip: {token}")
        # Enter and exit upright via actual Q/H/F transitions, including for H/F starts.
        route = ([] if name[0] == "Q" else ["Q2" + name[0]]) + [name]
        if name[2] != "Q":
            route.append(name[2] + "2Q")
        for n in route:
            if n not in self._refs:
                filename = f"reference/{n}.bin"
                checked(self.base / filename, self.hashes[filename])
                ref = self._reference(self.clips.index(n) + 1)
                if len(ref["rp"]) != self.meta["clips"][n]["frames"] or not all(
                    np.isfinite(x).all() for x in ref.values()
                ):
                    raise ValueError(f"Invalid trajectory {n}")
        self._session()
        self.requested, self.route = name, route
        self.results, self.outcome = [], None

    @property
    def passed(self):
        return (
            self.outcome == "FACTORY_STAND"
            and not self.route
            and any(r["clip"] == self.requested for r in self.results)
            and all(
                r["task_success"]
                and r["pmsm"]["max_pmsm_env"] <= 1.0
                and r["pmsm"]["pct_env_over_1"] == 0.0
                for r in self.results
            )
        )

    def enter(self):
        self.reset_state()
        self.phase, self.tick = "prepare", 0
        self.start = self.d.qpos[self.qadr].copy()
        self.start[self.meta["vel"]] = 0
        self.q_init = self._refs[self.route[0]]["rq"][0].copy()
        self.q_init[self.meta["vel"]] = 0

    def _start_segment(self):
        self.reset_state()
        name = self.route.pop(0)
        self.cur = self.clips.index(name) + 1
        source = self._refs[name]
        self.L = len(source["rp"])
        # Rotate only the comparison/reference frame. Relative goals are body-local.
        delta = quat_to_mat(self.d.qpos[3:7]) @ source["rR"][0].T
        psi = np.arctan2(delta[1, 0] - delta[0, 1], delta[0, 0] + delta[1, 1])
        c, s = np.cos(psi), np.sin(psi)
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        p = source["rp"] @ R.T
        self.pad = self.d.qpos[:2] - p[0, :2]
        self.ref = dict(source, rp=p, rR=R @ source["rR"])
        self.phase = "track"

    def _drive(self, u, blend=0.0):
        # Apply the release servo for exactly one 20 ms control tick, including
        # its implicit velocity derivative. Restore the host even on exceptions.
        if not np.isfinite(u).all():
            raise FloatingPointError("non-finite AnyMotion output")
        meta, d = self.meta, self.d
        k = self.K + blend * (self.fk - self.K)
        b = self.D + blend * (self.fd - self.D)
        m = self.m
        par = meta["spec"]["sim"]
        saved = {
            key: getattr(m.opt, key)
            for key in ("integrator", "timestep", "iterations", "ls_iterations", "tolerance")
        }
        if hasattr(m.opt, "ccd_iterations"):
            saved["ccd_iterations"] = m.opt.ccd_iterations
        fields = ("biastype", "gainprm", "biasprm", "ctrllimited", "forcelimited", "forcerange")
        servo = {key: getattr(m, "actuator_" + key).copy() for key in fields}
        try:
            m.opt.timestep = meta["dt"]
            m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
            for key in saved.keys() - {"integrator", "timestep"}:
                setattr(m.opt, key, par[key])
            a = self.aidx
            m.actuator_biastype[a] = int(mujoco.mjtBias.mjBIAS_AFFINE)
            m.actuator_gainprm[a, 0] = np.where(meta["vel"], b, k)
            m.actuator_biasprm[a, 1] = -k
            m.actuator_biasprm[a, 2] = -b
            m.actuator_ctrllimited[a] = False
            m.actuator_forcelimited[a] = True
            m.actuator_forcerange[a] = np.c_[-self.tau_max, self.tau_max]
            for _ in range(meta["dec"]):
                v = d.qvel[self.dadr]
                target = _pmsm_clip_ctrl(
                    u,
                    d.qpos[self.qadr],
                    v,
                    k,
                    b,
                    meta["vel"],
                    self.tau_max,
                    meta["w_max"],
                    meta["knee"],
                )
                d.ctrl[a] = target
                mujoco.mj_step(m, d)
                if self.phase == "track":
                    self.sub_qd.append(v)
                    self.sub_tau.append(d.actuator_force[a].copy())
        finally:
            for key, value in saved.items():
                setattr(m.opt, key, value)
            for key, value in servo.items():
                getattr(m, "actuator_" + key)[:] = value
            d.ctrl[self.aidx] = d.actuator_force[self.aidx]
        self.sim.target = target[self.to_canon]
        self.sim.self_stepped = True
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError("non-finite AnyMotion state")

    def advance(self):
        self.tick += 1
        if self.phase == "prepare":
            t = smooth(self.tick / 45)
            self._drive(self.start + t * (self.q_init - self.start), min(1.0, (55 - self.tick) / 30))
            if self.sim.upright() < 0.90:
                return "PASSIVE"
            if self.tick >= 55:
                self._start_segment()
        elif self.phase == "track":
            self.begin_frame()
            self._drive(self.u_des)
            if self.end_frame():
                # Retain the unrounded value as well as the official rounded audit.
                env = (1 - self.meta["knee"]) * np.asarray(self.sub_tau) / self.tau_max
                env += np.asarray(self.sub_qd) / self.meta["w_max"]
                self.metrics["env_peak"] = float(np.abs(env).max())
                self.results.append(dict(clip=self.clip_name(self.cur), **self.metrics))
                # Hard termination interrupts playback. An offline score miss
                # alone must not drop an upright robot into zero torque.
                if not self.metrics["full"]:
                    return "PASSIVE"
                if self.route:
                    self._start_segment()
                else:
                    self.phase, self.tick = "stand", 0
                    self.last = self.u_des.copy()
        elif self.phase == "stand":
            t = smooth(self.tick / 60)
            u = self.last + t * (self.stand - self.last)
            w = self.meta["vel"]
            u[w] = self.last[w] * max(0.0, 1 - self.tick / 5)
            self._drive(u, min(1.0, self.tick / 20))
            if self.sim.upright() < 0.80:
                return "PASSIVE"
            if self.tick >= 100:
                stable = (
                    self.sim.upright() > 0.98
                    and np.linalg.norm(self.sim.angvel_b()) < 0.3
                    and np.linalg.norm(self.d.qvel[:2]) < 0.08
                    and np.max(np.abs(self.sim.q16()[:12] - self.stand[self.to_canon][:12])) < 0.15
                )
                return "FACTORY_STAND" if stable else "PASSIVE"
        else:
            raise RuntimeError("AnyMotion not prepared")

    def status(self):
        return f"{self.requested} {self.phase} {self.clip_name(self.cur) if self.cur else '-'} {self.f}/{self.L}"
