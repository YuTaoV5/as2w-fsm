"""AnyMotion v0.1.0 policy on the active UnifiedFSM robot. SIM_ONLY.

Port of the release route/transition logic in ../anymotion_fsm.py. Only load
the observation, reference, ONNX and metric helpers, never an external scene.
The host owns model, data, physics options, viewer, camera and clock.
"""
import hashlib
import importlib.util
import os
from pathlib import Path

import mujoco
import numpy as np

POLICY_ID = "as2w-am-v010-f160-shared-r2"
FILES = {
    "release_v010.onnx": "6dd593acf9028d9e390d266f5d801d7cc5ccddc3a5dd65d886efa930fe4390a5",
    "release_v010.json": "12f3f64113794c141e89e2d13709e96291090abfdeaccbdc59c9753a321921bd",
    "reference_v010.sha256": "0f28e2824bed1643475987c368e20f66e3238bc93a49e6e7fb8e030ac30ce70f",
}


def checked(path, expected):
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError(f"AnyMotion SHA256 mismatch: {path}")
    return path



def _release():
    for folder in (os.getenv("AS2W_ANYMOTION_DIR"), os.getenv("AS2W_LEGACY_DIR"),
                   os.getenv("AS2W_FSM_DIR"), Path(__file__).resolve().parents[1],
                   "/home/robot/as2w_fsm"):
        if not folder:
            continue
        root = Path(folder).resolve()
        if (root / "assets/anymotion/release_v010.json").is_file():
            path = checked(root / "tools/anymotion_core.py",
                           "ff6fc1b841a43358b4c975b9ccb585f529624d470ce88d88357320cb3d5481c2")
            spec = importlib.util.spec_from_file_location("as2w_motion_core", path)
            core = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(core)
            return root, core
    raise FileNotFoundError("Set AS2W_ANYMOTION_DIR to the folder containing assets/anymotion and tools")


ROOT, core = _release()


def catalog(root=ROOT):
    base = Path(root) / "assets" / "anymotion"
    path = checked(base / "release_v010.json", FILES["release_v010.json"])
    meta = core.load_meta(root, path)
    # The human-readable spec rounds init_height_m. Use the unrounded
    # clip_metrics threshold from the same release for strict comparisons.
    strict = meta["spec"]["golden"]["clips"]["Q2Q_jump"]["strict"]
    meta["init_height"] = 4 * strict["max_dz_m"]
    return meta


def smooth(x):
    t = min(1.0, max(0.0, x))
    return t * t * (3 - 2 * t)


class SharedMotion(core.OfficialAnyMotion):
    """Reuse observation, history, ONNX and strict metrics, never place or park a robot."""

    name = "ANYMOTION"
    policy_id = POLICY_ID

    def __init__(self, sim, order, stand, period):
        self.sim, self.m, self.d = sim, sim.model, sim.data
        self.root = ROOT
        self.base = ROOT / "assets" / "anymotion"
        self.meta = meta = catalog()
        self.policy_path = checked(self.base / "release_v010.onnx", FILES["release_v010.onnx"])
        self.refs_dir = self.base / "reference"
        manifest = checked(self.base / "reference_v010.sha256", FILES["reference_v010.sha256"])
        self.hashes = {name: sha for sha, name in map(str.split, manifest.read_text().splitlines())}
        self.clips = list(meta["clips"])
        if len(self.clips) != 104 or set(self.hashes) != {f"reference/{n}.bin" for n in self.clips}:
            raise ValueError("AnyMotion clip manifest")
        self._sess, self._refs = None, {}
        self.rq, self.rd = meta["rq"], meta["rd"]
        names = [j.removesuffix("_joint") for j in meta["jn"]]
        if len(names) != 16 or set(names) != set(order):
            raise ValueError("AnyMotion axis names do not match the active world")
        idx = np.array([order.index(n) for n in names])
        self.qadr = np.array([sim.joint_qadr[n] for n in names])
        self.dadr = np.array([sim.joint_dadr[n] for n in names])
        self.aidx = a = np.array([sim.aid[n] for n in names])
        self.legs = np.flatnonzero(~meta["vel"])
        self.hips = np.array([n.endswith("_hip") for n in names])
        action = meta["spec"]["action"]
        self.K, self.D, self.tau_max = (np.array(action[k]) for k in ("kp", "kd", "effort_limit"))
        self.stand = stand[idx].copy()
        self.to_canon = np.argsort(idx)
        m = self.m
        if not (m.nq == 23 and m.nv == 22 and m.nu == 16 and self.rq == self.rd == 0
                and m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
                and np.array_equal(meta["vel"], idx >= 12)
                and np.all(a >= 0) and len(set(a)) == 16
                and np.array_equal(m.actuator_trnid[a, 0], [sim.jid[n] for n in names])
                and np.all(m.actuator_biastype[a] == mujoco.mjtBias.mjBIAS_AFFINE)
                and np.all(m.jnt_actfrclimited[m.actuator_trnid[a, 0]])
                and np.array_equal(m.jnt_actfrcrange[m.actuator_trnid[a, 0]], np.c_[-self.tau_max, self.tau_max])
                and np.array_equal(m.actuator_forcerange[a], np.c_[-self.tau_max, self.tau_max])
                and meta["pmsm_clip"] and m.opt.timestep == meta["dt"]
                and meta["dec"] * meta["dt"] == period
                and m.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST):
            raise ValueError("Active model cannot run AnyMotion on its existing actuators/timestep")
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
                    self._refs.pop(n, None)
                    raise ValueError(f"Invalid trajectory {n}")
        self._session()
        self.reset_state()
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
        # Read the host's current stand gains; no second stand profile.
        self.fk = -self.m.actuator_biasprm[self.aidx, 1].copy()
        self.fd = -self.m.actuator_biasprm[self.aidx, 2].copy()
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
        delta = core.quat_to_mat(self.d.qpos[3:7]) @ source["rR"][0].T
        psi = np.arctan2(delta[1, 0] - delta[0, 1], delta[0, 0] + delta[1, 1])
        c, s = np.cos(psi), np.sin(psi)
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        p = source["rp"] @ R.T
        self.pad = self.d.qpos[:2] - p[0, :2]
        self.ref = dict(source, rp=p, rR=R @ source["rR"])
        self.phase = "track"

    def _drive(self, u, blend=0.0):
        """Apply release PD and PMSM clipping; never change world physics or reset state."""
        if not np.isfinite(u).all():
            raise FloatingPointError("non-finite AnyMotion target")
        self.u_des = u
        m, d, a = self.m, self.d, self.aidx
        self.kp = self.K + blend * (self.fk - self.K)
        self.kd = self.D + blend * (self.fd - self.D)
        gain = m.actuator_gainprm[a, 0].copy()
        bias = m.actuator_biasprm[a, 1:3].copy()
        limited = m.actuator_ctrllimited[a].copy()
        force = m.actuator_forcelimited[a].copy()
        try:
            m.actuator_gainprm[a, 0] = np.where(self.meta["vel"], self.kd, self.kp)
            m.actuator_biasprm[a, 1] = -self.kp
            m.actuator_biasprm[a, 2] = -self.kd
            m.actuator_forcelimited[a] = True
            m.actuator_ctrllimited[a] = False  # release clips each target in pre_step
            for _ in range(self.meta["dec"]):
                self.pre_step()
                self.sim.step(1)
                self.post_step()
        finally:
            m.actuator_gainprm[a, 0] = gain
            m.actuator_biasprm[a, 1:3] = bias
            m.actuator_ctrllimited[a] = limited
            m.actuator_forcelimited[a] = force
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError("non-finite AnyMotion state")

    def advance(self):
        self.tick += 1
        if self.phase == "prepare":
            t = smooth(self.tick / 45)
            self._drive(self.start + t * (self.q_init - self.start), min(1.0, (55 - self.tick) / 30))
            if (-self.sim.parts()[1][2]) < 0.90:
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
            # Only after the final policy frame. Loaded wheels can resist the
            # lateral change from release stance to the host's narrower stand.
            # Use half the measured offset for one smooth pulse, then command
            # the unmodified host stand for the original 40-tick stability test.
            if self.tick == 60:
                error = self.stand[self.hips] - self.d.qpos[self.qadr[self.hips]]
                limit = np.abs(self.stand[self.hips])
                self.return_offset = .5 * np.clip(error, -limit, limit)
            if 60 <= self.tick < 100:
                u[self.hips] += self.return_offset * np.sin(np.pi * (self.tick - 60) / 40) ** 2
            self._drive(u, min(1.0, self.tick / 20))
            if (-self.sim.parts()[1][2]) < 0.80:
                return "PASSIVE"
            if self.tick >= 140:
                stable = (
                    (-self.sim.parts()[1][2]) > 0.98
                    and np.linalg.norm(self.sim.parts()[0]) < 0.3
                    and np.linalg.norm(self.d.qvel[:2]) < 0.08
                    and np.max(np.abs(self.sim.get_q()[:12] - self.stand[self.to_canon][:12])) < 0.15
                )
                return "FACTORY_STAND" if stable else "PASSIVE"
        else:
            raise RuntimeError("AnyMotion not prepared")

    def status(self):
        if self.phase != "track":
            return f"{self.requested}  {self.phase}"
        return f"{self.clip_name(self.cur)}  {self.f}/{self.L}"


class MotionMenu:
    """Input and HUD only. The main loop remains the sole simulation owner."""

    def __init__(self):
        clips = catalog()["clips"]
        self.names = list(clips)
        self.families = [c["family"] for c in clips.values()]
        self.groups = list(dict.fromkeys(self.families))
        self.index = 99
        self.digits = None
        self.message = ""

    def key(self, key):
        if key == "y":
            self.digits = ""
        elif self.digits is not None:
            if key in ("\n", "\r"):
                token, self.digits = self.digits, None
                if token:
                    return "AM/" + token
            elif key in ("\b", "\x7f"):
                self.digits = self.digits[:-1]
            elif key.isdecimal() and len(self.digits) < 3:
                self.digits += key
        return None

    def action(self, act, fsm):
        self.message = ""
        if act in ("am_prev", "am_next"):
            self.index = (self.index + (1 if act == "am_next" else -1)) % len(self.names)
        elif act in ("am_family_prev", "am_family_next"):
            pos = self.groups.index(self.families[self.index])
            step = 1 if act == "am_family_next" else -1
            self.index = self.families.index(self.groups[(pos + step) % len(self.groups)])
        elif act == "am_play" or act.startswith("AM/"):
            token = act[3:] if act.startswith("AM/") else str(self.index + 1)
            try:
                fsm.start_motion(token)
                self.index = self.names.index(fsm.motion.requested)
            except Exception as exc:
                self.message = str(exc)[:65]
                print(f"[AnyMotion] rejected: {exc}", flush=True)

    def hud(self, fsm, view):
        scale, pos = mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos
        name = self.names[self.index]
        status = fsm.motion.status() if fsm.state == "ANYMOTION" else fsm.state
        if fsm.state == "FACTORY_STAND" and fsm.motion_ready:
            result = "PASS" if fsm.motion.passed else "CHECK FAILED"
            status = f"{fsm.motion.requested}   {result}   {fsm.state}"
        if self.digits is not None:
            status = f"ID: {self.digits}_"
        return [
            (scale, pos.mjGRID_TOPLEFT, f"ANYMOTION   #{self.index + 1:03d}  {name}  [{self.families[self.index]}]\n"
             + (self.message or status), ""),
            (scale, pos.mjGRID_TOPRIGHT, f"{fsm.lane}   {fsm.model}\nL3: {view.mode}", ""),
            (scale, pos.mjGRID_BOTTOMLEFT, "R2 + arrows: clip / family   L2 or R3: play\nY + ID + Enter    L1/R1: lane", ""),
            (scale, pos.mjGRID_BOTTOMRIGHT, "Auto return on success", ""),
        ]
