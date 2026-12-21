from __future__ import annotations

import hashlib
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
import tempfile
_HOLDER=tempfile.TemporaryDirectory(prefix="f160_")
BUILD_DIR=_HOLDER.name
BASE_XML=str(Path(__file__).resolve().with_name("robot.xml"))
import mujoco as mj  # noqa: E402

# ------------------------------------------------------------------ contract
LEGS = ["FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
        "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf"]
WHEELS = ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]
ACTION_ORDER = LEGS + WHEELS                      # policy order (leg-major, wheels last)
URDF_ORDER = [f"{leg}_{p}" for leg in ("FL", "FR", "RL", "RR")
              for p in ("hip", "thigh", "calf", "foot")]  # MJCF joint order
ACTION_TO_URDF = [URDF_ORDER.index(n) for n in ACTION_ORDER]
FOOT_IDX = [12, 13, 14, 15]
LEG_IDX = list(range(12))
LEG_NAMES = ("FL", "FR", "RL", "RR")
WHEEL_BODY = {"FL": 5, "FR": 9, "RL": 13, "RR": 17}
CALF_BODY = {"FL": 4, "FR": 8, "RL": 12, "RR": 16}
THIGH_BODY = {"FL": 3, "FR": 7, "RL": 11, "RR": 15}
BASE_BODY = 1
WHEEL_R = 0.086
RESET_Z = 0.45593
POLICY_DT = 0.02
PHYS_DT = 0.005
CLIP_ACTIONS = 100.0
STEP_LIMIT = None       # optional global cap on rollout steps (e.g. 600 for B armA protocol)

HIP_SCALE = {"FL_hip": 0.125, "FR_hip": 0.125, "RL_hip": 0.125, "RR_hip": 0.125}
LEG_SCALE_FLAT = np.array([HIP_SCALE[n] if n.endswith("_hip") else 0.25 for n in LEGS], np.float64)
LEG_SCALE_STAIR = np.full(12, 0.25, np.float64)
# common (deployment) action unit == flat contract unit: physical target = default + LEG_SCALE_FLAT * a_common
# conversion stair-raw -> common: common = factor * stair_raw
STAIR_TO_COMMON = np.concatenate([np.where(np.array([n.endswith("_hip") for n in LEGS]), 2.0, 1.0),  # 0.25/0.125=2 for hips
                                  np.full(4, 2.0)])  # 10/5 = 2 for wheels


@dataclass
class Contract:
    name: str
    obs_mode: str = "342"                # '57' | '342'
    cmd_scale: tuple = (1.0, 1.0, 1.0)
    vel_scale: float = 5.0
    kd_wheel: float = 2.0
    leg_scale: np.ndarray = field(default_factory=lambda: LEG_SCALE_FLAT.copy())
    leg_action_alpha: float = 0.0
    wheel_action_cap: float | None = None
    soft_limits: tuple | None = None     # (sw_th, sw_ca, st_th, st_ca)
    wheel_feedback: bool = True
    legacy_loads: bool = False          # True: reproduce reference foot_load()==0 bug (all-frame swing clamp)
    wheel_ctrlrange: float = 12.0       # MJCF wheel <velocity> ctrlrange ± rad/s; reference asset=12 (~1.03 m/s)
                                        # Lead decision: high-speed F8 retest with --wheel-ctrlrange 20 (>=1.5 m/s)
    rear_relax_th: float = 0.0          # Option A: relax SWING thigh upper limit on REAR legs (RL/RR) by +rad
    rear_relax_ca: float = 0.0          # Option A: relax SWING calf lower limit on REAR legs by -rad
    rear_relax_th_st: float = 0.0       # Option A: relax STANCE thigh upper limit on REAR legs by +rad (1.30->1.40)
    rear_relax_ca_st: float = 0.0       # Option A: relax STANCE calf lower limit on REAR legs by -rad (-2.72->-2.90)


    # `--contract stair_r1 --soft-mode target` (target-side) and the v2 training env `--cmd-scale 1,1,1`.

CONTRACTS={
    "stair_r1_cmd1": Contract("stair342_r1_cmd1", obs_mode="342", cmd_scale=(1.0, 1.0, 1.0), vel_scale=10.0,
                              kd_wheel=2.0, leg_scale=LEG_SCALE_STAIR.copy(), leg_action_alpha=0.6,
                              wheel_action_cap=0.7558139534883722, soft_limits=(1.20, -2.65, 0.0, 0.0)),
}
def default_pos(order=None):
    order = ACTION_ORDER if order is None else order
    d = {}
    for leg in LEG_NAMES:
        d[f"{leg}_hip"] = -0.15 if leg in ("FL", "RL") else 0.15
        d[f"{leg}_thigh"] = 0.60
        d[f"{leg}_calf"] = -1.20
        d[f"{leg}_foot"] = 0.0
    return np.array([d[n] for n in order], np.float64)


DEFAULT_POS = default_pos()


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


# ------------------------------------------------------------------ scene utils
def _base_tree():
    tree = ET.parse(BASE_XML)
    root = tree.getroot()
    root.find("compiler").set("meshdir",Path(BASE_XML).parent.as_posix())
    world = root.find("worldbody")
    for g in list(world.findall("geom")):
        world.remove(g)
    for l in list(world.findall("light")):
        world.remove(l)
    return tree, root, world


def _patch_robot(root, mu):
    fric = f"{mu} 0.005 0.0001"
    for leg in LEG_NAMES:
        foot = None
        for body in root.iter("body"):
            if body.get("name") == f"{leg}_foot":
                foot = body
                break
        assert foot is not None, leg
        for g in list(foot.findall("geom")):
            g.set("friction", fric)
            g.set("solref", "0.007 1")
        ET.SubElement(foot, "geom", name=f"{leg}_foot_mesh_col", type="mesh",
                      mesh=f"{leg}_foot", friction=fric, contype="1", conaffinity="1",
                      condim="3", solref="0.007 1", rgba="0.62 0.62 0.66 1")


def _lights(world):
    ET.SubElement(world, "light", pos="2 2 6", dir="-0.3 -0.3 -1",
                  diffuse="0.7 0.7 0.7", specular="0.2 0.2 0.2")
    ET.SubElement(world, "light", pos="-3 -2 4", dir="0.6 0.5 -1",
                  diffuse="0.35 0.35 0.4", specular="0.1 0.1 0.1")


def _box(world, name, cx, cy, cz, sx, sy, sz, mu=0.8, rgba="0.55 0.45 0.33 1", quat=None):
    attrs = dict(name=name, type="box", size=f"{sx/2:.6f} {sy/2:.6f} {sz/2:.6f}",
                 pos=f"{cx:.6f} {cy:.6f} {cz:.6f}",
                 friction=f"{mu} 0.005 0.0001", rgba=rgba,
                 contype="1", conaffinity="1", solref="0.007 1")
    if quat is not None:
        attrs["quat"] = " ".join(f"{v:.8f}" for v in quat)
    ET.SubElement(world, "geom", **attrs)


def _write(tree, path):
    tree.write(path, encoding="unicode")
    return path


def _name(prefix, *parts):
    return os.path.join(BUILD_DIR, prefix + "_" + "_".join(str(p) for p in parts) + ".xml")

def scene_stairs_up(height=0.16, tread=0.30, n=9, first=1.3, width=3.0, platform_len=3.0, mu=0.8, tread_jit=0.0, h_jit=0.0, jit_seed=0):
    jt = f"tj{tread_jit:.2f}_hj{h_jit:.2f}_js{jit_seed}" if (tread_jit or h_jit) else ""
    path = _name("up", str(height),str(tread), f"n{n}", f"f{first:.2f}", f"w{width:.1f}", f"mu{mu:.2f}", f"pl{platform_len:.1f}", jt)
    if os.path.exists(path):
        return path
    tree, root, world = _base_tree()
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05", pos="0 0 0",
                  friction=f"{mu} 0.005 0.0001", rgba="0.30 0.32 0.35 1",
                  contype="1", conaffinity="1", solref="0.007 1")
    rng = np.random.default_rng(20261218 + 1000 * jit_seed) if (tread_jit or h_jit) else None
    xk = first; hk = 0.0
    for k in range(n):
        tk = float(tread + (rng.uniform(-tread_jit, tread_jit) if rng is not None else 0.0))
        dk = float(height + (rng.uniform(-h_jit, h_jit) if rng is not None else 0.0))
        h = hk + dk
        _box(world, f"tread_{k+1}", xk + tk / 2, 0.0, h / 2, tk, width, h, mu=mu)
        xk += tk; hk = h
    top_x0 = xk
    top_h = hk
    _box(world, "top_platform", top_x0 + platform_len / 2, 0.0, top_h / 2, platform_len, width, top_h, mu=mu,
         rgba="0.50 0.42 0.30 1")
    _lights(world); _patch_robot(root, mu)
    return _write(tree, path)


class StrictRunner:
    """MuJoCo runner with configurable deploy contract (one model per instance)."""

    def __init__(self, xml, contract: Contract, seed=0):
        self.xml = xml
        self.contract = contract
        self.model = mj.MjModel.from_xml_path(xml)
        self.data = mj.MjData(self.model)
        self.rng = np.random.default_rng(seed)
        self.foot_idx = [ACTION_ORDER.index(n) for n in WHEELS]
        self.leg_idx = [i for i in range(16) if i not in self.foot_idx]
        self.jid = {n: mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_JOINT, n) for n in URDF_ORDER}
        self.aid = {n: mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_ACTUATOR, "a_" + n) for n in URDF_ORDER}
        self.joint_qadr = {n: int(self.model.jnt_qposadr[self.jid[n]]) for n in URDF_ORDER}
        self.joint_dadr = {n: int(self.model.jnt_dofadr[self.jid[n]]) for n in URDF_ORDER}
        self.body_id = {n: mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_BODY, n) for n in
                        ["base_link", "FL_thigh", "FL_calf", "FR_thigh", "FR_calf", "RL_thigh", "RL_calf",
                         "RR_thigh", "RR_calf", "FL_foot", "FR_foot", "RL_foot", "RR_foot"]}
        self.geom_name = {i: (mj.mj_id2name(self.model, mj.mjtObj.mjOBJ_GEOM, i) or "") for i in range(self.model.ngeom)}
        self.geom_body = np.asarray(self.model.geom_bodyid)
        self.default = default_pos(ACTION_ORDER)
        self._patch_actuators()
        self.tilt_hist = []

    def _patch_actuators(self):
        c = self.contract
        # NOTE (finding): the reference d16 patch tries to set wheel kv=1.0 but its
        # wheel_is_velocity detection reads forcerange before patching (default 0,0),
        # so it never fires; the validated baseline runs with XML kv=2.0.  We keep
        # XML kv unless a contract explicitly asks otherwise.
        for n in WHEELS:
            aid = self.aid[n]
            if abs(c.kd_wheel - 2.0) > 1e-9:
                self.model.actuator_gainprm[aid, 0] = c.kd_wheel
                self.model.actuator_biasprm[aid, 1] = -c.kd_wheel
            self.model.actuator_forcerange[aid] = [-15.0, 15.0]
            # wheel <velocity> ctrlrange: default model ±12 rad/s (reference asset cap ~1.03 m/s)
            wcr = float(getattr(c, "wheel_ctrlrange", 12.0) or 12.0)
            self.model.actuator_ctrlrange[aid] = [-wcr, wcr]
        eff = {"hip": 60.0, "thigh": 60.0, "calf": 90.0, "foot": 15.0}
        for n in LEGS:
            aid = self.aid[n]
            kp, kd = 55.0, 2.0
            self.model.actuator_gainprm[aid, 0] = kp
            self.model.actuator_biasprm[aid, 1] = -kp
            self.model.actuator_biasprm[aid, 2] = -kd
            self.model.actuator_forcerange[aid] = [-eff[n.split("_")[-1]], eff[n.split("_")[-1]]]

    # ------------------------------------------------------------- state
    def set_qpos(self, q):
        for i, n in enumerate(ACTION_ORDER):
            self.data.qpos[self.joint_qadr[n]] = q[i]

    def get_q(self):
        return np.array([self.data.qpos[self.joint_qadr[n]] for n in ACTION_ORDER], np.float64)

    def get_dq(self):
        return np.array([self.data.qvel[self.joint_dadr[n]] for n in ACTION_ORDER], np.float64)

    def reset(self, x=0.0, y=0.0, z=RESET_Z, quat=None, yaw=0.0, qvel_jitter=0.0, seed=0):
        self.set_qpos(self.default)
        self.data.qpos[0] = x
        self.data.qpos[1] = y
        self.data.qpos[2] = z
        if quat is None:
            quat = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        self.data.qpos[3:7] = quat
        self.data.qvel[:] = 0.0
        if qvel_jitter > 0:
            rng = np.random.default_rng(seed + 991)
            self.data.qvel[6:] = rng.uniform(-qvel_jitter, qvel_jitter, self.model.nv - 6)
        mj.mj_forward(self.model, self.data)
        self.tilt_hist = []

    def step(self, n_sub=4):
        for _ in range(n_sub):
            mj.mj_step(self.model, self.data)

    # ------------------------------------------------------------- obs parts
    def parts(self):
        q = self.get_q()
        dq = self.get_dq()
        q_obs = q.copy(); q_obs[self.foot_idx] = 0.0
        dof_err = q_obs - self.default
        dq_obs = dq.copy()   # both contracts use wheel-feedback ON
        gyro = self.data.qvel[3:6].copy()
        R = np.zeros(9); mj.mju_quat2Mat(R, self.data.qpos[3:7]); R = R.reshape(3, 3)
        grav = (R.T @ np.array([0.0, 0.0, -1.0])).astype(np.float64)
        return gyro, grav, dof_err, dq_obs

    # ------------------------------------------------------------- telemetry
    def yaw(self):
        w, x, y, z = self.data.qpos[3:7]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def quat(self):
        return self.data.qpos[3:7].copy()

    def root_xyz(self):
        return self.data.qpos[0:3].copy()

    def vel_body(self):
        yaw = self.yaw()
        vx_w, vy_w = float(self.data.qvel[0]), float(self.data.qvel[1])
        return (math.cos(yaw) * vx_w + math.sin(yaw) * vy_w,
                -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w)

    def tilt_deg(self):
        gyro, grav, _, _ = self.parts()
        return float(np.degrees(np.arccos(np.clip(-grav[2], -1.0, 1.0))))

    def wheel_pos(self):
        out = {}
        for leg in LEG_NAMES:
            out[leg] = self.data.xpos[self.body_id[f"{leg}_foot"]].copy()
        return out

    def joint_positions(self):
        q = self.get_q()
        th = np.array([q[1 + 3 * k] for k in range(4)])
        ca = np.array([q[2 + 3 * k] for k in range(4)])
        return th, ca

    def contact_scan(self):
        """Returns foot loads (4), knee/calf contact flags (4), thigh contact, base contact, geom-contact names."""
        loads = np.zeros(4); knee = np.zeros(4, bool); thigh = np.zeros(4, bool)
        base_c = 0.0; wall_hit = False; wheel_slip_force = 0.0
        body_to_leg = {WHEEL_BODY[l]: i for i, l in enumerate(LEG_NAMES)}
        calf_to_leg = {CALF_BODY[l]: i for i, l in enumerate(LEG_NAMES)}
        thigh_to_leg = {THIGH_BODY[l]: i for i, l in enumerate(LEG_NAMES)}
        for c in range(self.data.ncon):
            con = self.data.contact[c]
            b1 = int(self.geom_body[con.geom1]); b2 = int(self.geom_body[con.geom2])
            f = float(self.data.efc_force[con.efc_address]) if con.efc_address >= 0 else 0.0
            if b1 == 0 and b2 == 0:
                continue
            if b1 == 0 or b2 == 0:
                rb = b2 if b1 == 0 else b1
                tg = con.geom2 if b1 == 0 else con.geom1
                gname = self.geom_name.get(int(tg), "")
                if "wall" in gname:
                    wall_hit = True
                if rb in body_to_leg:
                    loads[body_to_leg[rb]] += f
                elif rb in calf_to_leg:
                    knee[calf_to_leg[rb]] = True
                elif rb in thigh_to_leg:
                    thigh[thigh_to_leg[rb]] = True
                elif rb == BASE_BODY:
                    base_c += f
        return loads, knee, thigh, base_c, wall_hit

    # ------------------------------------------------------------- control
    def apply_targets(self, leg_target, wheel_vel):
        ctrl = np.zeros(16)
        ctrl[self.leg_idx] = leg_target[self.leg_idx]
        ctrl[self.foot_idx] = wheel_vel[self.foot_idx]
        for i, n in enumerate(ACTION_ORDER):
            self.data.ctrl[self.aid[n]] = ctrl[i]


# ------------------------------------------------------------------ observers
class OwnObserver:
    """Maintains the 6-frame history in one contract's own units."""

    def __init__(self, contract: Contract, cmd_scale=None):
        self.c = contract
        self.cmd_scale = np.asarray(contract.cmd_scale if cmd_scale is None else cmd_scale, np.float64)
        self.reset()

    def reset(self):
        self.u8 = (getattr(self.c, "obs_mode", "342") == "486")
        self.hist = np.zeros((6, 81 if self.u8 else 57), np.float64)
        self.valid = False
        self.last_action = np.zeros(16, np.float64)
        # U8 proprio state (same as env/ref_p3_policy): init wheel_req=0, tl=1, tb=0.5, bd=0, lift_prev=False
        self.wheel_req = np.zeros(4, np.float64); self.tl = np.ones(4, np.float64); self.tb = np.full(4, 0.5, np.float64)
        self.bd = np.zeros(4, np.float64); self.lift_prev = np.zeros(4, dtype=bool)

    def _u8_proprio(self, dof_err, dq, dt=0.02):
        # q_pol = q_default + dof_err (wheels 0); default: FL/RL hip -0.15, FR/RR +0.15, thigh 0.60, calf -1.20
        qdef = np.array([-0.15, 0.6, -1.2, 0.15, 0.6, -1.2, -0.15, 0.6, -1.2, 0.15, 0.6, -1.2, 0.0, 0.0, 0.0, 0.0], np.float64)
        q = dof_err + qdef
        dq_w = np.asarray(dq[12:16], np.float64); u = self.wheel_req
        VEL = 10.0
        slip = np.clip((u - dq_w) / VEL, -2.0, 2.0)
        blocked = (u > 0.5) & (dq_w < 0.5 * u) & ((u - dq_w) > 0.25)
        self.bd = np.where(blocked, np.minimum(self.bd + dt, 1.0), 0.0)
        self.tb = np.where(blocked, 0.0, np.minimum(self.tb + dt, 0.5))
        qh = q[0:12:3]; qt = q[1:12:3]; qc = q[2:12:3]
        th_off = np.array([0.1054, -0.1054, 0.1054, -0.1054])
        z = th_off * np.sin(qh) - 0.212 * np.cos(qt) - 0.212 * np.cos(qt + qc) - 0.086 * np.cos(qh)
        h = np.clip(z + 0.45073, -0.05, 0.20)
        lift_now = h >= 0.025
        lift_ev = lift_now & ~self.lift_prev
        self.tl = np.where(lift_ev, 0.0, np.minimum(self.tl + dt, 1.0))
        self.lift_prev = lift_now
        tau_w = np.clip(2.0 * (u - dq_w) / 15.0, -2.0, 2.0)
        return np.concatenate([slip, np.clip(self.bd / 0.5, 0.0, 2.0), tau_w, np.clip(h / 0.10, -0.5, 2.0), self.tl, np.clip(self.tb / 0.5, 0.0, 1.0)]).astype(np.float64)

    def build(self, parts, cmd):
        gyro, grav, dof_err, dq = parts
        cmdv = np.asarray(cmd, np.float64)
        base = np.concatenate([gyro * 0.25, grav, cmdv * self.cmd_scale, dof_err, dq * 0.05, self.last_action]).astype(np.float64)
        if self.u8:
            fr = np.concatenate([base, self._u8_proprio(dof_err, dq)]).astype(np.float64)
        else:
            fr = base
        if not self.valid:
            self.hist[:] = fr; self.valid = True
        else:
            self.hist = np.roll(self.hist, 1, axis=0); self.hist[0] = fr
        if self.c.obs_mode == "57":
            return base[None, :].astype(np.float32)
        return self.hist.reshape(1, -1).astype(np.float32)

    def set_wheel_req(self, u4):
        if getattr(self, 'u8', False):
            self.wheel_req = np.asarray(u4, np.float64).copy()

    def set_last_action(self, a):
        self.last_action = np.asarray(a, np.float64).copy()


def _soft_limit_targets(leg_target, loads, soft):
    """Physical phase soft limits (parity with deployment clamp): cap thigh when unloaded/stance, floor calf."""
    if soft is None:
        return leg_target
    sw_th, sw_ca, st_th, st_ca = soft
    for k in range(4):
        unl = loads[k] < 5.0
        p_th = 1 + 3 * k; p_ca = 2 + 3 * k
        if sw_th > 0 or st_th > 0:
            cap = sw_th if unl else (st_th if st_th > 0 else 99.0)
            leg_target[p_th] = min(leg_target[p_th], cap)
        if sw_ca < 0 or st_ca < 0:
            flo = sw_ca if unl else (st_ca if st_ca < 0 else -99.0)
            leg_target[p_ca] = max(leg_target[p_ca], flo)
    return leg_target


class ExpertPilot:
    """Single-expert deployment pilot (owns contract state, alpha filter, soft limits)."""

    def __init__(self, sim: StrictRunner, onnx_path, contract: Contract, seed=0):
        import onnxruntime as ort
        self.sim = sim
        opts=ort.SessionOptions(); opts.intra_op_num_threads=1; opts.inter_op_num_threads=1
        self.sess = ort.InferenceSession(onnx_path,sess_options=opts, providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        # auto-detect U8 proprio obs (486 = 6 x 81) from ONNX input shape -> switch contract obs_mode
        try:
            ishape = self.sess.get_inputs()[0].shape
            idim = int(ishape[-1]) if ishape and ishape[-1] is not None else None
        except Exception:
            idim = None
        if idim == 486 and getattr(contract, "obs_mode", "342") != "486":
            import dataclasses as _dc
            contract = _dc.replace(contract, obs_mode="486")
        self.c = contract
        # P3 ONNX exports bake the leg EMA (leg_action_alpha) and wheel action cap
        # inside the graph (see export_onnx.py Export.forward / export.json).
        # Applying them again in the pilot would double-filter (EMA twice).
        # Detect from export.json next to the ONNX; default = not baked (flat models).
        self.baked_ema = False
        self.baked_cap = False
        try:
            import json as _json, os as _os
            _ej = _os.path.join(_os.path.dirname(_os.path.abspath(onnx_path)), "export.json")
            if _os.path.isfile(_ej):
                _m = _json.load(open(_ej))
                _a = _m.get("leg_action_alpha", 1.0)
                self.baked_ema = bool(_a is not None and 0.0 < float(_a) < 0.999)
                self.baked_cap = bool(_m.get("max_wheel_action_abs") is not None)
        except Exception:
            pass
        if not (self.baked_ema and self.baked_cap): raise ValueError("Missing export metadata")
        self.obs = OwnObserver(contract)
        self.prev_leg = np.zeros(12)
        self.last_a = np.zeros(16)
        self.last_common = np.zeros(16)
        self.dyn_wheel_cap = None   # P2-C: optional callable(pilot)->cap m/s (two-stage cap experiments)

    def reset(self):
        self.obs.reset(); self.prev_leg = np.zeros(12); self.last_a = np.zeros(16); self.last_common = np.zeros(16)

    def act(self, cmd, postprocess=True):
        """Compute action + physical targets for this step; does NOT apply.

        postprocess=False returns the raw clipped action (own units) without EMA / wheel cap /
        soft limits -- used by FusionPilot, which applies the unified contract after blending.
        """
        parts = self.sim.parts()
        obs = self.obs.build(parts, cmd)
        raw = self.sess.run(None, {self.inp: obs})[0][0].astype(np.float64)
        a = np.clip(raw, -CLIP_ACTIONS, CLIP_ACTIONS)
        if not postprocess:
            a_common = self.to_common(a)
            self.last_a = a; self.last_common = a_common
            leg_target = self.sim.default.copy(); leg_target[:12] = self.sim.default[:12] + self.c.leg_scale * a[:12]
            wheel_vel = np.zeros(16); wheel_vel[12:] = self.c.vel_scale * a[12:]
            return dict(a=a, a_common=a_common, leg_target=leg_target, wheel_vel=wheel_vel)
        # per-expert leg_action_alpha low-pass (stair contract)
        alpha = self.c.leg_action_alpha
        if alpha > 0 and not self.baked_ema:
            a = a.copy(); a[:12] = alpha * a[:12] + (1.0 - alpha) * self.prev_leg
            # NOTE: reference mj_video_clamped_y keeps `last_applied` = action AFTER soft limits
            # (prev_leg updated at the end of this method) -> reference parity.
        cap_eff = self.c.wheel_action_cap
        if getattr(self, "dyn_wheel_cap", None) is not None:
            cap_eff = self.dyn_wheel_cap(self)
        if cap_eff is not None and not self.baked_cap:
            a = a.copy(); a[12:] = np.clip(a[12:], -cap_eff, cap_eff)
        if getattr(self.c, "obs_mode", "342") == "486":
            # training _wheel_req = wheel actions AFTER cap (= final wheel request)
            self.obs.set_wheel_req(self.c.vel_scale * a[12:16])
        loads, *_ = self.sim.contact_scan()
        if self.c.legacy_loads:
            loads = np.zeros(4)
        if self.c.soft_limits is not None:
            a = a.copy()
            sw_th, sw_ca, st_th, st_ca = self.c.soft_limits
            for k in range(4):
                unl = loads[k] < 5.0
                p_th = 1 + 3 * k; p_ca = 2 + 3 * k
                d_th = float(self.sim.default[p_th]); d_ca = float(self.sim.default[p_ca])
                rear = k in (2, 3)   # legs order FL, FR, RL, RR
                if sw_th > 0 or st_th > 0:
                    cap = sw_th if unl else (st_th if st_th > 0 else 99.0)
                    if rear:
                        cap += float(getattr(self.c, "rear_relax_th", 0.0) if unl else getattr(self.c, "rear_relax_th_st", 0.0)) or 0.0
                    a[p_th] = min(a[p_th], (cap - d_th) / self.c.leg_scale[p_th])
                if sw_ca < 0 or st_ca < 0:
                    flo = sw_ca if unl else (st_ca if st_ca < 0 else -99.0)
                    if rear:
                        flo -= float(getattr(self.c, "rear_relax_ca", 0.0) if unl else getattr(self.c, "rear_relax_ca_st", 0.0)) or 0.0
                    a[p_ca] = max(a[p_ca], (flo - d_ca) / self.c.leg_scale[p_ca])
        leg_target = self.sim.default.copy(); leg_target[:12] = self.sim.default[:12] + self.c.leg_scale * a[:12]
        wheel_vel = np.zeros(16); wheel_vel[12:] = self.c.vel_scale * a[12:]
        a_common = self.to_common(a)
        self.prev_leg = a[:12].copy()          # post-soft-limit applied action (reference parity)
        self.last_a = a; self.last_common = a_common
        return dict(a=a, a_common=a_common, leg_target=leg_target, wheel_vel=wheel_vel)

    def to_common(self, a):
        return a * self._fwd()

    def from_common(self, a_c):
        return a_c / self._fwd()

    def _fwd(self):
        # raw-own -> common (deployment) action units: physical target preserving
        return np.concatenate([self.c.leg_scale / LEG_SCALE_FLAT,
                               np.full(4, self.c.vel_scale / 5.0)])

    def commit(self, cmd, act_out):
        self.obs.set_last_action(act_out["a"])
        self.sim.apply_targets(act_out["leg_target"], act_out["wheel_vel"])
        self.sim.step(4)

    def step(self, cmd):
        out = self.act(cmd)
        self.commit(cmd, out)
        return out


def ground_up(x, y, h, tread, n, first):
    if x < first:
        return 0.0
    if x >= first + n * tread:
        return n * h
    return (math.floor((x - first) / tread) + 1) * h



