"""Shared plumbing for the AS2-W high-speed start/stop + lateral work.

Single source of truth for the deployment chain so that A (baseline), B (control
layer) and C (retraining) are measured through *the same* observation builder,
action decoder and PD, exactly as the release's reproduce/s2s_common.py defines it.

Layout of the chain (matches release/reproduce/s2s_common.py):

    q,dq,ang_b,grav_b,cmd,prev_action --build_obs--> 57
    57 --policy--> 16 raw   (prep/bank blended by elapsed)
    16 --decode_action--> q_tgt[12], dq_tgt[4]
    q_tgt,dq_tgt --pd_torque--> tau[16] -> MuJoCo ctrl

No magic numbers here: every constant is imported from the release.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(r"X:\Items\as2w-ultra")
WORK = ROOT / "_workbench-temp" / "bank-hs-20261129"
RELEASE = WORK / "release"                                    # release, copied to an ASCII path
# (the extracted tree lives under a CJK directory; torch's C++ fopen cannot open it)
MJ_XML = WORK / "mj_assets" / "as2w_flat.xml"
OUT = WORK / "out"

sys.path.insert(0, str(RELEASE / "reproduce"))
sys.path.insert(0, str(RELEASE))
import s2s_common as C  # noqa: E402

torch.set_num_threads(1)


# --------------------------------------------------------------------------- #
# release policy (prep / bank blend, same as controller.BankingPolicy)
# --------------------------------------------------------------------------- #
def smoothstep(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


class ReleasePolicy:
    """prep.torchscript / bank_5900.torchscript with the release's 1.0-1.5 s blend."""

    def __init__(self, policy_dir: Path | None = None):
        d = Path(policy_dir) if policy_dir else RELEASE / "policy"
        self.prep = torch.jit.load(str(d / "prep.torchscript"), map_location="cpu").eval()
        self.bank = torch.jit.load(str(d / "bank_5900.torchscript"), map_location="cpu").eval()
        for m in (self.prep, self.bank):
            for p in m.parameters():
                p.requires_grad_(False)

    @torch.inference_mode()
    def __call__(self, obs57: np.ndarray, elapsed: float):
        x = torch.from_numpy(np.asarray(obs57, dtype=np.float32)).unsqueeze(0)
        a = smoothstep((elapsed - 1.0) / 0.50)
        if a <= 0.0:
            out = self.prep(x)
        elif a >= 1.0:
            out = self.bank(x)
        else:
            out = torch.lerp(self.prep(x), self.bank(x), a)
        return out.squeeze(0).numpy().astype(np.float64), a


# --------------------------------------------------------------------------- #
# MuJoCo side
# --------------------------------------------------------------------------- #
class AS2WSim:
    """26 kg AS2-W flat model, 2*R actuator-free (torque) interface, 200 Hz physics.

    Mirrors release/reproduce/mujoco_collect.py: wheel joint damping 0, robot
    self-collision off, initial state BASE_WORLD_Z + deterministic q_scale.
    """

    def __init__(self, xml: Path | str = MJ_XML, friction_scale: float = 1.0,
                 zero_wheel_damping: bool = True, disable_self_collision: bool = True,
                 contact_friction_scale: bool = True):
        import mujoco
        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(xml))
        self.model.geom_friction[:, 0] *= friction_scale
        if zero_wheel_damping:
            for n in C.MJ_JOINT_NAMES:
                if n.endswith("_foot"):
                    jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
                    self.model.dof_damping[int(self.model.jnt_dofadr[jid])] = 0.0
        if disable_self_collision:
            gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ground")
            for gi in range(self.model.ngeom):
                if gi == gid:
                    self.model.geom_contype[gi] = 1
                    self.model.geom_conaffinity[gi] = 1
                else:
                    self.model.geom_contype[gi] = 2
                    self.model.geom_conaffinity[gi] = 1
        self.data = mujoco.MjData(self.model)
        self.sim_dt = float(self.model.opt.timestep)
        self.substeps = int(round(C.POLICY_DT / self.sim_dt))
        assert abs(self.substeps * self.sim_dt - C.POLICY_DT) < 1e-9

        self.base_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.qadrs, self.dadrs, self.act_ids = [], [], []
        for n in C.MJ_JOINT_NAMES:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
            self.qadrs.append(int(self.model.jnt_qposadr[jid]))
            self.dadrs.append(int(self.model.jnt_dofadr[jid]))
            self.act_ids.append(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n))
        self.wheel_geoms = {l: [] for l in C.LEGS}
        for gi in range(self.model.ngeom):
            bid = self.model.geom_bodyid[gi]
            for l in C.LEGS:
                if bid == mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"{l}_foot"):
                    self.wheel_geoms[l].append(gi)
        self.off = 0.0

    # ---- state ---------------------------------------------------------- #
    def reset(self, seed: int | None = None, q_scale: np.ndarray | None = None,
              z_off: float = 0.0, settle_steps: int = 0, settle_q=None):
        mj = self.mj
        if q_scale is None:
            pert = C.initial_perturb(seed if seed is not None else 0)
            q_scale = pert["q_scale"]
            z_off = float(pert["z_off"])
        mj.mj_resetData(self.model, self.data)
        for i, n in enumerate(C.ALL_JOINT_NAMES):
            self.data.qpos[self.qadrs[C.ALL2MJ[i]]] = C.DEFAULT_Q[n] * float(q_scale[i])
        self.data.qpos[0:3] = (0.0, 0.0, 0.0)
        self.data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
        mj.mj_forward(self.model, self.data)
        self.off = float(self.data.xpos[self.base_bid][2])
        self.data.qpos[2] = C.BASE_WORLD_Z + z_off - self.off
        self.data.qvel[:] = 0.0
        mj.mj_forward(self.model, self.data)
        if settle_steps:
            q = C.DEFAULT_Q_ARR[:12] if settle_q is None else settle_q
            for _ in range(int(settle_steps)):
                self.step_targets(q, np.zeros(4))

    def read(self):
        d = self.data
        q = np.array([d.qpos[self.qadrs[C.ALL2MJ[i]]] for i in range(16)])
        dq = np.array([d.qvel[self.dadrs[C.ALL2MJ[i]]] for i in range(16)])
        quat = np.array([d.qpos[3], d.qpos[4], d.qpos[5], d.qpos[6]])
        R = C.R_from_quat_wxyz(quat)
        ang_b = np.asarray(d.qvel[3:6]).copy()
        lin_b = R.T @ np.asarray(d.qvel[0:3])
        grav_b = -R.T @ np.array([0.0, 0.0, 1.0])
        pos = np.array([d.qpos[0], d.qpos[1], d.qpos[2] + self.off])
        return q, dq, ang_b, grav_b, lin_b, quat, pos

    def wheel_forces(self):
        """Per-wheel normal force (N, sum of contact normal components)."""
        out = {l: 0.0 for l in C.LEGS}
        for ci in range(self.data.ncon):
            con = self.data.contact[ci]
            f6 = np.zeros(6)
            self.mj.mj_contactForce(self.model, self.data, ci, f6)
            nrm = abs(float(f6[0]))
            for l, gees in self.wheel_geoms.items():
                if int(con.geom1) in gees or int(con.geom2) in gees:
                    out[l] += nrm
        return out

    def wheel_heights(self):
        """Per-wheel centre height above the ground plane (m).

        Independent of contact counting: a lifted wheel is unambiguous here.
        Contact requires centre_z <= WHEEL_R (0.086 m), so > 0.095 m is airborne.
        """
        out = []
        for l in C.LEGS:
            bid = self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_BODY, f"{l}_foot")
            out.append(float(self.data.xpos[bid][2]))
        return out

    def step_substeps(self, q_tgt12, dq_tgt4, n):
        """Run `n` physics substeps with one held target pair."""
        for _ in range(int(n)):
            d = self.data
            qc = np.array([d.qpos[self.qadrs[C.ALL2MJ[i]]] for i in range(16)])
            dqc = np.array([d.qvel[self.dadrs[C.ALL2MJ[i]]] for i in range(16)])
            tau = C.pd_torque(qc[:12], dqc[:12], np.asarray(q_tgt12, float),
                              dqc[12:16], np.asarray(dq_tgt4, float))
            for i in range(16):
                d.ctrl[self.act_ids[C.ALL2MJ[i]]] = tau[i]
            self.mj.mj_step(self.model, self.data)

    def step_targets(self, q_tgt12, dq_tgt4, trace=None, trace_every: int = 1, interp_from=None):
        """Run one 20 ms policy period with the release PD; optionally trace.

        interp_from: optional (q_tgt12, dq_tgt4) to ramp from across the period.
        The release path holds the target for the whole 20 ms (zero-order hold),
        which is exactly what makes the 50 Hz comb in the torque; passing the
        previous target here instead gives a linear interpolation.
        """
        for s in range(self.substeps):
            if interp_from is None:
                q_t, dq_t = q_tgt12, dq_tgt4
            else:
                a = (s + 1) / self.substeps
                q_t = (1.0 - a) * np.asarray(interp_from[0], float) + a * np.asarray(q_tgt12, float)
                dq_t = (1.0 - a) * np.asarray(interp_from[1], float) + a * np.asarray(dq_tgt4, float)
            d = self.data
            qc = np.array([d.qpos[self.qadrs[C.ALL2MJ[i]]] for i in range(16)])
            dqc = np.array([d.qvel[self.dadrs[C.ALL2MJ[i]]] for i in range(16)])
            tau = C.pd_torque(qc[:12], dqc[:12], q_t, dqc[12:16], dq_t)
            for i in range(16):
                d.ctrl[self.act_ids[C.ALL2MJ[i]]] = tau[i]
            if trace is not None and (s % trace_every == 0):
                trace.append(tau.copy())
            self.mj.mj_step(self.model, self.data)


# --------------------------------------------------------------------------- #
# metrics
# --------------------------------------------------------------------------- #
def band_rms(x, axis=0):
    x = np.asarray(x, float)
    return float(np.sqrt(np.mean(np.square(x - x.mean(axis=axis)))))


def peak_freq(sig, fs):
    """Dominant frequency (Hz) and its amplitude share of a 1-D signal."""
    sig = np.asarray(sig, float)
    sig = sig - sig.mean()
    if sig.size < 8:
        return 0.0, 0.0
    w = np.hanning(sig.size)
    spec = np.abs(np.fft.rfft(sig * w))
    freqs = np.fft.rfftfreq(sig.size, 1.0 / fs)
    if spec.size < 2:
        return 0.0, 0.0
    k = int(np.argmax(spec[1:]) + 1)
    return float(freqs[k]), float(spec[k] / (spec[1:].sum() + 1e-12))


def tracked_velocity(lin, target):
    """ratio of achieved to commanded speed in the commanded direction."""
    v = np.asarray(lin, float)
    t = np.asarray(target, float)
    n = np.linalg.norm(t[:2])
    if n < 1e-9:
        return 0.0
    return float(v[:2] @ t[:2] / (n * n))
