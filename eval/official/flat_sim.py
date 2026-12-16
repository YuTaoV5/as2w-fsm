"""Official AS2WSim extracted from hs_lib.py (torch-free)."""
from __future__ import annotations

from pathlib import Path

import numpy as np

import s2s_common as C

MJ_XML = Path(__file__).resolve().parent.parent / "flat" / "as2w_flat.xml"


class AS2WSim:
    def __init__(self, xml: Path | str = MJ_XML, friction_scale: float = 1.0,
                 zero_wheel_damping: bool = True, disable_self_collision: bool = True):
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
        self.off = 0.0

    def reset(self, seed: int | None = None, q_scale=None, z_off: float = 0.0,
              settle_steps: int = 0, settle_q=None):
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
        out = {l: 0.0 for l in C.LEGS}
        for ci in range(self.data.ncon):
            con = self.data.contact[ci]
            f6 = np.zeros(6)
            self.mj.mj_contactForce(self.model, self.data, ci, f6)
            nrm = abs(float(f6[0]))
            for l in C.LEGS:
                gid = self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_BODY, f"{l}_foot")
                if int(self.model.geom_bodyid[con.geom1]) == gid or \
                   int(self.model.geom_bodyid[con.geom2]) == gid:
                    out[l] += nrm
        return out

    def step_targets(self, q_tgt12, dq_tgt4):
        for _ in range(self.substeps):
            d = self.data
            qc = np.array([d.qpos[self.qadrs[C.ALL2MJ[i]]] for i in range(16)])
            dqc = np.array([d.qvel[self.dadrs[C.ALL2MJ[i]]] for i in range(16)])
            tau = C.pd_torque(qc[:12], dqc[:12], np.asarray(q_tgt12, float),
                              dqc[12:16], np.asarray(dq_tgt4, float))
            for i in range(16):
                d.ctrl[self.act_ids[C.ALL2MJ[i]]] = tau[i]
            self.mj.mj_step(self.model, self.data)
