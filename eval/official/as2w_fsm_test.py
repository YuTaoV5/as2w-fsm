"""AS2-W MuJoCo keyboard FSM controller (rebuilt source).

Layout
------
* one MuJoCo model, native PD; each skill rewrites actuator kp/kd/effort on entry
* 50 Hz policy (dt = 0.02 s); physics substeps derived from the model timestep
* three joint orders (biped policies are gone, kept for reference):
    by-type   = 4x hip, 4x thigh, 4x calf, 4x wheel      (getup)
    by-leg    = FL,FR,RL,RR each hip/thigh/calf, wheels   (flatstep/tricks/backflip)

Keys (type in the terminal, no Enter needed)
-------------------------------------------
  8 FACTORY_STAND   1 GETUP   2 FLATWALK   7 TRICKS   6 BACKFLIP   0 PASSIVE
  W/S forward/back  A/D lateral  Q/E yaw  SPACE stop  R reset
"""
from __future__ import annotations

import argparse
import json
import select
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

# --------------------------------------------------------------------------
CTRL_DT = 0.02

# CANON = model actuator order: FL,FR,RL,RR x hip/thigh/calf, then 4 wheels
STAND = np.array([
    -0.15, 0.60, -1.20, 0.15, 0.60, -1.20,
    -0.15, 0.60, -1.20, 0.15, 0.60, -1.20,
    0.0, 0.0, 0.0, 0.0,
])
FLAT_DEFAULT = STAND.copy()

EFFORT = np.array([60.0, 60.0, 90.0] * 4 + [15.0] * 4)
SPEED = np.array([25.0, 25.0, 16.67] * 4 + [98.47] * 4)
JOINT_LO = np.array([-0.785, -2.0, -2.7677] * 4 + [-1e3] * 4)
JOINT_HI = np.array([0.785, 3.492, -0.8133] * 4 + [1e3] * 4)

# joint name lists (CANON order)
CANON = ([f"{leg}_{j}" for leg in ("FL", "FR", "RL", "RR")
          for j in ("hip", "thigh", "calf")]
         + ["FL_foot", "FR_foot", "RL_foot", "RR_foot"])
# by-leg FL,FR,RL,RR == CANON (identity)
O_BY_LEG_FLFR = list(range(16))
# by-type: 4x hip, 4x thigh, 4x calf, wheels
O_BY_TYPE = ([0, 3, 6, 9] + [1, 4, 7, 10] + [2, 5, 8, 11] + [12, 13, 14, 15])
# by-leg FR,FL,RR,RL (biped policies; unused now)
O_BY_LEG_FRFL = ([3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8] + [13, 12, 15, 14])


def permute(v, order):
    return np.asarray(v)[order]


def unpermute(v, order):
    out = np.empty_like(np.asarray(v, float))
    out[order] = np.asarray(v, float)
    return out


# --------------------------------------------------------------------------
class Sim:
    """MuJoCo wrapper supporting both position actuators and torque motors."""

    def __init__(self, xml, base_z=0.45):
        self.model = m = mujoco.MjModel.from_xml_path(str(xml))
        # official AS2WSim model tweaks: zero wheel damping, disable self-collision
        try:
            for nm in CANON[12:]:
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, nm)
                if jid >= 0:
                    m.dof_damping[int(m.jnt_dofadr[jid])] = 0.0
            gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "ground")
            if gid >= 0:
                for gi in range(m.ngeom):
                    if gi == gid:
                        m.geom_contype[gi] = 1
                        m.geom_conaffinity[gi] = 1
                    else:
                        m.geom_contype[gi] = 2
                        m.geom_conaffinity[gi] = 1
        except Exception:
            pass
        # keep the model's own timestep, derive the number of substeps
        self.decim = max(1, int(round(CTRL_DT / float(m.opt.timestep))))
        self.data = d = mujoco.MjData(m)
        self.base = m.body("base_link").id
        self.qadr = np.array([m.joint(n).qposadr[0] for n in CANON])
        self.vadr = np.array([m.joint(n).dofadr[0] for n in CANON])
        self.act = np.zeros(16, int)
        for i in range(m.nu):
            jid = m.actuator_trnid[i, 0]
            nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, jid)
            self.act[CANON.index(nm)] = i
        self.torque = bool(np.all(m.actuator_biastype
                                  == int(mujoco.mjtBias.mjBIAS_NONE)))
        self.kp16 = np.full(16, 55.0)
        self.kd16 = np.full(16, 2.0)
        self.effort16 = EFFORT.copy()
        self.target = STAND.copy()
        self.base_z = base_z
        mujoco.mj_resetData(m, d)
        d.qpos[2] = base_z
        d.qpos[self.qadr] = STAND
        mujoco.mj_forward(m, d)

    # ---- state
    def q16(self):
        return self.data.qpos[self.qadr].copy()

    def dq16(self):
        return self.data.qvel[self.vadr].copy()

    def base_pos(self):
        return self.data.qpos[:3].copy()

    def gravity_b(self):
        R = self.data.xmat[self.base].reshape(3, 3)
        return R.T @ np.array([0.0, 0.0, -1.0])

    def angvel_b(self):
        # official s2s_common uses the free joint angular velocity directly
        # (NOT mj_objectVelocity local, which differs by the base orientation)
        return self.data.qvel[3:6].copy()

    def upright(self):
        return float(self.gravity_b()[2]) * -1.0

    # ---- gains
    def _write_actuators(self, gain, bias0, bias1, effort):
        g = self.model.actuator_gainprm
        b = self.model.actuator_biasprm
        for i in range(self.model.nu):
            a = int(self.act[i]) if False else i
        for pos, aidx in enumerate(self.act):
            g[aidx, 0] = gain[pos]
            b[aidx, 1] = bias0[pos]
            b[aidx, 2] = bias1[pos]
            self.model.actuator_forcerange[aidx] = (-effort[pos], effort[pos])

    def set_gains(self, kp16, kd16, effort16=None, wheels=4):
        kp = np.asarray(kp16, float)
        kd = np.asarray(kd16, float)
        e = EFFORT if effort16 is None else np.asarray(effort16, float)
        self.kp16, self.kd16, self.effort16 = kp.copy(), kd.copy(), e.copy()
        if self.torque:
            return
        gain = kp.copy()
        if wheels:
            gain[-wheels:] = kd[-wheels:]
        self._write_actuators(gain, -kp, -kd, e)

    def set_damping_only(self, kd16):
        kd = np.asarray(kd16, float)
        self.kp16 = np.zeros(16)
        self.kd16 = kd.copy()
        if self.torque:
            return
        self._write_actuators(kd, np.zeros(16), -kd, EFFORT)

    # ---- stepping
    def _torque(self):
        q = self.q16()
        dq = self.dq16()
        tau = self.kp16 * (self.target - q) - self.kd16 * dq
        tau[12:] = self.kd16[12:] * (self.target[12:] - dq[12:])
        return np.clip(tau, -self.effort16, self.effort16)

    def apply(self, target16):
        self.target = np.asarray(target16, float)
        if not self.torque:
            self.data.ctrl[self.act] = self.target

    def step(self):
        if self.torque:
            for _ in range(self.decim):
                self.data.ctrl[self.act] = self._torque()
                mujoco.mj_step(self.model, self.data)
        else:
            for _ in range(self.decim):
                mujoco.mj_step(self.model, self.data)
        # wheels are unbounded rotating joints: fold the angle so that skills
        # which output "hold current angle" do not turn it into a big velocity
        q = self.data.qpos[self.qadr[12:]]
        over = np.abs(q) > 2.0 * np.pi
        if over.any():
            self.data.qpos[self.qadr[12:]] = np.where(
                over, q - 2.0 * np.pi * np.sign(q), q)

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        d = self.data
        d.qpos[:3] = [0, 0, self.base_z]
        d.qpos[3:7] = [1, 0, 0, 0]
        d.qpos[self.qadr] = STAND
        mujoco.mj_forward(self.model, d)

    def teleport(self, pose, z):
        mujoco.mj_resetData(self.model, self.data)
        d = self.data
        d.qpos[:3] = [0, 0, z]
        d.qpos[3:7] = [1, 0, 0, 0]
        d.qpos[self.qadr] = pose
        mujoco.mj_forward(self.model, d)


# --------------------------------------------------------------------------
class Skill:
    name = "base"
    kp = np.full(16, 55.0)
    kd = np.full(16, 2.0)
    order = O_BY_LEG_FLFR

    def __init__(self, sim, cfg):
        self.sim = sim
        self.cfg = cfg
        self.t = 0.0
        self.last_action = np.zeros(16, np.float32)

    def enter(self):
        self.t = 0.0
        self.last_action[:] = 0.0
        self.sim.set_gains(self.kp, self.kd)

    def step(self, cmd):
        raise NotImplementedError

    def auto_next(self):
        return None

    def status(self):
        return ""


class Passive(Skill):
    name = "PASSIVE"

    def enter(self):
        self.t = 0.0
        self.done = False
        self.sim.set_damping_only(np.array([2.0] * 12 + [0.5] * 4))

    def step(self, cmd):
        self.t += CTRL_DT
        if self.t > 1.2:
            self.done = True
        return self.sim.q16()

    def auto_next(self):
        return "GETUP" if self.done else None


class FixedStand(Skill):
    """Transit state inserted right before entering the next policy.

    Pure PD hold on the official stand pose with high stiffness (the leg weight
    against the hip leaves ~0.06 rad steady-state error at 200/4, which the
    flatstep policy cannot tolerate).
    """
    name = "FIXED_STAND"
    kp = np.array([400.0] * 12 + [0.0] * 4)
    kd = np.array([6.0] * 12 + [4.0] * 4)

    def step(self, cmd):
        self.t += CTRL_DT
        return STAND.copy()

    def auto_next(self):
        return None

    def status(self):
        return "pre-policy settle"


class FactoryStand(Skill):
    name = "FACTORY_STAND"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [4.0] * 4)

    def step(self, cmd):
        self.t += CTRL_DT
        return STAND.copy()

    def status(self):
        return "official stand kp200/kd4"


class GetUp(Skill):
    """righting policy (42/12) -> tidy -> rise -> hold, by-type order."""
    name = "GETUP"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [0.5] * 4)
    order = O_BY_TYPE
    SCALE = 0.35 * 0.42

    def enter(self):
        super().enter()
        self.phase = "righting"
        self.pt = 0.0
        self.prev_out = np.zeros(12, np.float32)
        q = permute(self.sim.q16(), O_BY_TYPE)[:12]
        self.start_q = q.copy()
        self.tidy_end = q.copy()
        self.tidy_end[[i for i in range(12) if i // 4 == 1]] = 1.53
        self.tidy_end[[i for i in range(12) if i // 4 == 2]] = -2.40

    def _obs42(self):
        g = self.sim.gravity_b()
        w = self.sim.angvel_b()
        q = permute(self.sim.q16(), O_BY_TYPE)
        dq = permute(self.sim.dq16(), O_BY_TYPE)
        d = permute(FLAT_DEFAULT, O_BY_TYPE)
        return np.concatenate([w, g, q[:12] - d[:12], dq[:12],
                               self.prev_out]).astype(np.float32)

    def step(self, cmd):
        q_pol = permute(self.sim.q16(), O_BY_TYPE)
        if self.phase == "righting":
            raw = np.clip(self.cfg["policy"](self._obs42()[None, :]), -2.0, 2.0)
            entry = float(np.clip((self.t - 0.22) / 0.50, 0.0, 1.0))
            q12 = q_pol[:12] + self.SCALE * entry * raw
            self.prev_out = raw.astype(np.float32)
            self.t += CTRL_DT
            self.pt += CTRL_DT
            if self.sim.upright() > 0.85 and self.pt > 0.2:
                self.phase, self.pt = "tidy", 0.0
                self.start_q = q_pol[:12].copy()
                self.tidy_end = self.start_q.copy()
                self.tidy_end[4:8] = 1.53
                self.tidy_end[8:12] = -2.40
            out = q_pol.copy()
            out[12:] = 0.0
            out[:12] = np.clip(q12, permute(JOINT_LO, O_BY_TYPE)[:12] + 0.06,
                               permute(JOINT_HI, O_BY_TYPE)[:12] - 0.06)
            return unpermute(out, O_BY_TYPE)

        if self.phase == "tidy":
            self.pt += CTRL_DT
            ph = min(1.0, self.pt / 0.5)
            ph = ph * ph * (3 - 2 * ph)
            q12 = self.start_q + ph * (self.tidy_end - self.start_q)
            if ph >= 1.0:
                self.phase, self.pt = "rise", 0.0
                self.start_q = q12.copy()
            out = q_pol.copy()
            out[12:] = 0.0
            out[:12] = q12
            return unpermute(out, O_BY_TYPE)

        if self.phase == "rise":
            self.pt += CTRL_DT
            ph = min(1.0, self.pt / 1.0)
            ph = ph * ph * (3 - 2 * ph)
            stand12 = permute(STAND, O_BY_TYPE)[:12]
            q12 = self.start_q + ph * (stand12 - self.start_q)
            if ph >= 1.0:
                self.phase, self.pt = "hold", 0.0
            out = q_pol.copy()
            out[12:] = 0.0
            out[:12] = q12
            return unpermute(out, O_BY_TYPE)

        self.pt += CTRL_DT
        if self.pt > 0.5:
            self.phase = "done"
        return STAND

    def auto_next(self):
        return "FACTORY_STAND" if self.phase == "done" else None

    def status(self):
        return self.phase


class FlatWalk(Skill):
    name = "FLATWALK"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [1.0] * 4)
    order = O_BY_LEG_FLFR
    SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)

    def _obs57(self, cmd):
        w = self.sim.angvel_b() * 0.25
        g = self.sim.gravity_b()
        q = permute(self.sim.q16(), O_BY_LEG_FLFR)
        dq = permute(self.sim.dq16(), O_BY_LEG_FLFR) * 0.05
        d = permute(FLAT_DEFAULT, O_BY_LEG_FLFR)
        qrel = q - d
        qrel[12:] = 0.0
        return np.concatenate([w, g, cmd, qrel[:12], np.zeros(4), dq,
                               self.last_action]).astype(np.float32)

    def step(self, cmd):
        raw = np.clip(self.cfg["policy"](self._obs57(cmd)[None, :]), -100, 100)
        self.last_action = raw.astype(np.float32)
        target = FLAT_DEFAULT + raw * self.SCALE
        target[12:] = np.clip(target[12:], -98.47, 98.47)
        return target

    def status(self):
        return "57/16 kp55/2 wheelkd1"


# --------------------------------------------------------------------------
# tricks: tapes ported from the tricks package tree/simulation/demo.py
ANCHORS = np.array([[.212, .114, .094], [.212, -.114, .094],
                    [-.212, .114, .094], [-.212, -.114, .094]])
HIP_ORIGINS = np.array([[.2119, .06, 0.], [.2119, -.06, 0.],
                        [-.2119, .06, 0.], [-.2119, -.06, 0.]])
HIP_OFFSETS = np.array([.1054, -.1054, .1054, -.1054])
LINK_LENGTH = .212


def _pose(front, rear=None, hips=(-.15, .15, -.15, .15)):
    if rear is None:
        rear = front
    return np.column_stack((hips, [front[0]] * 2 + [rear[0]] * 2,
                            [front[1]] * 2 + [rear[1]] * 2, np.zeros(4)))


def _smooth(start, end, phase):
    phase = np.clip(phase, 0., 1.)
    return start + phase ** 2 * (3. - 2. * phase) * (end - start)


def _rot_xyz(rpy_deg):
    r, p, y = np.radians(rpy_deg)
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _body_pose(xyz, rpy, anchors=ANCHORS):
    R = _rot_xyz(rpy)
    x, y, z = (R.T @ (anchors - np.asarray(xyz, float)).T - HIP_ORIGINS.T)
    reach = np.sqrt(np.maximum(y * y + z * z - HIP_OFFSETS ** 2, .003 ** 2))
    hip = np.arctan2(y, -z) - np.arctan2(HIP_OFFSETS, reach)
    length = np.hypot(x, reach)
    calf = -2. * np.arccos(np.clip(length / (2. * LINK_LENGTH), .196, .912))
    thigh = np.arctan2(-x, reach) - .5 * calf
    return np.column_stack((hip, thigh, calf, np.zeros(4)))


def _seated():
    return _body_pose([-.09, 0., .343], [0., -34., 0.])


def sit_target(t):
    enter = _smooth(STAND[:12].reshape(4, 3) if False else canon_to_perleg(STAND),
                    _seated(), (t - .20) / 1.18)
    return _smooth(enter, canon_to_perleg(STAND), (t - 2.70) / 1.15)


def shake_target(t):
    anchors = ANCHORS.copy()
    anchors[:, 1] += [-.0094, 0., .0766, -.0766]
    tripod = _body_pose([-.0370, .0988, .3953], [-12.51, -29.17, 0.], anchors)
    shifted = _smooth(canon_to_perleg(STAND), tripod, (t - .20) / 1.15)
    paw = _smooth(0., 1., (t - 1.55) / .40) - _smooth(0., 1., (t - 3.08) / .45)
    wave = .16 * np.sin(2. * np.pi * (t - 1.97) / .44)
    shifted[1] = _smooth(shifted[1], np.array([.0504, -.30 + wave, -2.4694, 0.]), paw)
    stand = _smooth(shifted, canon_to_perleg(STAND), (t - 3.66) / 1.15)
    center = _smooth(0., 1., (t - 4.86) / .22) - _smooth(0., 1., (t - 5.85) / .22)
    stand[:, 0] += center * np.array([.18, -.18, .18, -.18])
    return stand


def twist_target(t):
    local = t - .32
    amount = _smooth(0., 1., local / .38) - _smooth(0., 1., (local - 2.72) / .38)
    turn = amount * np.sin(2. * np.pi * local / 1.18)
    target = _body_pose([0., -.022 * turn, .431], [6. * turn, 0., 17. * turn])
    return _smooth(canon_to_perleg(STAND), target, amount)


def jump_target(t):
    crouch = _pose((1.28096, -2.15471), (1.36155, -2.15471), (-.04, .04, -.04, .04))
    extend = _pose((.85, -.88), (.56155, -.84052), (-.04, .04, -.04, .04))
    tuck = _pose((.71881, -1.67), (.96119, -1.67), (-.28121, .28121, -.28121, .28121))
    target = _smooth(canon_to_perleg(STAND), crouch, (t - .2) / .36)
    target[:2] = _smooth(target[:2], extend[:2], (t - .66082) / .08492)
    target[2:] = _smooth(target[2:], extend[2:], (t - .69918) / .08492)
    target = _smooth(target, tuck, (t - .79318) / .095)
    target = _smooth(target, canon_to_perleg(STAND), (t - .96318) / .32)
    target[:, 3] = -4.683 * (_smooth(0., 1., (t - .62) / .10)
                             - _smooth(0., 1., (t - 1.02) / .12))
    return target


TRICK_TAPES = {"sit": (sit_target, 4.0), "shake": (shake_target, 6.2),
               "twist": (twist_target, 3.6), "jump": (jump_target, 1.5)}


def perleg_to_canon(t):
    """(4,4) rows FL,FR,RL,RR cols hip/thigh/calf/foot -> CANON (legs then wheels)."""
    t = np.asarray(t, float).reshape(4, 4)
    return np.concatenate([t[:, :3].reshape(-1), t[:, 3]])


def canon_to_perleg(v):
    v = np.asarray(v, float)
    out = np.zeros((4, 4))
    out[:, :3] = v[:12].reshape(4, 3)
    out[:, 3] = v[12:]
    return out


class Tricks(Skill):
    name = "TRICKS"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [1.0] * 4)

    def enter(self):
        super().enter()
        self.which = self.cfg.get("trick", "sit")
        self.done = False

    def duration(self):
        return TRICK_TAPES[self.which][1]

    def step(self, cmd):
        fn, dur = TRICK_TAPES[self.which]
        self.t += CTRL_DT
        if self.t >= dur:
            self.done = True
        target = fn(self.t).reshape(-1)
        return perleg_to_canon(target)

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return f"{self.which} {self.t:.1f}/{self.duration()}s"


# --------------------------------------------------------------------------
class Backflip(Skill):
    name = "BACKFLIP"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [2.0] * 4)
    HIP_S, LEG_S, WHEEL_S = 0.125, 0.25, 5.0

    def enter(self):
        super().enter()
        ref = np.load(self.cfg["backflip_ref"])
        self.ref = np.asarray(ref["targets"], float)
        self.done = False

    def step(self, cmd):
        self.t += CTRL_DT
        idx = min(int(self.t / CTRL_DT), len(self.ref) - 1)
        target = self.ref[idx].copy()
        self.done = self.t >= len(self.ref) * CTRL_DT + 1.0
        return target

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return f"flip {self.t:.1f}s"


# --------------------------------------------------------------------------
class FSM:
    def __init__(self, sim, skills, start="FACTORY_STAND"):
        self.sim = sim
        self.skills = skills
        self.name = start
        self.cmd = np.zeros(3)
        self.accel = np.array([0.4, 1.5, 3.0])
        self.decel = np.array([0.4, 1.5, 3.0])
        self.kp_cur = skills[start].kp
        self.kd_cur = skills[start].kd
        self.kp_from = self.kp_cur
        self.kd_from = self.kd_cur
        self.entry_q = STAND.copy()
        self.blend_s = 0.0
        self.blend_t = 0.0
        self.zero_t = 0.0
        self.fall_t = 0.0
        self.state_t = 0.0
        self.pending = None
        self.getup_cool = 0.0
        self.switch(start)

    # -- helpers
    def _reset_legs_to_stand(self):
        """Write legs+wheels back to the official pose (body untouched)."""
        sim = self.sim
        sim.data.qpos[sim.qadr[:12]] = STAND[:12]
        sim.data.qvel[sim.vadr[:12]] = 0.0
        sim.data.qpos[sim.qadr[12:]] = 0.0
        sim.data.qvel[sim.vadr[12:]] = 0.0
        mujoco.mj_forward(sim.model, sim.data)

    def switch(self, name, blend=None, _direct=False):
        # debounce repeated key presses
        if name == self.name and self.state_t < 0.5:
            return
        # every policy entry goes through FIXED_STAND first (settle + pose reset)
        if (not _direct and name == "FLATWALK" and self.name != "FLATWALK"):
            self.switch("FIXED_STAND")
            self.pending = "FLATWALK"
            return
        self.pending = None
        if blend is None:
            blend = (3.0 if name == "FACTORY_STAND"
                     else 1.5 if name in ("FLATWALK", "BIPED_LAND") else 0.8)
        sk = self.skills[name]
        if name == "FIXED_STAND":
            self._reset_legs_to_stand()
            blend = 0.0
        self.kp_from = np.asarray(self.kp_cur, float).copy()
        self.kd_from = np.asarray(self.kd_cur, float).copy()
        self.entry_q = self.sim.q16().copy()
        self.blend_s = float(blend)
        self.blend_t = 0.0
        sk.enter()
        self.name = name
        self.state_t = 0.0
        self.cmd[:] = 0.0
        self.sim.clear_solver() if hasattr(self.sim, "clear_solver") else None

    def _blend(self, out):
        if self.blend_s <= 0 or self.blend_t >= self.blend_s:
            return out
        a = min(1.0, self.blend_t / self.blend_s)
        a = a * a * (3 - 2 * a)
        sk = self.skills[self.name]
        self.kp_cur = self.kp_from + a * (sk.kp - self.kp_from)
        self.kd_cur = self.kd_from + a * (sk.kd - self.kd_from)
        self.sim.set_gains(self.kp_cur, self.kd_cur)
        self.blend_t += CTRL_DT
        return self.entry_q + a * (np.asarray(out) - self.entry_q)

    def shape(self, target):
        target = np.asarray(target, float).copy()
        # measured safe envelope: vx -0.3..+0.35, vy +-0.3, wz +-0.6
        target[0] = float(np.clip(target[0], -0.3, 0.35))
        target[1] = float(np.clip(target[1], -0.3, 0.3))
        target[2] = float(np.clip(target[2], -0.6, 0.6))
        # direction reversal must pass through zero
        if target[0] * self.cmd[0] < 0 and abs(self.cmd[0]) > 0.02:
            target[0] = 0.0
        accel = np.where(np.abs(target) > np.abs(self.cmd), self.accel, self.decel)
        step = accel * CTRL_DT
        self.cmd += np.clip(target - self.cmd, -step, step)
        self.cmd[np.abs(self.cmd) < 0.008] = 0.0
        return self.cmd

    def step(self, target_cmd):
        self.state_t += CTRL_DT
        self.getup_cool = max(0.0, self.getup_cool - CTRL_DT)
        cmd = self.shape(target_cmd)
        # a pending policy only starts once a non-zero command arrives
        if self.pending and self.state_t >= 1.5:
            if self.pending != "FLATWALK" or float(np.abs(cmd).max()) > 0.01:
                want, self.pending = self.pending, None
                self.switch(want, _direct=True)
        sk = self.skills[self.name]
        out = sk.step(cmd)
        out = self._blend(out)
        # fall guard
        if self.name not in ("PASSIVE", "GETUP", "BACKFLIP"):
            if float(self.sim.upright()) < 0.45:
                self.fall_t += CTRL_DT
            else:
                self.fall_t = 0.0
            if self.fall_t > 0.4:
                self.fall_t = 0.0
                print("[guard] fall detected -> PASSIVE", flush=True)
                self.switch("PASSIVE", blend=0.0)
                out = self.skills[self.name].step(cmd)
        nxt = self.skills[self.name].auto_next()
        # zero command while walking -> official stand (requirement)
        if nxt is None and self.name == "FLATWALK":
            if self.state_t < 0.3:
                self.zero_t = 0.0
            elif float(np.abs(cmd).max()) < 0.01:
                self.zero_t += CTRL_DT
            else:
                self.zero_t = 0.0
            if self.zero_t > 0.1:
                nxt = "FACTORY_STAND"
        if nxt:
            self.switch(nxt)
            out = self.skills[self.name].step(cmd)
        return out


# --------------------------------------------------------------------------
def load_policy(path):
    import os
    for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
              "NUMEXPR_NUM_THREADS", "ORT_NUM_THREADS"):
        os.environ.setdefault(k, "1")
    import onnxruntime as ort
    so = ort.SessionOptions()
    so.intra_op_num_threads = 1
    so.inter_op_num_threads = 1
    so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    sess = ort.InferenceSession(str(path), sess_options=so,
                                providers=["CPUExecutionProvider"])
    ins = [i.name for i in sess.get_inputs()]

    def run(x):
        if isinstance(x, dict):
            return sess.run(None, x)[0][0]
        return sess.run(None, {ins[0]: np.asarray(x, np.float32)})[0][0]
    run.inputs = ins
    return run


def build(args):
    root = Path(args.root)
    model = getattr(args, "model", "as2w_scene.xml")
    sim = Sim(root / model)
    cfg = {"auto_glide": not args.no_auto_glide, "trick": args.trick,
           "root": str(root),
           "backflip_ref": str(root / "backflip-reference.npz")}

    def pol(name):
        return load_policy(root / "policies" / f"{name}.onnx")

    def mk(cls, name):
        return cls(sim, dict(cfg, policy=pol(name)))

    skills = {
        "PASSIVE": Passive(sim, cfg),
        "FACTORY_STAND": FactoryStand(sim, cfg),
        "FIXED_STAND": FixedStand(sim, cfg),
        "GETUP": mk(GetUp, "getup"),
        "FLATWALK": mk(FlatWalk, "flatstep"),
        "TRICKS": Tricks(sim, cfg),
        "BACKFLIP": Backflip(sim, cfg),
    }
    return sim, skills


def main():
    ap = argparse.ArgumentParser(description="AS2-W MuJoCo keyboard FSM")
    ap.add_argument("--root", default=str(Path(__file__).resolve().parent))
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--script", default="")
    ap.add_argument("--no-auto-glide", action="store_true")
    ap.add_argument("--trick", default="sit")
    ap.add_argument("--model", default="as2w_scene.xml")
    ap.add_argument("--cmd", default="0,0,0")
    args = ap.parse_args()

    sim, skills = build(args)
    fsm = FSM(sim, skills, "FACTORY_STAND")
    cmd = np.array([float(x) for x in args.cmd.split(",")])

    if args.headless:
        plan = []
        for part in args.script.split(","):
            if part.strip():
                n, d = part.split(":")
                plan.append((n.strip(), float(d)))
        out = []
        for name, dur in plan:
            fsm.switch(name)
            for _ in range(int(round(dur / CTRL_DT))):
                fsm.sim.apply(fsm.step(cmd))
                fsm.sim.step()
            st = skills[fsm.name]
            row = {"state": name, "z": round(float(fsm.sim.base_pos()[2]), 4),
                   "upright": round(float(fsm.sim.upright()), 4),
                   "status": st.status()}
            print("[smoke]", json.dumps(row, ensure_ascii=False), flush=True)
            out.append(row)
        print(json.dumps(out, ensure_ascii=False))
        return

    import mujoco.viewer as viewer

    state_keys = {"0": "PASSIVE", "1": "GETUP", "2": "FLATWALK",
                  "6": "BACKFLIP", "7": "TRICKS", "8": "FACTORY_STAND"}
    v = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
    last_move = [0.0]
    req = {"state": None, "reset": False}

    def apply_key(ch):
        ch = ch.lower()
        if ch in state_keys:
            req["state"] = state_keys[ch]
        elif ch == " ":
            v.update(vx=0.0, vy=0.0, wz=0.0)
        elif ch == "w":
            v["vx"] = 0.3; last_move[0] = time.time()
        elif ch == "s":
            v["vx"] = -0.3; last_move[0] = time.time()
        elif ch == "a":
            v["vy"] = 0.2; last_move[0] = time.time()
        elif ch == "d":
            v["vy"] = -0.2; last_move[0] = time.time()
        elif ch == "q":
            v["wz"] = 0.3; last_move[0] = time.time()
        elif ch == "e":
            v["wz"] = -0.3; last_move[0] = time.time()
        elif ch == "r":
            req["reset"] = True

    def key_cb(key):
        try:
            apply_key(chr(key))
        except Exception:
            pass

    stop_evt = threading.Event()

    def stdin_loop():
        try:
            import termios
            import tty as _tty
            fd = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            try:
                _tty.setcbreak(fd)
                while not stop_evt.is_set():
                    r, _, _ = select.select([sys.stdin], [], [], 0.1)
                    if not r:
                        continue
                    ch = sys.stdin.read(1)
                    if ch:
                        apply_key(ch)
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
        except Exception:
            pass

    if sys.stdin.isatty():
        threading.Thread(target=stdin_loop, daemon=True).start()

    win = viewer.launch_passive(fsm.sim.model, fsm.sim.data, key_callback=key_cb)
    print("[keys] 8=stand 1=getup 2=walk 7=tricks 6=backflip 0=passive "
          "W/S A/D Q/E space=stop R=reset", flush=True)
    if sys.stdin.isatty():
        print("[keys] type in THIS terminal (no Enter); the viewer window steals WASD",
              flush=True)
    print(f"[keys] state {fsm.name}", flush=True)
    try:
        while win.is_running():
            t0 = time.time()
            if req["reset"]:
                req["reset"] = False
                fsm.sim.reset()
                print("[key] reset", flush=True)
            if req["state"]:
                want, req["state"] = req["state"], None
                fsm.switch(want)
                print(f"[key] -> {want} (now {fsm.name})", flush=True)
            if time.time() - last_move[0] > 0.35:
                v.update(vx=0.0, vy=0.0, wz=0.0)
            c = np.array([v["vx"], v["vy"], v["wz"]])
            fsm.sim.apply(fsm.step(c))
            fsm.sim.step()
            win.sync()
            dt = time.time() - t0
            if dt < CTRL_DT:
                time.sleep(CTRL_DT - dt)
    finally:
        stop_evt.set()
        try:
            win.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
