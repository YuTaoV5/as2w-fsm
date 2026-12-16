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
  Speed envelope = v398 capability (no extra caps): vx +1.2 / -0.8, vy ±0.4, wz ±0.8;
  keys / full stick = max; mouse drag rotates view.
  Default follow camera looks toward the lab stairs (y=-3, robot's right at spawn).
  Gamepad (PS5 DualSense, auto-detected; --no-gamepad / --gamepad-dev PATH):
  left stick = vx/vy (full deflection = capability: fwd 1.2 / rev 0.8 / vy ±0.4),
  right stick = wz (full ±0.8), L2 fine (x0.4);
  X stop, O stand, Triangle getup, Square walk, L1 sideflip, R1 backflip,
  D-pad: up jump/down sit/left twist/right shake, Select passive, Start reset,
  PS stop.  L3 = AnyMotion list; R3 = replay last AnyMotion.
  R2 (hold) = AnyMotion combos: R2+□△○×L1R1 direct (6 picks), R2+←/→ prev/next,
  R2+↑/↓ family prev/next, R2+R3 repeat, R2+L3 list.  L2 (hold) = fine speed;
  L2+R3 = AnyMotion loop on/off, L2+L3 = list.  (--gamepad-test SECS: monitor only)
Single unified world map: flat/as2w_scene.xml — flat/obstacle playground + lab
4-step stairs (17/15/15/13 cm + platform + 3 m ramp) + extra stair flights
(6/12/18->24 cm, 8/16/24->32 cm, small 10 cm stone steps) + gravel road
(碎石子路) + 4 conical ramps (圆锥斜坡).  No map/scene switching.
Default model: flat/as2w_scene_any.xml = the same world map + our Y23 robot + the
official AnyMotion mjlab robot (`robot/*`); AnyMotion clips play IN this world in
the SAME viewer (see class AnyMotionWorld; queue/loop/repeat; --model
flat/as2w_scene.xml falls back to the world-only map with AnyMotion disabled).
Flat policy: Y23 v449 (AS2W-v449-L28-D6 soft-gate, v449.onnx; --flat-policy v449|v448|v447|v446|v441|v439|v398|y22|y21|old).
Mode switching (flat/stairs/slope/obstacle) is automatic inside the graph.
v441..v448 run the raw graph (no heading assist, per package actual_runtime_flags);
--heading-assist enables the graph-external heading hold (legacy/optional).
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import select
import struct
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
        # a combined model (flat/as2w_scene_any.xml) also contains the official
        # AnyMotion robot (bodies/geoms named `robot/*`, 16 extra actuators).  It is
        # controlled separately by the AnyMotion player, so all the FSM-side model
        # tweaks below must only touch OUR robot + terrain and leave `robot/*` alone.
        official = set()
        for bi in range(m.nbody):
            bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, bi) or ""
            if bn.startswith("robot/"):
                official.add(bi)
        self.official_bodies = official
        # official AS2WSim model tweaks: zero wheel damping; collision masks so
        # that ALL terrain (ground/sand/mud/obstacles/slopes/stairs/walls) is
        # solid for the robot, while robot self-collision (leg-leg) stays off
        # (matches the training/env contract) and wheels may touch the legs.
        #   bits: 1 = terrain, 2 = robot links, 4 = wheels
        try:
            for nm in CANON[12:]:
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, nm)
                if jid >= 0:
                    m.dof_damping[int(m.jnt_dofadr[jid])] = 0.0
            robot_bodies = {int(m.body("base_link").id)}
            for nm in CANON:
                bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)
                if bid >= 0:
                    robot_bodies.add(int(bid))
            wheel_bodies = {int(m.body(nm).id) for nm in CANON[12:]}
            orig_c = m.geom_contype.copy()
            orig_a = m.geom_conaffinity.copy()
            vis_only = (orig_c == 0) & (orig_a == 0)
            for gi in range(m.ngeom):
                if vis_only[gi]:
                    continue                       # explicit visual-only geom
                b = int(m.geom_bodyid[gi])
                if b in official:
                    continue                       # official AnyMotion robot: keep its own masks
                if b in wheel_bodies:
                    m.geom_contype[gi] = 4
                    m.geom_conaffinity[gi] = 1 | 2      # terrain + links
                elif b in robot_bodies:
                    m.geom_contype[gi] = 2
                    m.geom_conaffinity[gi] = 1 | 4      # terrain + wheels
                else:
                    m.geom_contype[gi] = 1
                    m.geom_conaffinity[gi] = 1 | 2 | 4  # robot + terrain
            # stiffer contacts where the scene left MuJoCo's soft defaults.
            # During AnyMotion clips these are restored to the original (0.02, 1.0)
            # so the official robot sees the same terrain contact stiffness as in the
            # official scene; afterwards they go back to (0.007, 1.0).
            self.solref_changed = []
            for gi in range(m.ngeom):
                if int(m.geom_bodyid[gi]) in official:
                    continue                       # official robot keeps its solref
                if (abs(m.geom_solref[gi, 0] - 0.02) < 1e-9
                        and abs(m.geom_solref[gi, 1] - 1.0) < 1e-9):
                    self.solref_changed.append((gi, m.geom_solref[gi].copy()))
                    m.geom_solref[gi] = (0.007, 1.0)
            # keep the official robot out of the contact solver while it is parked,
            # so the FSM skills behave EXACTLY as in the single-robot map; the
            # AnyMotion player turns its contacts back on for the duration of a clip.
            self.official_geoms = np.array([gi for gi in range(m.ngeom)
                                            if int(m.geom_bodyid[gi]) in official], int)
            self.official_cont = (m.geom_contype.copy(), m.geom_conaffinity.copy())
            self.set_official_robot(False)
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
            if nm in CANON:
                self.act[CANON.index(nm)] = i   # skip the official robot's actuators
        # torque-mode detection must look at OUR 16 actuators only
        self.torque = bool(np.all(m.actuator_biastype[self.act]
                                  == int(mujoco.mjtBias.mjBIAS_NONE)))
        self.kp16 = np.full(16, 55.0)
        self.kd16 = np.full(16, 2.0)
        self.effort16 = EFFORT.copy()
        self.target = STAND.copy()
        self.base_z = base_z
        # force colouring: map each joint to the geoms of its body
        self.color_forces = True
        self._body_geoms = {}
        for i, nm in enumerate(CANON):
            bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)
            self._body_geoms[i] = [g for g in range(m.ngeom)
                                   if int(m.geom_bodyid[g]) == bid]
        self._base_rgba = m.geom_rgba.copy()
        mujoco.mj_resetData(m, d)
        d.qpos[2] = base_z
        d.qpos[self.qadr] = STAND
        mujoco.mj_forward(m, d)

    def set_official_robot(self, active):
        """Enable/disable the official AnyMotion robot's collisions (parked when off)."""
        geoms = getattr(self, "official_geoms", None)
        if geoms is None or len(geoms) == 0:
            return
        m = self.model
        if active:
            m.geom_contype[geoms] = self.official_cont[0][geoms]
            m.geom_conaffinity[geoms] = self.official_cont[1][geoms]
            for gi, old in getattr(self, "solref_changed", []):
                m.geom_solref[gi] = old          # official terrain contact stiffness
        else:
            m.geom_contype[geoms] = 0
            m.geom_conaffinity[geoms] = 0
            for gi, old in getattr(self, "solref_changed", []):
                m.geom_solref[gi] = (0.007, 1.0)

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
    SPEED_K = np.array([25.0, 25.0, 16.67] * 4 + [98.47] * 4)

    def _torque(self):
        q = self.q16()
        dq = self.dq16()
        tau = self.kp16 * (self.target - q) - self.kd16 * dq
        tau[12:] = self.kd16[12:] * (self.target[12:] - dq[12:])
        # delivery sim.cpp speed_k cut-off: no torque in the direction of motion
        # once the joint exceeds its rated speed
        over = (np.abs(dq) > self.SPEED_K) & (tau * dq > 0.0)
        tau[over] = 0.0
        return np.clip(tau, -self.effort16, self.effort16)

    def apply(self, target16):
        self.target = np.asarray(target16, float)
        if not self.torque:
            self.data.ctrl[self.act] = self.target

    def display_torque(self):
        """Approximate PD torque for visualisation (CANON order)."""
        q = self.q16()
        dq = self.dq16()
        tau = self.kp16 * (self.target - q) - self.kd16 * dq
        tau[12:] = self.kd16[12:] * (self.target[12:] - dq[12:])
        return tau

    def update_colors(self, tau=None):
        """Colour each link by normalised |torque|: blue = free, red = saturated."""
        if not self.color_forces:
            return
        if tau is None:
            tau = self.display_torque()
        m = self.model
        for i, geoms in self._body_geoms.items():
            if not geoms:
                continue
            # linear: 100% of rated effort is red; 55% is orange, not red.
            # The old sqrt() mapped 55% to 0.74 and made it look saturated.
            frac = min(1.0, abs(float(tau[i])) / max(float(self.effort16[i]), 1e-6))
            rgba = (0.12 + 0.88 * frac, 0.90 * (1.0 - frac) + 0.06,
                    0.95 * (1.0 - frac) + 0.05, 1.0)
            for g in geoms:
                m.geom_rgba[g] = rgba

    def set_timestep(self, ts):
        self.model.opt.timestep = float(ts)
        self.decim = max(1, int(round(CTRL_DT / float(ts))))

    def step(self, n=None):
        for _ in range(self.decim if n is None else int(n)):
            if self.torque:
                self.data.ctrl[self.act] = self._torque()
            mujoco.mj_step(self.model, self.data)
        q = self.data.qpos[self.qadr[12:]]
        over = np.abs(q) > 2.0 * np.pi
        if over.any():
            self.data.qpos[self.qadr[12:]] = np.where(over, q - 2.0 * np.pi * np.sign(q), q)

    def _step_old(self):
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
    """righting policy (42/12) + rescue kicks + tidy + rise, per GETUP v1.6."""

    name = "GETUP"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [2.0] * 4)
    order = O_BY_TYPE
    # contract default pose, by-type (hip x4, thigh x4, calf x4)
    OBS_DEFAULT12 = np.array([0.0, 0.0, 0.0, 0.0,
                              0.8, 0.8, 0.8, 0.8,
                              -1.6, -1.6, -1.6, -1.6])
    ACTION_SCALE = 0.35
    ENTRY_SCALE = 0.42
    LIMITS12 = ([( -0.7065, 0.7065)] * 4 + [(-1.50, 3.50)] * 4
                + [(-2.72, -0.87)] * 4)
    MARGIN = 0.06
    ADAPT_UP = 0.75
    ADAPT_SWITCH_H = 0.40
    ADAPT_HOLD = 0.05
    ADAPT_TIMEOUT = 12.0
    RESCUE_UP = -0.10
    RESCUE_HOLD = 1.5
    RESCUE_AFTER = 2.0
    RESCUE_MAX = 4
    KICK_AMP = 0.70
    KICK_TUCK_THIGH, KICK_TUCK_CALF = 1.15, -2.55
    KICK_PUSH_S, KICK_RESET_S = 0.45, 0.28
    KICK_PUSH_THIGH, KICK_PUSH_CALF = 0.30, -2.55
    KICK_HOLD_THIGH, KICK_HOLD_CALF = 1.30, -2.20
    TIDY_DUR, RISE_DUR = 1.30, 1.50
    HIP_STAND = (-0.15, 0.15, -0.15, 0.15)
    THIGH_GATHER, CALF_GATHER = 1.53, -2.40
    THIGH_STAND, CALF_STAND = 0.60, -1.20

    def enter(self):
        super().enter()
        self.phase = "righting"
        self.prev_out = np.zeros(12, np.float32)
        q = permute(self.sim.q16(), O_BY_TYPE)[:12]
        self.q_entry = q.copy()
        self.q_init = q.copy()
        self.STAGED = False   # v1.8 staged port tried; needs unshipped training harness -> default residual runtime
        self.t = 0.0
        self.stable = 0.0
        self.inv_t = 0.0
        self.kick_count = 0
        self.kick_side = "L"
        self.kick_phase = "push"
        self.kick_t = 0.0
        self.stage_t = 0.0
        self.tidy_start = None

    def _obs42(self):
        w = self.sim.angvel_b()
        g = self.sim.gravity_b()
        q = permute(self.sim.q16(), O_BY_TYPE)
        dq = permute(self.sim.dq16(), O_BY_TYPE)
        return np.concatenate([w, g, q[:12] - self.OBS_DEFAULT12, dq[:12],
                               self.prev_out]).astype(np.float32)

    def _clamp12(self, tgt):
        out = np.array(tgt, dtype=float)
        for j, (lo, hi) in enumerate(self.LIMITS12):
            out[j] = np.clip(out[j], lo + self.MARGIN, hi - self.MARGIN)
        return out

    def _smooth(self, x):
        x = float(np.clip(x, 0.0, 1.0))
        return x * x * (3.0 - 2.0 * x)

    def _kick_target(self):
        self.kick_t += CTRL_DT
        group = "front" if (self.kick_count % 2 == 1) else "rear"
        hip = np.zeros(4)
        thigh = np.zeros(4)
        calf = np.zeros(4)
        for i, left in enumerate((True, True, False, False)):
            sign = -1.0 if left else 1.0
            if self.kick_phase == "reset":
                thigh[i] = self.KICK_TUCK_THIGH
                calf[i] = self.KICK_TUCK_CALF
                continue
            is_side = (self.kick_side == "L") == left
            is_group = (i < 2) if group == "front" else (i >= 2)
            is_push = is_side and is_group
            hip[i] = sign * self.KICK_AMP * (1.0 if is_push else 0.25)
            thigh[i] = self.KICK_PUSH_THIGH if is_push else self.KICK_HOLD_THIGH
            calf[i] = self.KICK_PUSH_CALF if is_push else self.KICK_HOLD_CALF
        if self.kick_phase == "push":
            if self.kick_t >= self.KICK_PUSH_S:
                self.kick_phase = "reset"
                self.kick_t = 0.0
        else:
            if self.kick_t >= self.KICK_RESET_S:
                if float(self.sim.upright()) >= 0.85:
                    self.phase = "tidy"
                    self.stage_t = 0.0
                    self.tidy_start = np.concatenate([hip, thigh, calf])
                else:
                    self.phase = "righting"
                    self.inv_t = 0.0
                self.kick_t = 0.0
        return np.concatenate([hip, thigh, calf])

    def step(self, cmd):
        q = permute(self.sim.q16(), O_BY_TYPE)[:12]
        up = float(self.sim.upright())
        h = float(self.sim.base_pos()[2])
        gy = float(self.sim.gravity_b()[1])
        raw = np.clip(self.cfg["policy"](self._obs42()[None, :]), -2.0, 2.0).reshape(-1)
        action = np.clip(raw[:12], -2.0, 2.0)
        self.prev_out = action.astype(np.float32)
        entry = float(np.clip((self.t - 0.22) / 0.50, 0.0, 1.0))

        if getattr(self, "STAGED", False):
            # ---- v1.8 staged chain only (no rescue kick), per eval_free_pose staged_target ----
            t = self.t
            entry_s = float(np.clip((t - 0.22) / 0.50, 0.0, 1.0))
            plant = float(np.clip((t - 0.22) / 1.1, 0.0, 1.0))
            extend = float(np.clip((t - 1.45) / 1.2, 0.0, 1.0))
            crouch = np.array([0.0] * 4 + [0.46] * 4 + [-0.72] * 4)
            prior = self.q_init + plant * (crouch - self.q_init)
            prior_n = prior * (1.0 - extend) / self.ACTION_SCALE
            tgt_n = prior_n + self.ENTRY_SCALE * entry_s * action
            # v1.8 recovery_roll_brace: extend low-side legs during early lateral recovery
            gy = float(self.sim.gravity_b()[1])
            ramp = float(np.clip((t - 0.10) / 0.25, 0, 1)) * float(np.clip((1.35 - t) / 0.45, 0, 1))
            side = np.array([1.0, -1.0, 1.0, -1.0])
            low_side = np.clip((gy * side - 0.12) / 0.50, 0.0, 1.0)
            calf_off = 0.38 * low_side * ramp
            tgt_n = tgt_n + np.concatenate([np.zeros(4), -0.5 * calf_off, calf_off]) / 0.35
            self.prev_out = np.clip(tgt_n, -2.0, 2.0).astype(np.float32)
            target = self.ACTION_SCALE * tgt_n
            if t > 2.7:
                stand = np.array([-0.15, 0.15, -0.15, 0.15] + [0.60] * 4 + [-1.20] * 4)
                target = stand
            self.t += CTRL_DT
            lo = np.array([a for a, _ in self.LIMITS12]) + self.MARGIN
            hi = np.array([b for _, b in self.LIMITS12]) - self.MARGIN
            return np.concatenate([np.clip(target, lo, hi), np.zeros(4)])
        if self.phase == "righting":
            if getattr(self, "STAGED", False):
                # v1.8 staged chain (runtime/eval_free_pose staged_target, legacy order)
                t = self.t
                entry_s = float(np.clip((t - 0.22) / 0.50, 0.0, 1.0))
                plant = float(np.clip((t - 0.22) / 1.1, 0.0, 1.0))
                extend = float(np.clip((t - 1.45) / 1.2, 0.0, 1.0))
                crouch = np.array([0.0] * 4 + [0.46] * 4 + [-0.72] * 4)
                prior = self.q_init + plant * (crouch - self.q_init)
                prior_n = prior * (1.0 - extend) / self.ACTION_SCALE
                tgt_n = prior_n + self.ENTRY_SCALE * entry_s * action
                self.prev_out = np.clip(tgt_n, -2.0, 2.0).astype(np.float32)
                target = self.ACTION_SCALE * tgt_n
            else:
                target = q + self.ACTION_SCALE * self.ENTRY_SCALE * entry * action
            if up >= self.ADAPT_UP and h <= self.ADAPT_SWITCH_H:
                self.stable += CTRL_DT
            else:
                self.stable = 0.0
            if getattr(self, "STAGED", False) and self.t > 2.65:
                self.phase = "rise"
                self.stage_t = 0.0
            if (self.stable >= self.ADAPT_HOLD
                    or (self.t >= self.ADAPT_TIMEOUT and up >= 0.50)):
                self.tidy_start = target.copy()
                self.phase = "tidy"
                self.stage_t = 0.0
                self.stable = 0.0
            else:
                if up < self.RESCUE_UP:
                    self.inv_t += CTRL_DT
                else:
                    self.inv_t = 0.0
                if (self.inv_t >= self.RESCUE_HOLD and self.t >= self.RESCUE_AFTER
                        and self.kick_count < self.RESCUE_MAX):
                    self.phase = "kick"
                    self.kick_phase = "push"
                    self.kick_t = 0.0
                    self.kick_side = "L" if gy > 0 else "R"
                    self.kick_count += 1
                    self.inv_t = 0.0
                    target = self._kick_target()
        elif self.phase == "kick":
            target = self._kick_target()
        elif self.phase == "tidy":
            self.stage_t += CTRL_DT
            a = self._smooth(self.stage_t / self.TIDY_DUR)
            start = self.tidy_start if self.tidy_start is not None else self.q_entry
            hip = start[:4]
            thigh = start[4:8] + a * (self.THIGH_GATHER - start[4:8])
            calf = start[8:12] + a * (self.CALF_GATHER - start[8:12])
            target = np.concatenate([hip, thigh, calf])
            if self.stage_t >= self.TIDY_DUR:
                self.phase = "rise"
                self.stage_t = 0.0
        elif self.phase == "rise":
            self.stage_t += CTRL_DT
            a = self._smooth(self.stage_t / self.RISE_DUR)
            hip0 = self.tidy_start[:4] if self.tidy_start is not None else self.q_entry[:4]
            hip = hip0 + a * (np.asarray(self.HIP_STAND) - hip0)
            thigh = self.THIGH_GATHER + a * (self.THIGH_STAND - self.THIGH_GATHER)
            calf = self.CALF_GATHER + a * (self.CALF_STAND - self.CALF_GATHER)
            target = np.concatenate([hip, np.full(4, thigh), np.full(4, calf)])
            if self.stage_t >= self.RISE_DUR:
                self.phase = "done"
        else:  # done / hold
            target = np.concatenate([np.asarray(self.HIP_STAND),
                                     np.full(4, self.THIGH_STAND),
                                     np.full(4, self.CALF_STAND)])

        self.t += CTRL_DT
        out = np.zeros(16)
        out[:12] = self._clamp12(target)
        return unpermute(out, O_BY_TYPE)

    def auto_next(self):
        return "FACTORY_STAND" if self.phase == "done" else None

    def status(self):
        return f"{self.phase} kicks={self.kick_count}"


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
class FlatWalkY22(Skill):
    """Y22-r1 unified flat/slope/stairs policy (y22_kd1.onnx).

    Contract (Y22-r1 deploy.yaml + README + mj/mj_strict.py + build22.py):
      obs 342 = 6 x 57 newest first; frame = gyro*0.25 | projected gravity |
        shaped physical cmd (vx,vy,wz unscaled) | (q-default)(16, wheel q 0) |
        dq*0.05(16, wheel dq kept) | last_raw_action(16)
      memory[4] = [0,0,armed_flag,s]; s = -145 slope/flat 3-axis branch (default),
        -81 LEGMODE14 stairs-up branch, 0 Y21 default flat branch.
        Every tick feeds next_memory verbatim; re-arm = memory back to [0,0,0,s].
      action: clip +-100; legs default + [0.125,0.25,0.25]*a; wheels 5.0*a
        (clamped +-8 field guard); legs kp55/kd2; wheels kp0/kd1.
      slope branch: body-velocity PI feedback on lateral commands (per lateral.py;
        uses sim ground-truth body velocity).
    """

    name = "FLATWALK"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [1.0] * 4)
    SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
    LIMITS = np.array([0.40, 0.20, 0.40])     # vx / vy / wz
    ACCEL = np.array([4.0, 3.0, 6.0])
    DECEL = np.array([5.0, 3.0, 6.0])
    WHEEL_CAP = 8.0                           # field guard
    FALL_GZ = -0.53                           # stop if gravity_z > -0.53 (~58 deg)
    HISTORY = 6
    FRAME = 57
    OWN_SHAPER = True                         # feedback -> shaper handled here
    MODES = (("slope", -145.0), ("stairs", -81.0), ("flat", 0.0))

    def __init__(self, sim, cfg):
        super().__init__(sim, cfg)
        self.mem_s = float(cfg.get("mode_s", -145.0))
        self.feedback = bool(cfg.get("lateral_feedback", True))
        self.rearm()

    def rearm(self):
        """Fresh episode for the current memory mode: memory=[0,0,0,s],
        history filled from the next frame, last action/shaped cmd zeroed."""
        self.hist = None
        self.memory = np.array([0.0, 0.0, 0.0, self.mem_s], np.float32)
        self.last_raw = np.zeros(16, np.float32)
        self.shaped = np.zeros(3)
        self.filtered = np.zeros(3)
        self.integral = np.zeros(3)
        self.fallen = False
        self.seen_cmd = False
        self.t = 0.0

    def enter(self):
        super().enter()
        self.rearm()

    def set_mode(self, s):
        self.mem_s = float(s)
        self.rearm()

    def mode_name(self):
        for nm, v in self.MODES:
            if abs(v - self.mem_s) < 1e-6:
                return nm
        return "%g" % self.mem_s

    def _frame(self, cmd):
        w = self.sim.angvel_b() * 0.25
        g = self.sim.gravity_b()
        q = self.sim.q16()
        dq = self.sim.dq16()
        qrel = q - FLAT_DEFAULT
        qrel[12:] = 0.0                       # wheel q forced 0
        return np.concatenate([w, g, cmd, qrel, dq * 0.05,
                               self.last_raw]).astype(np.float32)

    def step(self, cmd):
        self.t += CTRL_DT
        goal = np.asarray(cmd, float).copy()
        # stairs branch (-81) always drives forward once started (LEGMODE14 is an
        # up-stairs expert; parking only kicks in after an armed forward command).
        # Until the first forward command is seen, hold the stand pose using the
        # flat branch (memory s=0) so switching to stairs mode while standing
        # does not make the robot walk; the -81 mode stays armed.
        hold = False
        if abs(self.mem_s + 81.0) < 1e-6:
            if float(np.abs(goal).max()) > 0.05:
                self.seen_cmd = True
            hold = (not self.seen_cmd) and float(np.abs(goal).max()) < 0.02
        # slope/flat branch: body-velocity PI feedback when a lateral command is
        # present (lateral.py: filtered 0.85/0.15, Ki=[.021,.035,.028],
        # Kp=[.24,.35,.25], clamp +-[.65,.4,.65]); uses sim ground-truth velocity
        if self.feedback and abs(self.mem_s + 145.0) < 1e-6:
            R = self.sim.data.xmat[self.sim.base].reshape(3, 3)
            vb = R.T @ self.sim.data.qvel[:3]
            actual = np.array([vb[0], vb[1], self.sim.data.qvel[5]])
            self.filtered = 0.85 * self.filtered + 0.15 * actual
            if abs(goal[1]) > 1e-9:
                err = goal - self.filtered
                self.integral = np.clip(
                    self.integral + np.array([0.021, 0.035, 0.028]) * err,
                    -0.22, 0.22)
                goal = np.clip(
                    goal + self.integral + np.array([0.24, 0.35, 0.25]) * err,
                    [-0.65, -0.40, -0.65], [0.65, 0.40, 0.65])
        # deployment command shaper (accel 4/3/6, decel 5/3/6); the shaped
        # command is what the ONNX sees
        for i in range(3):
            delta = goal[i] - self.shaped[i]
            speeding = (self.shaped[i] * goal[i] >= 0.0
                        and abs(goal[i]) > abs(self.shaped[i]))
            rate = self.ACCEL[i] if speeding else self.DECEL[i]
            self.shaped[i] += float(np.clip(delta, -rate * CTRL_DT, rate * CTRL_DT))
        frame = self._frame(self.shaped)
        if self.hist is None:
            self.hist = [frame.copy() for _ in range(self.HISTORY)]
        else:
            self.hist = [frame.copy()] + self.hist[:self.HISTORY - 1]
        obs = np.concatenate(self.hist)
        mem_in = self.memory
        if hold:
            mem_in = np.array([0.0, 0.0, 0.0, 0.0], np.float32)   # flat branch hold
        action, next_memory = self.cfg["policy_mem"](obs[None, :], mem_in[None, :])
        action = np.clip(np.asarray(action, np.float32).reshape(-1)[:16], -100.0, 100.0)
        self.last_raw = action
        if hold:
            self.memory[3] = self.mem_s          # keep the stairs mode armed
        else:
            self.memory = np.asarray(next_memory, np.float32).reshape(-1)[:4]
        if float(self.sim.gravity_b()[2]) > self.FALL_GZ:
            self.fallen = True
        target = FLAT_DEFAULT + action * self.SCALE
        target[12:] = np.clip(5.0 * action[12:], -self.WHEEL_CAP, self.WHEEL_CAP)
        return target

    def status(self):
        return "y22 342/16 kp55/2 wheelkd1 mem mode=%s%s" % (
            self.mode_name(), "+fb" if self.feedback else "")


# backwards-compatible alias
FlatWalkY21 = FlatWalkY22


# --------------------------------------------------------------------------
class FlatWalkY23(Skill):
    """AS2W-Y23-SIM unified policy — v449 (default; v446 L28/D6 + v447 front-wheel-decel entry + v448 rolling gate + v449 relaxed soft-entry gate), v441/v439 baseline, v398 legacy
    (SIM_ONLY, 342 obs + memory[4]).  v441 = v439 + high-speed mirror branch;
    contract identical to v398 (actual_runtime_flags.json: raw graph, no heading aid).

    Per package deploy.yaml + actual_runtime_flags.json + grid441.py / novel398.py:
      obs 342 = 6x57 newest first; frame = gyro*0.25 | projected gravity |
        [vx, vy, wz] unscaled (wz += heading-assist adjust on the current frame) |
        (q-default)(16, wheel q=0) | dq*0.05(16, wheels kept) | previous RAW action(16)
      memory = zeros on episode reset, fed next_memory verbatim each tick;
        mode switching (flat/stairs/slope/obstacle) is automatic inside the graph.
      action: raw (unclipped) fed back as previous action; scaled = raw *
        [.5,1,1]*4+[.5]*4 clipped +-100; legs = default + 0.25*scaled;
        wheels = 10*scaled.  Legs kp55/kd2, wheels kp0/kd1.
      heading assist (outside the ONNX, as in the package):
        desired heading ref integrates commanded wz; correction =
        clip(4*(ref-heading), +-.25) while mem[0]==0 and |mem[1]|<=100
        (0.5*(ref-heading) +-.08 for 0<mem[0]<60), applied to the current
        frame's wz only; off when vx_cmd <= 0.17.  In sim the heading is the
        true yaw (package uses calibrated gyro heading + gravity-bias drift fit).
    """

    name = "FLATWALK"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [1.0] * 4)
    RATIO = np.array([0.5, 1.0, 1.0] * 4 + [0.5] * 4)
    ACTION_SCALE = 0.25
    VEL_SCALE = 10.0
    CLIP_SCALED = 100.0
    # v398 capability envelope (from the package's fast346 test targets:
    # forward vx 1.2 / reverse -0.8 / vy +-0.4 / wz +-0.8; deploy command_envelope=null).
    LIMITS = np.array([1.20, 0.40, 0.80])       # upper bounds
    LIMITS_LO = np.array([-0.80, -0.40, -0.80])  # lower bounds (reverse tested to -0.8)
    ACCEL = np.array([4.0, 3.0, 6.0])
    DECEL = np.array([5.0, 3.0, 6.0])
    FALL_GZ = -0.53                           # simulation_tilt_deg 58
    HISTORY = 6
    FRAME = 57
    OWN_SHAPER = True
    HOLD_ON_ZERO = True                       # policy stops/holds; don't cut to FACTORY_STAND

    def __init__(self, sim, cfg):
        super().__init__(sim, cfg)
        self.heading_assist = bool(cfg.get("heading_assist", False))
        self.policy_name = str(cfg.get("policy_name", "v398"))
        self.rearm()

    def _yaw(self):
        w, x, y, z = [float(v) for v in self.sim.data.qpos[3:7]]
        return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

    def rearm(self):
        self.hist = None
        self.memory = np.zeros(4, np.float32)
        self.last_raw = np.zeros(16, np.float32)
        self.shaped = np.zeros(3)
        self.fallen = False
        self.t = 0.0
        self.heading_ref = self._yaw()        # known initial heading

    def enter(self):
        super().enter()
        self.rearm()

    def _frame(self, cmd):
        w = self.sim.angvel_b() * 0.25
        g = self.sim.gravity_b()
        q = self.sim.q16()
        dq = self.sim.dq16()
        qrel = q - FLAT_DEFAULT
        qrel[12:] = 0.0
        return np.concatenate([w, g, cmd, qrel, dq * 0.05,
                               self.last_raw]).astype(np.float32)

    def _heading_adj(self, cmd):
        if not self.heading_assist or cmd[0] <= 0.17:
            return 0.0
        err = self.heading_ref - self._yaw()
        m0, m1 = float(self.memory[0]), float(self.memory[1])
        if m0 == 0.0 and abs(m1) <= 100.0:
            return float(np.clip(4.0 * err, -0.25, 0.25))
        if 0.0 < m0 < 60.0:
            return float(np.clip(0.5 * err, -0.08, 0.08))
        return 0.0

    def step(self, cmd):
        self.t += CTRL_DT
        goal = np.asarray(cmd, float).copy()
        for i in range(3):
            delta = goal[i] - self.shaped[i]
            speeding = (self.shaped[i] * goal[i] >= 0.0
                        and abs(goal[i]) > abs(self.shaped[i]))
            rate = self.ACCEL[i] if speeding else self.DECEL[i]
            self.shaped[i] += float(np.clip(delta, -rate * CTRL_DT, rate * CTRL_DT))
        fcmd = self.shaped.copy()
        fcmd[2] += self._heading_adj(self.shaped)     # current frame wz only
        frame = self._frame(fcmd)
        if self.hist is None:
            self.hist = [frame.copy() for _ in range(self.HISTORY)]
        else:
            self.hist = [frame.copy()] + self.hist[:self.HISTORY - 1]
        obs = np.concatenate(self.hist)
        raw, next_memory = self.cfg["policy_mem"](obs[None, :], self.memory[None, :])
        raw = np.asarray(raw, np.float32).reshape(-1)[:16]
        self.last_raw = raw
        self.memory = np.asarray(next_memory, np.float32).reshape(-1)[:4]
        if float(self.sim.gravity_b()[2]) > self.FALL_GZ:
            self.fallen = True
        scaled = np.clip(raw * self.RATIO.astype(np.float32),
                         -self.CLIP_SCALED, self.CLIP_SCALED)
        target = FLAT_DEFAULT.copy()
        target[:12] = FLAT_DEFAULT[:12] + self.ACTION_SCALE * scaled[:12]
        target[12:] = self.VEL_SCALE * scaled[12:]
        self.heading_ref += CTRL_DT * float(self.shaped[2])
        return target

    def status(self):
        return "%s 342/16 kp55/2 wheelkd1 mem%s" % (
            self.policy_name, "+hdg" if self.heading_assist else "")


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
class _FlipActor:
    """numpy mirror of runtime/actor_numpy.py (ELU MLP)."""

    def __init__(self, path):
        d = np.load(path)
        self.w = [d[f"mlp_{i}_weight"].astype(np.float32) for i in (0, 2, 4, 6)]
        self.b = [d[f"mlp_{i}_bias"].astype(np.float32) for i in (0, 2, 4, 6)]

    def __call__(self, obs):
        h = np.asarray(obs, dtype=np.float32)
        h = h[None, :] if h.ndim == 1 else h
        for i in range(3):
            h = np.where(h > 0, h, np.expm1(np.minimum(h, 0))) @ self.w[i].T + self.b[i]
        return h @ self.w[3].T + self.b[3]


class SideFlip(Skill):
    """side flip (SF500 hold70): tape + residual actor + soft landing hold."""

    name = "SIDEFLIP"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [2.0] * 4)
    order = None
    N_REF = 120
    SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
    RES_LEG, RES_WHEEL, WHEEL_CLIP = 0.15, 4.5, 65.0
    STAND12 = np.array([-0.15, 0.60, -1.20, 0.15, 0.60, -1.20,
                        -0.15, 0.60, -1.20, 0.15, 0.60, -1.20])
    LOW12 = np.array([[-0.785, -2.0, -2.7677]] * 2
                     + [[-0.785, -1.3, -2.7677]] * 2).ravel()
    HIGH12 = np.array([[0.785, 3.492, -0.8133]] * 2
                      + [[0.785, 4.19, -0.8133]] * 2).ravel()
    # landing hold timings (runtime/landing_hold.py Timing)
    H_START_FRAME = 70
    H_ENTRY_UP, H_ENTRY_Z = 0.90, 0.50
    H_CATCH_S, H_RISE_S, H_HOLD_S = 0.15, 0.35, 0.30
    H_KP_CATCH, H_KD_CATCH = 55.0, 2.0
    H_KP_MID, H_KP_STAND, H_KD_STAND = 120.0, 200.0, 6.0
    H_WHEEL_KD = 2.0
    H_MAX_RATE = 8.0
    H_ABORT_UP, H_ABORT_Z = 0.85, 0.20
    HOLD_MAX_S = 2.5
    # 2026-12-16: never stick in SIDEFLIP (WAIT/FAULT); hand over to FACTORY_STAND
    # only once really standing still (sway/speed settled).
    H_WAIT_MAX_S = 2.5
    H_WAIT_ABORT_UP = 0.25
    SETTLE_UP = 0.95
    SETTLE_OMEGA = 0.8
    SETTLE_SPEED = 0.10

    def enter(self):
        super().enter()
        root = Path(str(self.cfg.get("root", ".")))
        raw = np.asarray(np.load(root / "assets" / "sideflip-reference.npz")["targets"], float)
        self.ref = np.stack([perleg_to_canon(r.reshape(4, 4)) for r in raw])
        self.actor = _FlipActor(root / "policies" / "sideflip_actor.npz")
        self.frame = 0
        self.last_action = np.zeros(16, np.float32)
        # landing hold state
        self.h_phase = "WAIT"
        self.h_time = 0.0
        self.h_q_catch = self.STAND12.copy()
        self.h_q_last = self.STAND12.copy()
        self.h_done = False
        self.h_fault = False
        self.h_reason = ""
        self.hold_done_t = 0.0
        self.done = False
        self.fault = False

    def _obs(self, gyro, gravity, q16, dq16):
        x = float(self.frame) / (self.N_REF - 1)
        ph = np.array([x, np.sin(2.0 * np.pi * x), np.cos(2.0 * np.pi * x)])
        qrel = np.zeros(16)
        qrel[:12] = q16[:12] - self.STAND12
        return np.concatenate([gyro * 0.25, gravity, ph, qrel,
                               dq16 * 0.05, self.last_action]).astype(np.float32)

    def _smooth(self, u):
        u = float(np.clip(u, 0.0, 1.0))
        return u * u * (3.0 - 2.0 * u)

    def _hold_update(self, upright, base_z, q12):
        """runtime/landing_hold.py::LandingHold.update -> (phase, q12, kp, kd, wheel_kd)."""
        if self.h_fault or self.h_done:
            return self.h_phase, self.STAND12.copy(), self.H_KP_STAND, self.H_KD_STAND, self.H_WHEEL_KD
        if self.h_phase == "WAIT":
            if (self.frame >= self.H_START_FRAME and upright >= self.H_ENTRY_UP
                    and base_z <= self.H_ENTRY_Z):
                self.h_phase = "CATCH"
                self.h_time = 0.0
                self.h_q_catch = q12.copy()
                self.h_q_last = q12.copy()
            else:
                return "WAIT", q12.copy(), 0.0, 0.0, self.H_WHEEL_KD
        if upright < self.H_ABORT_UP or base_z < self.H_ABORT_Z:
            self.h_phase = "FAULT"
            self.h_fault = True
            self.h_reason = "tilt_or_drop"
            return self.h_phase, self.h_q_last.copy(), 0.0, 0.0, self.H_WHEEL_KD
        self.h_time += CTRL_DT
        if self.h_phase == "CATCH":
            target, kp, kd = self.h_q_catch, self.H_KP_CATCH, self.H_KD_CATCH
            if self.h_time >= self.H_CATCH_S:
                self.h_phase = "RISE"
        elif self.h_phase == "RISE":
            u = (self.h_time - self.H_CATCH_S) / max(self.H_RISE_S, 1e-3)
            sm = self._smooth(u)
            target = self.h_q_catch + sm * (self.STAND12 - self.h_q_catch)
            if u < 0.5:
                kp = self.H_KP_CATCH + (self.H_KP_MID - self.H_KP_CATCH) * self._smooth(min(1.0, u * 2.0))
            else:
                kp = self.H_KP_MID + (self.H_KP_STAND - self.H_KP_MID) * self._smooth((u - 0.5) * 2.0)
            kd = self.H_KD_CATCH + (self.H_KD_STAND - self.H_KD_CATCH) * sm
            if self.h_time >= self.H_CATCH_S + self.H_RISE_S:
                self.h_phase = "HOLD"
        else:  # HOLD
            target, kp, kd = self.STAND12.copy(), self.H_KP_STAND, self.H_KD_STAND
            if self.h_time >= self.H_CATCH_S + self.H_RISE_S + self.H_HOLD_S:
                self.h_done = True
                self.h_phase = "DONE"
        step = self.H_MAX_RATE * CTRL_DT
        q = self.h_q_last + np.clip(target - self.h_q_last, -step, step)
        q = np.clip(q, self.LOW12 + 0.008, self.HIGH12 - 0.008)
        self.h_q_last = q
        return self.h_phase, q, kp, kd, self.H_WHEEL_KD

    def step(self, cmd):
        self.t += CTRL_DT
        gyro = self.sim.angvel_b()
        gravity = self.sim.gravity_b()
        q16 = self.sim.q16()
        dq16 = self.sim.dq16()
        up = float(self.sim.upright())
        bz = float(self.sim.base_pos()[2])
        out = np.zeros(16)

        if self.done:
            out[:12] = self.STAND12
            self._gains(200.0, 6.0)
            return out
        if self.fault:
            out[:12] = self.STAND12
            self._gains(0.0, 0.0)
            return out

        obs = self._obs(gyro, gravity, q16, dq16)
        sp = float(np.hypot(*np.asarray(self.sim.data.qvel[:2], float)))
        if (self.h_phase == "WAIT" and self.frame >= self.H_START_FRAME
                and (self.t > self.H_WAIT_MAX_S or up < self.H_WAIT_ABORT_UP)):
            # never caught the landing (e.g. carried momentum / rolled): never stick
            # here; hand over to FACTORY_STAND, the FSM fall guard takes over if down
            self.done = True
            self._gains(self.H_KP_STAND, self.H_KD_STAND)
            out[:12] = q16[:12]
            return out
        ph, q12, kp, kd, wkd = self._hold_update(up, bz, q16[:12])
        if self.h_fault:
            self.fault = True
            self.h_reason = self.h_reason or "hold_fault"
            self.done = True          # hand over (FACTORY_STAND + fall guard)
            out[:12] = q12
            self._gains(self.H_KP_STAND, self.H_KD_STAND)
            return out
        if ph in ("CATCH", "RISE", "HOLD", "DONE"):
            if ph == "DONE":
                omega = float(np.linalg.norm(gyro))
                if up > self.SETTLE_UP and bz > 0.30 and omega < self.SETTLE_OMEGA and sp < self.SETTLE_SPEED:
                    self.done = True
                else:
                    self.hold_done_t += CTRL_DT
                    if self.hold_done_t > self.HOLD_MAX_S:
                        # timeout: hand over anyway (FACTORY_STAND / guard will sort it)
                        self.done = True
            out[:12] = q12
            self._gains(kp, kd)
            return out

        # POLICY phase
        a = np.clip(self.actor(obs), -100.0, 100.0).reshape(-1).astype(float)
        self.last_action = a.astype(np.float32)
        ref = self.ref[min(self.frame, self.N_REF - 1)].copy()
        res = a * self.SCALE
        res[:12] = np.clip(res[:12], -self.RES_LEG, self.RES_LEG)
        res[12:] = np.clip(res[12:], -self.RES_WHEEL, self.RES_WHEEL)
        tgt = ref + res
        tgt[:12] = np.clip(tgt[:12], self.LOW12 + 0.008, self.HIGH12 - 0.008)
        tgt[12:] = np.clip(tgt[12:], -self.WHEEL_CLIP, self.WHEEL_CLIP)
        self.frame += 1
        self._gains(55.0, 2.0)
        return np.asarray(tgt, float)

    def _gains(self, kp_leg, kd_leg):
        self.kp = np.array([kp_leg] * 12 + [0.0] * 4)
        self.kd = np.array([kd_leg] * 12 + [self.H_WHEEL_KD] * 4)

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return f"sideflip {self.h_phase} frame={self.frame}"


class StuntMimic(Skill):
    """reference-tracking stunt policy (jump / back360 / ...) from the stunt package.

    Legacy single-tape skills STUNT..STUNT11: fixed onnx in cfg['policy'] and tape
    assets/stunt/<stunt_ref>.npz (the original 11 demonstrations).
    (The Stunt42 multi-run library was removed 2026-12-16: its runs had only been
    checked for a stable final state, not for the intermediate motion.)
    """
    name = "STUNT"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [2.0] * 4)
    order = None
    LEG_IDX = [0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14]
    WHEEL_IDX = [3, 7, 11, 15]
    NOMINAL = np.array([-0.15, 0.60, -1.20, 0.15, 0.60, -1.20,
                        -0.15, 0.60, -1.20, 0.15, 0.60, -1.20])
    SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
    RES_LEG, RES_WHEEL, WHEEL_CLIP = 0.19, 6.0, 65.0
    LO = np.array([-0.785, -2.0, -2.7677] * 2 + [-0.785, -1.3, -2.7677] * 2)
    HI = np.array([0.785, 3.492, -0.8133] * 2 + [0.785, 4.19, -0.8133] * 2)

    def enter(self):
        super().enter()
        root = Path(str(self.cfg.get("root", ".")))
        name = self.cfg.get("stunt_ref", "Q2Q_jump")
        d = np.load(root / "assets" / "stunt" / f"{name}.npz")
        self.ref = np.asarray(d["targets"], float)          # (T,16) interleaved
        self.init_qpos = np.asarray(d["init_qpos"], float)
        self.init_qvel = np.asarray(d["init_qvel"], float)
        self.pol = self.cfg["policy"]
        self.frame = 0
        self.last_action = np.zeros(16, np.float32)
        self.prev_cmd = None
        self.delay_f = float(self.cfg.get("act_delay_f", 0.0))
        self._reset_robot()
        r0 = self.ref[0]
        self.entry_q = np.concatenate([r0[self.LEG_IDX], r0[self.WHEEL_IDX]])

    def _reset_robot(self):
        sim = self.sim
        q = np.zeros(16)
        q[:12] = self.init_qpos[7:][self.LEG_IDX]
        q[12:] = self.init_qpos[7:][self.WHEEL_IDX]
        dq = np.zeros(16)
        dq[:12] = self.init_qvel[6:][self.LEG_IDX]
        dq[12:] = self.init_qvel[6:][self.WHEEL_IDX]
        d = sim.data
        d.qpos[:3] = self.init_qpos[:3]
        d.qpos[3:7] = self.init_qpos[3:7]
        d.qpos[sim.qadr] = q
        d.qvel[:6] = self.init_qvel[:6]
        d.qvel[sim.vadr] = dq
        mujoco.mj_forward(sim.model, d)

    def _obs(self):
        sim = self.sim
        w = sim.angvel_b() * 0.25
        g = sim.gravity_b()
        x = float(self.frame) / max(1, len(self.ref) - 1)
        ph = np.array([x, np.sin(2.0 * np.pi * x), np.cos(2.0 * np.pi * x)])
        q = sim.q16()
        qrel = np.zeros(16)
        qrel[:12] = q[:12] - self.NOMINAL
        dq = sim.dq16() * 0.05
        return np.concatenate([w, g, ph, qrel, dq, self.last_action]).astype(np.float32)

    def step(self, cmd):
        self.t += CTRL_DT
        obs = self._obs()
        a = np.clip(np.asarray(self.pol(obs[None, :])).reshape(-1), -100.0, 100.0)
        self.last_action = a.astype(np.float32)
        ref = self.ref[min(self.frame, len(self.ref) - 1)]
        # interleaved -> CANON (legs then wheels)
        ref_c = np.concatenate([ref[self.LEG_IDX], ref[self.WHEEL_IDX]])
        res = a * self.SCALE
        res[:12] = np.clip(res[:12], -self.RES_LEG, self.RES_LEG)
        res[12:] = np.clip(res[12:], -self.RES_WHEEL, self.RES_WHEEL)
        tgt = ref_c + res
        tgt[:12] = np.clip(tgt[:12], self.LO + 0.008, self.HI - 0.008)
        tgt[12:] = np.clip(tgt[12:], -self.WHEEL_CLIP, self.WHEEL_CLIP)
        tgt = np.asarray(tgt, float)
        # fractional target delay f = delay_ms / 20 ms (training DR model)
        if self.delay_f > 0.0:
            if self.prev_cmd is None:
                self.prev_cmd = tgt.copy()
            tgt = (1.0 - self.delay_f) * tgt + self.delay_f * self.prev_cmd
            self.prev_cmd = tgt.copy()
        self.frame += 1
        return tgt

    def auto_next(self):
        return "FACTORY_STAND" if self.frame >= len(self.ref) else None

    def status(self):
        return f"stunt {self.cfg.get('stunt_ref','?')} frame={self.frame}/{len(self.ref)}"

class Spin(Skill):
    """one-turn scripted spin: stand -> spin 360 deg -> stand (press T)."""

    name = "SPIN"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [4.0] * 4)
    order = None
    POSE = np.array([0.338, 1.067, -1.115,
                     -0.422, 0.925, -1.040,
                     -0.420, -0.175, -1.487,
                     0.224, -0.071, -1.502])
    # official 504.8 s pose (evidence/official-turn-replay-20261206 CSV)
    EXIT_POSE = np.array([0.292, 1.051, -1.150,
                          -0.394, 0.892, -1.016,
                          -0.434, -0.117, -1.488,
                          0.193, -0.041, -1.449])
    FRONT_CALF = (2, 5)
    REAR_THIGH, REAR_CALF = (7, 10), (8, 11)
    PITCH_TARGET = np.deg2rad(2.0)
    KP_PITCH, KD_PITCH = 0.6, 0.08
    CALF_OFFSET, CALF_CLIP = 0.0, 0.45
    REAR_THIGH_OFFSET, REAR_CALF_OFFSET = -0.10, -0.40
    FF_YAW = 5.5
    D_HALF_CLIP, DQ_MAX = 75.0, 90.0
    # entry / exit timings (v0.1 t15)
    A_HOLD, B_ENTRY, C0_BLEND = 0.5, 1.0, 0.3
    C0_FC, C0_TAIL = 0.14, 0.12
    C0_RC, C0_RT = -0.12, -0.04   # transition-only rear tuck (t15 c0_rc/c0_rt)
    # one-turn yaw controller
    K_YAW, WZ_MAX = 2.5, 4.5
    COMMON_SPEED = 3.0       # t15 c_eff: common wheel speed offset during C/D
    YAW_TARGET = 2.0 * np.pi
    # exit timings
    D_S, E0_S, E_S = 0.4, 0.3, 2.5

    def _pitch(self):
        w, x, y, z = [float(v) for v in self.sim.data.qpos[3:7]]
        return float(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))

    @staticmethod
    def _yaw_quat(q):
        w, x, y, z = [float(v) for v in q]
        return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

    def enter(self):
        super().enter()
        root = Path(str(self.cfg.get("root", ".")))
        tp = np.load(root / "assets" / "spin_tapes.npz")
        self.t_entry = np.asarray(tp["entry"], float)
        self.t_exit = np.asarray(tp["exit"], float)
        self.q_spin15 = np.asarray(tp["spin"], float)
        self.wz_cmd = 0.0
        self.entry_extra = 0.0
        self.exit_q0 = None
        self.yaw0 = self._yaw_quat(self.sim.data.qpos[3:7])
        self.yaw = 0.0
        self.prev_yaw = self.yaw0
        self.spin_started = False
        self.phase = "ENTRY"
        self.done_t = 0.0
        self.done = False

    def _spin_pose(self, calf_off=0.0):
        q = self.POSE.copy()
        q[self.FRONT_CALF[0]] += calf_off
        q[self.FRONT_CALF[1]] += calf_off
        q[self.REAR_THIGH[0]] += self.REAR_THIGH_OFFSET
        q[self.REAR_THIGH[1]] += self.REAR_THIGH_OFFSET
        q[self.REAR_CALF[0]] += self.REAR_CALF_OFFSET
        q[self.REAR_CALF[1]] += self.REAR_CALF_OFFSET
        return q

    def _tick(self, cmd, dt):
        self.t += dt
        gyro = self.sim.angvel_b()
        pitch = self._pitch()
        calf_off = float(np.clip(self.CALF_OFFSET
                                 + self.KP_PITCH * (self.PITCH_TARGET - pitch)
                                 - self.KD_PITCH * float(gyro[1]),
                                 -self.CALF_CLIP, self.CALF_CLIP))
        q_spin = self.q_spin15.copy()
        q_spin[self.FRONT_CALF[0]] += calf_off
        q_spin[self.FRONT_CALF[1]] += calf_off
        out = np.zeros(16)

        # unwrapped accumulated yaw
        y = self._yaw_quat(self.sim.data.qpos[3:7])
        dy = (y - self.prev_yaw + np.pi) % (2 * np.pi) - np.pi
        self.yaw += dy
        self.prev_yaw = y

        def wheels(wz):
            d_half = float(np.clip(self.FF_YAW * wz, -self.D_HALF_CLIP, self.D_HALF_CLIP))
            return np.clip(np.array([-d_half, d_half, -d_half, d_half]),
                           -self.DQ_MAX, self.DQ_MAX)

        # ---- entry: A (hold) / B (blend) / C0 (settle with front-calf lift)
        if not self.spin_started and self.t < self.A_HOLD:
            out[:12] = STAND[:12]
            self.phase = "A"
            return out
        if not self.spin_started and self.t < self.A_HOLD + self.B_ENTRY:
            u = (self.t - self.A_HOLD) / self.B_ENTRY
            idx = float(np.clip(u * (len(self.t_entry) - 1), 0, len(self.t_entry) - 1))
            i0 = int(idx); i1 = min(i0 + 1, len(self.t_entry) - 1); f = idx - i0
            out[:12] = self.t_entry[i0] * (1 - f) + self.t_entry[i1] * f
            self.phase = "B"
            return out
        if not self.spin_started and self.t < self.A_HOLD + self.B_ENTRY + self.C0_BLEND:
            u = (self.t - self.A_HOLD - self.B_ENTRY) / self.C0_BLEND
            u = u * u * (3.0 - 2.0 * u)
            extra = self.C0_FC * u + self.C0_TAIL * max(0.0, (u - 0.8) / 0.2)
            base = self.t_entry[-1]
            out[:12] = base + u * (q_spin[:12] - base)
            out[self.FRONT_CALF[0]] = base[self.FRONT_CALF[0]] + u * (q_spin[self.FRONT_CALF[0]] - base[self.FRONT_CALF[0]]) + extra
            out[self.FRONT_CALF[1]] = base[self.FRONT_CALF[1]] + u * (q_spin[self.FRONT_CALF[1]] - base[self.FRONT_CALF[1]]) + extra
            out[8] += self.C0_RC * u     # RL calf tuck during the transition
            out[11] += self.C0_RC * u    # RR calf tuck
            out[7] += self.C0_RT * u
            out[10] += self.C0_RT * u
            self.phase = "C0"
            return out

        # ---- spin: one turn with the yaw-target controller
        if not self.spin_started and (self.yaw < self.YAW_TARGET - 0.02
                                       and self.t < self.A_HOLD + self.B_ENTRY + self.C0_BLEND + 6.5):
            self.phase = "C"
            wz_req = float(np.clip(self.K_YAW * (self.YAW_TARGET - self.yaw),
                                   0.0, self.WZ_MAX))
            self.wz_cmd = wz_req
            out[:12] = q_spin[:12]
            # kd-only wheel servo: a common target offset emulates the common torque
            out[12:] = wheels(wz_req) + self.COMMON_SPEED
            return out
        if not self.spin_started:
            self.spin_started = True
            self.done_t = 0.0
            self.phase = "D"

        # ---- exit: D (spin down) -> E0 (catch) -> E (stand)
        self.done_t += CTRL_DT
        # keep the wheels turning while the body settles: the front-axle support
        # disappears the instant the wheels stop, so decay over 1.5 s instead
        total_exit = self.D_S + self.E0_S + self.E_S
        if self.done_t <= self.D_S:
            # D: hold the spin pose, wheels keep the common offset (t15 c_eff=common)
            self.phase = "D"
            out[:12] = q_spin[:12]
            out[12:] = wheels(0.0) + self.COMMON_SPEED
        elif self.done_t <= self.D_S + self.E0_S:
            # E0: 0.3 s smoothstep spin pose -> official 504.8 s pose
            self.phase = "E0"
            u = float(np.clip((self.done_t - self.D_S) / self.E0_S, 0.0, 1.0))
            u = u * u * (3.0 - 2.0 * u)
            out[:12] = q_spin[:12] + u * (self.t_exit[0] - q_spin[:12])
        elif self.done_t <= self.D_S + self.E0_S + self.E_S:
            # E: replay the official 504.8 -> 506.5 s trajectory
            self.phase = "E"
            u = float(np.clip((self.done_t - self.D_S - self.E0_S) / self.E_S, 0.0, 1.0))
            idx = float(np.clip(u * (len(self.t_exit) - 1), 0, len(self.t_exit) - 1))
            i0 = int(idx); i1 = min(i0 + 1, len(self.t_exit) - 1); f = idx - i0
            out[:12] = self.t_exit[i0] * (1 - f) + self.t_exit[i1] * f
        elif self.done_t <= total_exit + 0.3:
            self.phase = "F"
            out[:12] = self.t_exit[-1]
        else:
            self.phase = "DONE"
            self.done = True
            out[:12] = self.t_exit[-1]
        return out

    FAST_DT = 0.002
    SUBSTEPS = 2

    def step(self, cmd):
        if not hasattr(self, "_fast_on"):
            self._fast_on = False
        if not self._fast_on:
            self._saved_ts = float(self.sim.model.opt.timestep)
            self.sim.set_timestep(0.001)
            self._fast_on = True
        out = np.zeros(16)
        for _ in range(10):
            out = self._tick(cmd, self.FAST_DT)
            self.sim.apply(out)
            self.sim.step(self.SUBSTEPS)
        self.sim.self_stepped = True
        if self.done:
            self.sim.set_timestep(self._saved_ts)
            self._fast_on = False
        return out

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return f"spin {self.phase} yaw={np.degrees(self.yaw):.0f}deg"


class Backflip(Skill):
    """dr199 backflip: phase-clock obs + reference-tape residual + 200/4 landing hold."""

    name = "BACKFLIP"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [2.0] * 4)
    HOLD_FRAME = 60          # 1.2 s: stop the tape here and blend to the stance
    # landing-hold tuning (2026-12-08 diagnostic): kd=4 + 0.3 s blend gave a
    # 0.3 Hz low-damped sway and 40 Nm peak; these are class attributes so the
    # diagnostic can sweep them without editing the FSM.
    # 2026-12-08 tuning: kd6 + 0.6 s target blend + kp ramp 120->200 over 0.8 s.
    # The 1-3 s torque is the quasi-static settling/weight support, not PD
    # damping; these values cut the 0-1 s peak and the 0.3 Hz sway. The color
    # map is now linear so 55% is orange, not red.
    HOLD_KP = 200.0
    HOLD_KP_START = 120.0   # if < HOLD_KP, ramp kp over HOLD_KP_RAMP_S
    HOLD_KP_RAMP_S = 0.8
    HOLD_KD = 6.0
    HOLD_WHEEL_KD = 4.0
    BLEND_S = 0.6
    HOLD_S = 0.35
    # 2026-12-16: hand over to FACTORY_STAND only once the landing blend is done and
    # the robot is actually standing still; previously done became True at pt=HOLD_S
    # (0.35 s, blend only ~60%) while the body was still swaying, and a following
    # action started on the residual motion.  SETTLE_MAX_S bounds the wait.
    SETTLE_UP = 0.95
    SETTLE_OMEGA = 1.0
    SETTLE_SPEED = 0.10
    SETTLE_MAX_S = 1.2
    SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
    RES_CLIP_LEG = 0.19
    RES_CLIP_WHEEL = 6.0
    WHEEL_CLIP = 65.0
    # per-leg joint limits (FL/FR/RL/RR x hip/thigh/calf)
    LO = np.array([-0.785, -2.0, -2.7677] * 4)
    HI = np.array([0.785, 3.492, -0.8133] * 4)

    def enter(self):
        super().enter()
        raw = np.asarray(np.load(self.cfg["backflip_ref"])["targets"], float)
        # the npz rows are per-leg (hip,thigh,calf,foot) x FL,FR,RL,RR,
        # convert to CANON (12 legs then 4 wheels) once
        self.ref = np.stack([perleg_to_canon(r.reshape(4, 4)) for r in raw])
        self.frame = 0
        self.phase = "flip"
        self.pt = 0.0
        self.done = False
        self.last = np.zeros(16, np.float32)
        self.hold_from = STAND[:12].copy()
        # FSM._blend re-applies self.kp/self.kd every tick; the hold phase below
        # writes the designed landing-hold gains into them (before 2026-12-16 it
        # only wrote sim.set_gains, which _blend then overwrote with 55/2)
        self.kp = np.array([55.0] * 12 + [0.0] * 4)
        self.kd = np.array([2.0] * 12 + [2.0] * 4)

    def _obs(self):
        w = self.sim.angvel_b() * 0.25
        g = self.sim.gravity_b()
        x = float(self.frame) / max(1, len(self.ref) - 1)
        ph = np.array([x, np.sin(2.0 * np.pi * x), np.cos(2.0 * np.pi * x)])
        q = self.sim.q16()
        dq = self.sim.dq16() * 0.05
        qrel = q - FLAT_DEFAULT
        qrel[12:] = 0.0
        return np.concatenate([w, g, ph, qrel, dq, self.last]).astype(np.float32)

    def step(self, cmd):
        self.t += CTRL_DT
        if self.phase == "flip":
            obs = self._obs()
            a = np.clip(self.cfg["policy"](obs[None, :]), -100, 100)
            self.last = a.astype(np.float32)
            ref = self.ref[min(self.frame, len(self.ref) - 1)].copy()
            res = a * self.SCALE
            res[:12] = np.clip(res[:12], -self.RES_CLIP_LEG, self.RES_CLIP_LEG)
            res[12:] = np.clip(res[12:], -self.RES_CLIP_WHEEL, self.RES_CLIP_WHEEL)
            tgt = ref + res
            tgt[:12] = np.clip(tgt[:12], self.LO + 0.008, self.HI - 0.008)
            tgt[12:] = np.clip(tgt[12:], -self.WHEEL_CLIP, self.WHEEL_CLIP)
            self.frame += 1
            if self.frame >= self.HOLD_FRAME:
                self.phase = "hold"
                self.pt = 0.0
                self.hold_from = tgt[:12].copy()
                # landing hold uses the official stance gains 200/4 by default;
                # HOLD_KP_START < HOLD_KP softens the impact then stiffens.
                self.sim.set_gains(np.array([self.HOLD_KP_START] * 12 + [0.0] * 4),
                                   np.array([self.HOLD_KD] * 12 + [self.HOLD_WHEEL_KD] * 4))
            return np.asarray(tgt, float)

        # landing hold: blend to the official stance and keep it
        self.pt += CTRL_DT
        kp = self.HOLD_KP
        if self.HOLD_KP_START != self.HOLD_KP:
            u = min(1.0, self.pt / max(self.HOLD_KP_RAMP_S, 1e-3))
            u = u * u * (3.0 - 2.0 * u)
            kp = self.HOLD_KP_START + (self.HOLD_KP - self.HOLD_KP_START) * u
        self.kp = np.array([kp] * 12 + [0.0] * 4)
        self.kd = np.array([self.HOLD_KD] * 12 + [self.HOLD_WHEEL_KD] * 4)
        self.sim.set_gains(self.kp, self.kd)
        a = min(1.0, self.pt / self.BLEND_S)
        a = a * a * (3.0 - 2.0 * a)
        tgt = STAND.copy()
        tgt[:12] = self.hold_from + a * (STAND[:12] - self.hold_from)
        hold_min = max(self.HOLD_S, self.BLEND_S)
        if self.pt > hold_min and not self.done:
            up = float(self.sim.upright())
            om = float(np.linalg.norm(self.sim.angvel_b()))
            sp = float(np.hypot(*np.asarray(self.sim.data.qvel[:2], float)))
            if ((up > self.SETTLE_UP and om < self.SETTLE_OMEGA and sp < self.SETTLE_SPEED)
                    or self.pt > hold_min + self.SETTLE_MAX_S):
                self.done = True
        return tgt

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return f"backflip {self.phase} frame={self.frame}"

class FSM:
    # flip safety (2026-12-16): backflip/sideflip tapes assume a standing start and
    # are handed to FACTORY_STAND only once the robot is really standing.
    FLIP_REST_V = 0.08        # m/s horizontal base speed to launch a flip
    FLIP_REST_UP = 0.90       # upright to launch a flip
    FLIP_SETTLE_S = 0.20      # FACTORY_STAND hold before launching the flip
    FLIP_QUEUE_MAX = 5        # queued consecutive flip requests
    # stair approach alignment + auto-climb (2026-12-16, from the 11:43 GUI log):
    # the up-stair policy falls when entering with >~8 deg yaw error or with lateral
    # offset near the 1.2 m-wide lab stairs, and a small wz command while climbing
    # (even 0.06 rad/s) veers it off; slowing/reversing on the steps stalls it.
    # So: align yaw + centre laterally on the approach, and once the stair mode is
    # active keep a steady forward 1.0 m/s straight until the platform.
    STAIR_VX = 1.0
    STAIR_ALIGN = True

    def __init__(self, sim, skills, start="FACTORY_STAND"):
        self.sim = sim
        self.skills = skills
        self.name = start
        self.cmd = np.zeros(3)
        self.accel = np.array([4.0, 3.0, 6.0])
        self.decel = np.array([5.0, 3.0, 6.0])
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
        self.walk_moved = False
        self.flip_arm = None      # requested BACKFLIP/SIDEFLIP waiting for rest
        self.flip_queue = []      # flip requests queued behind the running flip
        self.settle_t = 0.0
        self.stand_arm = False    # O while walking: brake first, then FACTORY_STAND
        self.stair_locked = False  # auto-climbing the steps (ignore reverse / slow / turn)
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

    # -- flip request handling -------------------------------------------
    def _flip_busy(self):
        return (self.name in ("BACKFLIP", "SIDEFLIP")
                and not getattr(self.skills[self.name], "done", False))

    def request(self, name):
        """User-initiated state request.

        BACKFLIP/SIDEFLIP safety (fix for consecutive-action falls):
        * the tapes/landing holds assume a standing start, so a flip is armed and
          launched only after the robot has been braked to rest inside FACTORY_STAND
          (a walk momentum or the previous flip's residual motion used to carry into
          the flip and tip it over);
        * requests arriving while a flip is still running are queued instead of
          interrupting it (switching mid-flip resets the legs and drops the robot);
        * any other state request while a flip is running is ignored (except PASSIVE
          and reset); requesting another state while armed cancels the flip.
        """
        if name in ("BACKFLIP", "SIDEFLIP"):
            if self.name == "PASSIVE" and not self._flip_busy():
                print(f"[flip] passive, ignored {name} (getup first)", flush=True)
                return
            if self._flip_busy() or self.flip_arm is not None:
                if self.flip_arm == name and not self._flip_busy():
                    return
                if len(self.flip_queue) < self.FLIP_QUEUE_MAX:
                    self.flip_queue.append(name)
                    print(f"[flip] queued {name} (#{len(self.flip_queue)})", flush=True)
                else:
                    print(f"[flip] queue full, ignored {name}", flush=True)
                return
            self.flip_arm = name
            self.stand_arm = False
            self.settle_t = 0.0
            print(f"[flip] arm {name}: brake -> FACTORY_STAND -> flip", flush=True)
            return
        if self.name == "FLATWALK" and self.stair_locked and name != "PASSIVE":
            print(f"[stair] climbing, ignored request {name}", flush=True)
            return
        if self._flip_busy():
            if name == "PASSIVE":
                self.flip_arm = None
                self.flip_queue.clear()
                self.settle_t = 0.0
                self.switch(name)
            else:
                print(f"[flip] busy, ignored request {name}", flush=True)
            return
        if self.flip_arm is not None or self.flip_queue:
            self.flip_arm = None
            self.flip_queue.clear()
            self.settle_t = 0.0
            print("[flip] disarmed", flush=True)
        if name == "FACTORY_STAND" and self.name == "FLATWALK":
            # stopping by switching stance mid-stride tips the robot; let FLATWALK
            # brake in place first, then engage FACTORY_STAND at rest
            sp = float(np.hypot(*np.asarray(self.sim.data.qvel[:2], float)))
            if sp > self.FLIP_REST_V or float(self.sim.upright()) < self.FLIP_REST_UP:
                self.stand_arm = True
                print("[stand] brake in FLATWALK -> FACTORY_STAND at rest", flush=True)
                return
        self.stand_arm = False
        self.switch(name)

    def _flip_arm_step(self):
        """One tick of the flip arming state machine (cmd is already forced to 0)."""
        up = float(self.sim.upright())
        sp = float(np.hypot(*np.asarray(self.sim.data.qvel[:2], float)))
        om = float(np.linalg.norm(self.sim.angvel_b()))
        if self.name not in ("FACTORY_STAND", "FLATWALK") or self._flip_busy():
            self.settle_t = 0.0
            return
        if not (sp < self.FLIP_REST_V and up > self.FLIP_REST_UP and om < 1.0):
            self.settle_t = 0.0
            return
        if self.name != "FACTORY_STAND":
            # engaged FIXED_STAND first, then launch after FLIP_SETTLE_S
            self.switch("FACTORY_STAND")
            self.settle_t = 0.0
            return
        self.settle_t += CTRL_DT
        if self.settle_t >= self.FLIP_SETTLE_S:
            want, self.flip_arm = self.flip_arm, None
            self.settle_t = 0.0
            print(f"[flip] launch {want} (rest v={sp:.2f}, stand {self.FLIP_SETTLE_S:.2f}s)", flush=True)
            self.switch(want)

    # -- stair approach / climb assist -----------------------------------
    def _yaw(self):
        w, x, y, z = self.sim.data.qpos[3:7]
        return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

    def _stair_context(self):
        """Return (phase, axis, lat_err_left, yaw_err) for the nearest stair flight.

        phase: 'approach' (in front of the first step) or 'steps' (on the flight);
        axis: world heading of the flight (+x for lab / flight B / flight C,
        +y for the old stone steps); lat_err_left: offset of the robot from the
        flight centreline along its body-left direction.
        """
        p = self.sim.base_pos()
        x = float(p[0]); y = float(p[1]); yaw = self._yaw()

        def wrap(a):
            return float(np.arctan2(np.sin(a), np.cos(a)))

        def mk(axis, cx, cy, phase):
            err_left = -(x - cx) * np.sin(axis) + (y - cy) * np.cos(axis)
            return phase, axis, err_left, wrap(yaw - axis)

        # lab stairs (flight A): steps x 1.0..2.2, platform 2.2..2.6, centre y=-3.0
        if abs(y + 3.0) <= (0.62 if x <= 0.70 else 0.82):
            if -1.80 <= x <= 0.70:
                return mk(0.0, 0.0, -3.0, "approach")
            if 0.70 < x <= 2.35:
                return mk(0.0, 0.0, -3.0, "steps")
        # flight B: bumps -10.0..-9.57, steps -9.35..-8.45, platform -8.3..-7.5, centre y=-2.0
        if abs(y + 2.0) <= (0.68 if x <= -9.60 else 0.90):
            if -12.20 <= x <= -9.60:
                return mk(0.0, 0.0, -2.0, "approach")
            if -9.60 < x <= -8.02:
                return mk(0.0, 0.0, -2.0, "steps")
        # flight C: centre y=-6.2
        if abs(y + 6.2) <= (0.68 if x <= -9.60 else 0.90):
            if -12.20 <= x <= -9.60:
                return mk(0.0, 0.0, -6.2, "approach")
            if -9.60 < x <= -8.02:
                return mk(0.0, 0.0, -6.2, "steps")
        # old stone steps: 10/20/30 cm, x -4.5..-3.9, ascend +y from y=0.7 to 3.7
        if abs(x + 4.2) <= (0.58 if y <= 0.45 else 0.80):
            if -0.90 <= y <= 0.45:
                return mk(np.pi / 2, -4.2, 0.0, "approach")
            if 0.45 < y <= 4.55:
                return mk(np.pi / 2, -4.2, 0.0, "steps")
        return None

    def _stair_assist(self, target):
        """Align the robot in front of a flight; once on the steps drive straight.

        * approach: steer yaw -> flight axis, centre laterally, slow down while the
          yaw error is still large; user forward stick is required (vx >= 0.2) and
          intentional turns/strafes (|wz| > 0.45, |vy| > 0.45) disable the assist;
        * steps (stair mode active or just entered): forward >= STAIR_VX, no wz,
          gentle lateral centring -> no reverse-off-the-step, no turn-off-the-side,
          no stall from releasing the stick; user can still go faster (up to 1.2).
        """
        if not self.STAIR_ALIGN or self.name != "FLATWALK":
            self.stair_locked = False
            return target
        out = np.asarray(target, float).copy()
        ctx = self._stair_context()
        if ctx is None:
            self.stair_locked = False
            return out
        phase, axis, err_left, yaw_err = ctx
        sk = self.skills["FLATWALK"]
        m0 = float(getattr(sk, "memory", np.zeros(4))[0])
        ux, uy, uz = out
        if phase == "steps" and (m0 > 0.0 or self.stair_locked):
            # on the steps: steady forward, no turn, gentle centring; never reverse
            self.stair_locked = True
            out[0] = max(ux, self.STAIR_VX)
            out[1] = float(np.clip(-1.2 * err_left, -0.15, 0.15))
            out[2] = 0.0
        elif (phase == "approach" or (phase == "steps" and not self.stair_locked)) and m0 <= 0.0:
            # in front of the first step: align & centre; creep/rotate when the yaw
            # error is large (covers starts only 10-25 cm before the step)
            self.stair_locked = False
            if (ux >= 0.20 and abs(uz) <= 0.45 and abs(uy) <= 0.45
                    and abs(yaw_err) <= 0.55):
                out[0] = ux if abs(yaw_err) <= 0.12 else min(ux, 0.12)
                out[1] = float(np.clip(-1.8 * err_left, -0.40, 0.40))
                out[2] = float(np.clip(-2.6 * yaw_err, -0.60, 0.60))
        else:
            self.stair_locked = self.stair_locked and phase == "steps"
        return out

    def _stand_arm_step(self):
        if self.name != "FLATWALK":
            self.stand_arm = False
            return
        up = float(self.sim.upright())
        sp = float(np.hypot(*np.asarray(self.sim.data.qvel[:2], float)))
        om = float(np.linalg.norm(self.sim.angvel_b()))
        if sp < self.FLIP_REST_V and up > self.FLIP_REST_UP and om < 1.0:
            self.stand_arm = False
            print(f"[stand] rest v={sp:.2f} -> FACTORY_STAND", flush=True)
            self.switch("FACTORY_STAND")

    def switch(self, name, blend=None, _direct=False):
        # already in that state: never re-enter (re-entering resets the command
        # shaper to 0 and makes the motion stutter)
        if name == self.name:
            return
        # pressing 2 enters the flat-walk policy directly (no FIXED_STAND state);
        # the pose reset that this needs is done inside FlatWalk.enter
        self.pending = None
        if blend is None:
            # the flip must reach 55/2 immediately: a gain ramp here happens exactly
            # during the launch phase and the legs are too soft to jump
            blend = (0.0 if (name in ("BACKFLIP", "SIDEFLIP") or name.startswith("STUNT"))
                     else 3.0 if name == "FACTORY_STAND"
                     else 1.5 if name in ("FLATWALK", "BIPED_LAND") else 0.8)
        sk = self.skills[name]
        # the trick tapes and the backflip reference all start from the official
        # stand pose: normalise the legs so the first frame does not yank them
        if name in ("FLATWALK", "TRICKS", "BACKFLIP", "SIDEFLIP"):
            self._reset_legs_to_stand()
        self.kp_from = np.asarray(self.kp_cur, float).copy()
        self.kd_from = np.asarray(self.kd_cur, float).copy()
        # entry_q: legs are position targets (blend from current q); wheel slots are
        # VELOCITY targets (rad/s), NOT qpos angles.  Using qpos[12:] here (old bug)
        # made the blend drive the wheels at their accumulated angle: left/right wheels
        # differ after a flip (e.g. -2/+4 rad) and walking leaves ~4 rad of angle, so
        # every handover (especially flip -> FACTORY_STAND and walk -> FACTORY_STAND)
        # lurched or squirmed differentially.  Wheels therefore enter the blend at 0
        # (target velocity 0) -> the new state brakes/starts from rest cleanly.
        self.entry_q = self.sim.q16().copy()
        self.entry_q[12:] = 0.0
        self.blend_s = float(blend)
        self.blend_t = 0.0
        sk.enter()
        if getattr(sk, "entry_q", None) is not None:
            self.entry_q = np.asarray(sk.entry_q, float).copy()
        self.name = name
        self.state_t = 0.0
        self.walk_moved = False
        self.cmd[:] = 0.0
        self.sim.clear_solver() if hasattr(self.sim, "clear_solver") else None

    def _blend(self, out):
        if self.blend_s <= 0 or self.blend_t >= self.blend_s:
            # blend finished (or disabled): still apply the skill's current gains,
            # otherwise per-phase gain changes (e.g. side-flip hold 55->120->200)
            # would never reach the simulator
            sk = self.skills[self.name]
            self.kp_cur = np.asarray(sk.kp, float)
            self.kd_cur = np.asarray(sk.kd, float)
            self.sim.set_gains(self.kp_cur, self.kd_cur)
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
        sk_flat = self.skills.get("FLATWALK")
        if ((self.name == "FLATWALK" or self.name == "FACTORY_STAND")
                and getattr(sk_flat, "OWN_SHAPER", False)):
            # skill owns feedback + command shaper; only the request envelope
            # is enforced here: v398 capability vx -0.8..+1.2, vy +-0.4, wz +-0.8
            lim = sk_flat.LIMITS
            lo = getattr(sk_flat, "LIMITS_LO", -lim)
            self.cmd = np.clip(target, lo, lim)
            return self.cmd
        if ((self.name == "FLATWALK" or self.name == "FACTORY_STAND")
                and getattr(sk_flat, "LIMITS", None) is not None):
            # y21 flat envelope: vx +-0.4 / vy +-0.2 / wz +-0.4
            lim = sk_flat.LIMITS
            target = np.clip(target, -lim, lim)
        else:
            # contract envelope (flatstep: vx 1.6 / vy 0.6 / wz 1.6)
            target[0] = float(np.clip(target[0], -0.8, 1.2))
            target[1] = float(np.clip(target[1], -0.6, 0.6))
            target[2] = float(np.clip(target[2], -1.2, 1.2))
        accel = np.where(np.abs(target) > np.abs(self.cmd), self.accel, self.decel)
        step = accel * CTRL_DT
        self.cmd += np.clip(target - self.cmd, -step, step)
        self.cmd[np.abs(self.cmd) < 0.008] = 0.0
        return self.cmd

    def step(self, target_cmd):
        self.state_t += CTRL_DT
        self.getup_cool = max(0.0, self.getup_cool - CTRL_DT)
        target_cmd = self._stair_assist(target_cmd)
        cmd = self.shape(target_cmd)
        # flip arming: brake to rest, sit in FACTORY_STAND, then launch
        if self.flip_arm is not None:
            cmd = self.shape(self._stair_assist(np.zeros(3)))
            self._flip_arm_step()
        elif self.stand_arm:
            cmd = self.shape(self._stair_assist(np.zeros(3)))
            self._stand_arm_step()
        # a pending policy only starts once a non-zero command arrives
        if self.pending and self.state_t >= 1.5:
            if self.pending != "FLATWALK" or float(np.abs(cmd).max()) > 0.01:
                want, self.pending = self.pending, None
                self.switch(want, _direct=True)
        # a movement command while standing idle starts the flat-walk policy
        if (self.name == "FACTORY_STAND" and float(np.abs(cmd).max()) > 0.02
                and self.flip_arm is None):
            self.switch("FLATWALK")
            cmd = self.shape(target_cmd)
        sk = self.skills[self.name]
        out = sk.step(cmd)
        out = self._blend(out)
        # fall guard
        _guard_exempt = (self.name in ("PASSIVE", "GETUP", "BACKFLIP", "SIDEFLIP", "SPIN")
                         or self.name.startswith("STUNT"))
        _tilt_stop = (self.name == "FLATWALK"
                      and (float(self.sim.upright()) < 0.53
                           or getattr(sk, "fallen", False)))
        if _tilt_stop:
            self.fall_t = 0.0
            self.flip_arm = None
            self.flip_queue.clear()
            self.settle_t = 0.0
            self.stand_arm = False
            self.stair_locked = False
            print("[guard] tilt stop -> PASSIVE", flush=True)
            self.switch("PASSIVE", blend=0.0)
            out = self.skills[self.name].step(cmd)
        if not _guard_exempt and not _tilt_stop:
            if float(self.sim.upright()) < 0.45:
                self.fall_t += CTRL_DT
            else:
                self.fall_t = 0.0
            if self.fall_t > 0.4:
                self.fall_t = 0.0
                self.flip_arm = None
                self.flip_queue.clear()
                self.settle_t = 0.0
                self.stand_arm = False
                self.stair_locked = False
                print("[guard] fall detected -> PASSIVE", flush=True)
                self.switch("PASSIVE", blend=0.0)
                out = self.skills[self.name].step(cmd)
        nxt = self.skills[self.name].auto_next()
        # zero command while walking -> official stand (requirement).
        # Exception: y22 lab modes (stairs -81 / slope -145) — the graph's own
        # parking/hold branches (flat.onnx) keep the robot standing on the steps
        # or on the ramp; switching to FACTORY_STAND (symmetric 200/4 stand pose)
        # mid-stairs tips the robot over and on the ramp it rolls downhill.
        _mode_name = getattr(self.skills["FLATWALK"], "mode_name", None)
        _hold_zero = (self.name == "FLATWALK"
                      and getattr(self.skills["FLATWALK"], "HOLD_ON_ZERO", False))
        if nxt is None and self.name == "FLATWALK" and not _hold_zero:
            if float(np.abs(cmd).max()) > 0.02:
                self.walk_moved = True
            if not self.walk_moved:
                self.zero_t = 0.0       # pressing 2 alone keeps standing here
            elif float(np.abs(cmd).max()) < 0.01:
                self.zero_t += CTRL_DT
            else:
                self.zero_t = 0.0
            if self.zero_t > 0.3:
                nxt = "FACTORY_STAND"
        elif _hold_zero:
            self.zero_t = 0.0
        if nxt:
            self.switch(nxt)
            if nxt == "FACTORY_STAND" and self.flip_queue:
                self.flip_arm = self.flip_queue.pop(0)
                self.settle_t = 0.0
                print(f"[flip] next queued -> {self.flip_arm}", flush=True)
            out = self.skills[self.name].step(cmd)
        return out


# --------------------------------------------------------------------------
class MotionLog:
    """Per-tick motion log for debugging (CSV, one row per 20 ms policy tick)."""

    HEADER = (["t", "state", "cmd_vx", "cmd_vy", "cmd_wz", "x", "y", "z",
               "upright", "gx", "gy", "gz"]
              + [f"q{i}" for i in range(16)] + [f"dq{i}" for i in range(16)]
              + [f"tau{i}" for i in range(16)])

    def __init__(self, path, sim):
        self.path = Path(path)
        self.f = self.path.open("w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(self.HEADER)
        self.sim = sim
        self.on = True
        self.rows = 0

    def write(self, t, fsm, cmd):
        if not self.on:
            return
        sim = self.sim
        q = sim.q16()
        dq = sim.dq16()
        tau = sim.display_torque()
        g = sim.gravity_b()
        p = sim.base_pos()
        self.w.writerow(
            [round(float(t), 3), fsm.name]
            + [round(float(x), 4) for x in cmd]
            + [round(float(x), 4) for x in p]
            + [round(float(sim.upright()), 4)]
            + [round(float(x), 4) for x in g]
            + [round(float(x), 4) for x in q]
            + [round(float(x), 4) for x in dq]
            + [round(float(x), 3) for x in tau])
        self.rows += 1

    def close(self):
        try:
            self.f.close()
            print(f"[log] {self.rows} rows -> {self.path}", flush=True)
        except Exception:
            pass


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


def load_policy_mem(path):
    """Load a 2-in/2-out memory policy (y21: obs[1,342]+memory[1,4] ->
    action[1,16]+next_memory[1,4])."""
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
    outs = [o.name for o in sess.get_outputs()]
    obs_name = "obs" if "obs" in ins else ins[0]
    mem_name = "memory" if "memory" in ins else ins[1]
    act_name = "action" if "action" in outs else outs[0]
    nxt_name = "next_memory" if "next_memory" in outs else outs[1]

    def run(obs, mem):
        res = sess.run([act_name, nxt_name],
                       {obs_name: np.asarray(obs, np.float32),
                        mem_name: np.asarray(mem, np.float32)})
        return np.asarray(res[0], np.float32)[0], np.asarray(res[1], np.float32)[0]
    run.inputs = ins
    run.outputs = outs
    return run

# ---------------------------------------------------------------------------
# AnyMotion skill library + key-combo palette (2026-12-16)
#   keyboard: y + 编号(1-104) + 回车 -> AnyMotion official skills (own window, official mjlab scene)
#             ? 列表；Esc / 其它字母 取消；Backspace 退格；gamepad R3 = 重放上一次
#   Stunt42 (the 42/6 mimic-run library) was removed 2026-12-16: it had only been
#   checked for a stable final state, not for the intermediate motion.
# ---------------------------------------------------------------------------
# Gamepad combo (2026-12-16): hold R2 = AnyMotion; R2 + □ △ ○ × L1 R1 -> these indexes
# (1-based order of assets/anymotion/clips.json); R2 + d-pad prev/next/family; R3 repeat.
ANYMOTION_PAD = (2, 100, 103, 1, 3, 96)


class MimicCombo:
    PREFIX = {"y": "anymotion"}

    def __init__(self):
        self.reset()

    def reset(self):
        self.mode = None
        self.buf = ""
        self.pending_skip = 0

    @property
    def active(self):
        return self.mode is not None

    def start(self, mode):
        self.mode = mode
        self.buf = ""

    def feed(self, ch):
        """Feed one raw char.  Returns an action dict, or None when the key is not ours."""
        if self.pending_skip > 0:            # swallow the tail of an ESC [ A / ESC O P sequence
            self.pending_skip -= 1
            return None
        if not self.active:
            if ch in self.PREFIX:
                self.start(self.PREFIX[ch])
                return {"type": "start", "mode": self.mode}
            return None
        mode = self.mode
        if ch in ("\r", "\n"):
            buf = self.buf
            self.reset()
            if not buf:
                return {"type": "cancel"}
            return {"type": "run", "mode": mode, "index": int(buf)}
        if ch.isdigit():
            if len(self.buf) < 3:
                self.buf += ch
            return {"type": "buf", "mode": mode, "buf": self.buf}
        if ch in ("\x7f", "\b"):
            self.buf = self.buf[:-1]
            return {"type": "buf", "mode": mode, "buf": self.buf}
        if ch == "\x1b":
            self.reset()
            self.pending_skip = 2
            return {"type": "cancel"}
        if ch == "?":
            self.reset()
            return {"type": "list", "mode": mode}
        self.reset()
        return {"type": "cancel"}


def load_mimic_indexes(root):
    """Load the AnyMotion 104-clip index (None if absent)."""
    root = Path(root)
    try:
        return {"anymotion": json.loads((root / "assets" / "anymotion" / "clips.json").read_text(encoding="utf-8"))}
    except Exception:
        return {"anymotion": None}


def find_anymotion_clip(an, idx):
    if not an:
        return None
    for c in an.get("clips", []):
        if int(c.get("index", -1)) == int(idx):
            return c
    return None


def print_anymotion_clips(an, file=None):
    f = file or sys.stdout
    if not an:
        print("[mimic] assets/anymotion/clips.json 缺失", file=f)
        return
    print("[mimic] AnyMotion 官方 as2w（104 技能；y+编号+回车；官方 best.pt / Release ONNX 均 104/104 strict）：", file=f)
    for c in an.get("clips", []):
        print(f"  {c['index']:3d}  {c['family']:<10} {c['clip']:<34} {c['frames']:>3}f", file=f)


def load_anymotion_core(root):
    """Import tools/anymotion_core.py (shared AnyMotion contract + official-robot player)."""
    tools = str(Path(root) / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    import anymotion_core
    return anymotion_core


class AnyMotionWorld:
    """AnyMotion official skills played INSIDE the FSM world/viewer (2026-12-16).

    FSM model = flat/as2w_scene_any.xml: our world map + our Y23 robot + the official
    mjlab AS2W robot (`robot/*`).  While a clip runs:
      * options switch to the official contract (dt 0.005 implicitfast, iterations 10,
        ls_iterations 20, tolerance 1e-8) and the ground friction to 1.0;
      * our robot keeps standing (FSM FACTORY_STAND, kp200/kd4);
      * the official robot is teleported to a clear pad in the world map and driven by
        the AnyMotion policy (obs_hist 10x60 + goal 470 -> action 16, PMSM clip every
        5 ms; 4 substeps per 50 Hz frame);
      * the SAME viewer stays open (camera follows the official robot); after the clip
        the official robot is parked far away with contacts off, options/friction are
        restored, the camera returns to our robot and the FSM continues in FACTORY_STAND.
    Long-horizon use: further triggers (keyboard y+idx, gamepad R2 combos, R3, y0) are
    queued (<= QUEUE_MAX); z / L2+R3 toggles looping the current clip; a user state /
    flip / movement request aborts the whole AnyMotion session (queue+loop cleared).
    """
    PAD_CANDIDATES = ((6.0, -8.0), (4.6, -7.2), (6.6, -5.8), (3.6, -8.8), (7.2, -9.0), (-6.6, -8.4))
    MIN_PAD_DIST = 2.2
    QUEUE_MAX = 24
    START_REST_V = 0.08
    START_UP = 0.90

    def __init__(self, root, sim, fsm):
        self.root = Path(root)
        self.sim = sim
        self.fsm = fsm
        self.ready = False
        self.error = ""
        self.core = None
        self.player = None
        self.active = False
        self.queue = []
        self.loop = False
        self.last = None
        self.cur = None
        self.cursor = 2            # selection cursor for R2+←/→ / R2+↑/↓
        self.suppress_move = False
        self.pad = None
        self._entered = False
        self.stats = {"runs": 0, "full": 0, "strict": 0}
        self.results = []
        self._ground = None
        try:
            self.sim.model.joint("robot/root")     # combined map must contain the official robot
        except Exception:
            self.error = ("当前地图不含 AnyMotion 官方机器人（需默认 flat/as2w_scene_any.xml；"
                          "--model flat/as2w_scene.xml 时 AnyMotion 不可用）")
            return
        try:
            self.core = load_anymotion_core(self.root)
            self.player = self.core.OfficialAnyMotion(mujoco, sim.model, sim.data, self.root)
            self._ground = int(sim.model.geom("ground").id)
            sim.set_official_robot(False)
            self.player.park()
            self.ready = True
        except Exception as e:
            self.error = f"AnyMotion 初始化失败: {type(e).__name__}: {e}"
            self.core = None
            self.player = None

    # ---- helpers
    def clip_info(self, idx):
        return self.player.clip_info(idx) if self.ready else None

    def busy(self):
        return bool(self.active or self.queue)

    def _pick_pad(self):
        p = self.sim.base_pos()
        for c in self.PAD_CANDIDATES:
            if (c[0] - p[0]) ** 2 + (c[1] - p[1]) ** 2 >= self.MIN_PAD_DIST ** 2:
                return c
        return self.PAD_CANDIDATES[0]

    def _force_stand_gains(self):
        fsm, sim = self.fsm, self.sim
        sk = fsm.skills["FACTORY_STAND"]
        fsm.kp_cur = np.asarray(sk.kp, float).copy()
        fsm.kd_cur = np.asarray(sk.kd, float).copy()
        fsm.kp_from = fsm.kp_cur.copy()
        fsm.kd_from = fsm.kd_cur.copy()
        fsm.blend_s = 0.0
        fsm.blend_t = 0.0
        sim.set_gains(fsm.kp_cur, fsm.kd_cur)

    # ---- requests / queue / loop
    def request(self, idx, front=False):
        if not self.ready:
            print(f"[anymotion] 不可用: {self.error}", flush=True)
            return False
        info = self.player.clip_info(idx)
        if info is None:
            print(f"[anymotion] 编号无效: {idx}（y? 看列表）", flush=True)
            return False
        self.cursor = int(idx)
        if len(self.queue) >= self.QUEUE_MAX:
            print(f"[anymotion] 队列已满（{self.QUEUE_MAX}），忽略 #{idx}", flush=True)
            return False
        (self.queue.insert(0, int(idx)) if front else self.queue.append(int(idx)))
        where = "queued" if self.active else "排队"
        print(f"[anymotion] {where} #{idx} {info['clip']} ({info['family']}, {info['frames']}f)  "
              f"queue={len(self.queue)} loop={'on' if self.loop else 'off'}"
              + ("" if self.active else "  (站定后开始)"), flush=True)
        return True

    def toggle_loop(self):
        if not self.ready:
            print(f"[anymotion] 不可用: {self.error}", flush=True)
            return
        self.loop = not self.loop
        if self.loop and not self.active and not self.queue:
            self.queue.append(int(self.last or self.cursor or 2))
        print(f"[anymotion] loop {'ON（循环当前/队列；z 或 L2+R3 关闭）' if self.loop else 'OFF'}"
              + (f"  start #{self.queue[0]}" if self.loop and not self.active and self.queue else ""),
              flush=True)

    def repeat_last(self):
        if not self.ready:
            print(f"[anymotion] 不可用: {self.error}", flush=True)
            return
        self.request(self.last or self.cursor)

    def _start_next(self):
        if not self.queue:
            return False
        idx = int(self.queue.pop(0))
        pad = self._pick_pad()
        try:
            self._force_stand_gains()
            if not self.active:
                self.sim.set_official_robot(True)
                self.player.enter_mode(self._ground)
                self._entered = True
            info = self.player.place(idx, pad)
        except Exception as e:
            print(f"[anymotion] 启动失败 #{idx}: {type(e).__name__}: {e}", flush=True)
            self.queue.clear()
            self._exit(clear=False)
            return False
        self.active = True
        self.cur = idx
        self.last = idx
        self.pad = pad
        print(f"[anymotion] start #{idx} {info['clip']} ({info['family']}, {info['frames']}f) "
              f"at pad {pad}  queue={len(self.queue)} loop={'on' if self.loop else 'off'}", flush=True)
        return True

    def _exit(self, clear=True):
        if self._entered or self.active:
            try:
                self.sim.set_official_robot(False)
                self.player.leave_mode()
                self.player.park()
            except Exception as e:
                print(f"[anymotion] 退出清理异常: {type(e).__name__}: {e}", flush=True)
        self.active = False
        self._entered = False
        self.cur = None
        if clear:
            self.queue.clear()
            self.loop = False

    def abort(self, clear=True, reason=""):
        if not self.ready:
            return
        if self.active or self.busy():
            print(f"[anymotion] abort{f' ({reason})' if reason else ''}  queue={len(self.queue)} "
                  f"loop={'on' if self.loop else 'off'}", flush=True)
        self._exit(clear=clear)

    # ---- main-loop hooks
    def poll(self, c=None):
        """Waiting: brake to stand if needed, start the queue once our robot is at rest."""
        if not self.ready or self.active or not self.queue:
            return
        fsm, sim = self.fsm, self.sim
        up = float(sim.upright())
        sp = float(np.hypot(*np.asarray(sim.data.qvel[:2], float)))
        if fsm.name == "FACTORY_STAND" and fsm.flip_arm is None and not fsm._flip_busy() \
                and sp < self.START_REST_V and up > self.START_UP:
            self._start_next()
        elif fsm.name == "FLATWALK" and not fsm.stair_locked and fsm.flip_arm is None \
                and not fsm._flip_busy() and not fsm.stand_arm:
            fsm.request("FACTORY_STAND")     # brake first; stand_arm -> FACTORY_STAND
        # other states (flip / getup / tricks / passive): wait for FACTORY_STAND

    def tick(self):
        """One 50 Hz frame while active: hold our robot + 4 official 5 ms substeps."""
        fsm, sim = self.fsm, self.sim
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        d = sim.data
        self.player.begin_frame()
        for _ in range(self.player.meta["dec"]):
            d.ctrl[sim.act] = sim._torque()
            self.player.pre_step()
            mujoco.mj_step(sim.model, d)
            self.player.post_step()
        done = self.player.end_frame()
        if fsm.name != "FACTORY_STAND" or float(sim.upright()) < 0.80:
            print(f"[anymotion] abort: our robot state={fsm.name} upright={float(sim.upright()):.2f}",
                  flush=True)
            self._exit(clear=True)
            return False
        if not done:
            return True
        m = self.player.metrics
        info = self.player.clip_info(self.cur)
        self.stats["runs"] += 1
        self.stats["full"] += int(bool(m["full"]))
        self.stats["strict"] += int(bool(m["task_success"]))
        row = dict(clip=info["clip"], family=info["family"], index=int(self.cur),
                   full=bool(m["full"]), strict=bool(m["task_success"]),
                   drot=round(m["drot"], 3), ori_end=round(m["ori_end"], 3),
                   z_max=round(m["z_max"], 4), xy_end=round(m["xy_end"], 4),
                   env=m["pmsm"]["max_pmsm_env"])
        self.results.append(row)
        print(f"[anymotion] done #{self.cur} {info['clip']}: full={row['full']} strict={row['strict']} "
              f"drot={row['drot']} ori_end={row['ori_end']} z_max={row['z_max']} "
              f"xy_end={row['xy_end']} env={row['env']}  | runs={self.stats['runs']} "
              f"strict={self.stats['strict']} queue={len(self.queue)} loop={'on' if self.loop else 'off'}",
              flush=True)
        if self.loop:
            self.queue.append(self.cur)
        if self.queue:
            self._start_next()
            return True
        self._exit(clear=False)
        return False

    def cam_target(self):
        if not self.active:
            return self.sim.base_pos()
        p = self.player.d.qpos[self.player.rq:self.player.rq + 3]
        return p


def build(args):
    root = Path(args.root)
    model = getattr(args, "model", "flat/as2w_scene_any.xml")
    sim = Sim(root / model)
    cfg = {"auto_glide": not args.no_auto_glide, "trick": args.trick,
           "root": str(root),
           "backflip_ref": str(root / "assets" / "backflip-reference.npz")}
    _mimic = load_mimic_indexes(root)
    cfg["mimic_index"] = _mimic

    def pol(name):
        return load_policy(root / "policies" / f"{name}.onnx")

    def mk(cls, name):
        return cls(sim, dict(cfg, policy=pol(name)))

    # flat policy: v449 (default, L28/D6 + entry patch + soft gate) / v448 / v447 / v446 / v441 / v439 /
    #              v398 (legacy) / y22 / y21 / old flatstep
    _flat_choice = getattr(args, "flat_policy", "v449")
    _flat_kw = {"mode_s": 0.0,
                "lateral_feedback": not getattr(args, "no_lateral_feedback", False)}
    y23 = {"v441": ("v441", "v441-sim-r1"),
           "v446": ("v446", "v446-L28-D6"),
           "v447": ("v447", "v447-L28-D6 entry patch"),
           "v448": ("v448", "v448-L28-D6 roll-gate"),
           "v449": ("v449", "v449-L28-D6 soft-gate"),
           "v439": ("v439", "v439 baseline"),
           "v398": ("v398", "v398-r1 legacy")}
    # graph-external heading assist: v441/v439 package runs the raw graph with
    # no heading aid -> default OFF; v398 package defaulted to ON; --heading-assist
    # / --no-heading-assist override.
    _hdg = bool(getattr(args, "heading_assist", False)
                or (_flat_choice == "v398" and not getattr(args, "no_heading_assist", False)))
    if getattr(args, "no_heading_assist", False):
        _hdg = False
    if _flat_choice in y23:
        _pname, _label = y23[_flat_choice]
        _flat = FlatWalkY23(sim, dict(cfg, heading_assist=_hdg, policy_name=_label,
                                      policy_mem=load_policy_mem(root / "policies" / f"{_pname}.onnx")))
    elif _flat_choice == "y22":
        _flat = FlatWalkY22(sim, dict(cfg, **{k: v for k, v in _flat_kw.items()},
                                      policy_mem=load_policy_mem(root / "policies" / "y22_kd1.onnx")))
    elif _flat_choice == "y21":
        _flat = FlatWalkY22(sim, dict(cfg, **{k: v for k, v in _flat_kw.items()},
                                      policy_mem=load_policy_mem(root / "policies" / "y21.onnx")))
    else:
        _flat = mk(FlatWalk, "flatstep")

    skills = {
        "PASSIVE": Passive(sim, cfg),
        "FACTORY_STAND": FactoryStand(sim, cfg),
        "GETUP": mk(GetUp, "getup"),
        "FLATWALK": _flat,
        "FLATWALK_OLD": mk(FlatWalk, "flatstep"),
        "TRICKS": Tricks(sim, cfg),
        "BACKFLIP": mk(Backflip, "backflip"),
        "SPIN": Spin(sim, cfg),
        "SIDEFLIP": SideFlip(sim, cfg),
        "STUNT": StuntMimic(sim, dict(cfg, policy=pol("stunt"), stunt_ref="Q2Q_jump")),
        "STUNT2": StuntMimic(sim, dict(cfg, policy=pol("stunt2"), stunt_ref="Q2Q_back360")),
        "STUNT3": StuntMimic(sim, dict(cfg, policy=pol("stunt3"), stunt_ref="Q2Q_left360")),
        "STUNT4": StuntMimic(sim, dict(cfg, policy=pol("stunt4"), stunt_ref="Q2H_back450")),
        "STUNT5": StuntMimic(sim, dict(cfg, policy=pol("stunt5"), stunt_ref="Q2F_front450")),
        "STUNT6": StuntMimic(sim, dict(cfg, policy=pol("stunt6"), stunt_ref="Q2F_front450_opt2")),
        "STUNT7": StuntMimic(sim, dict(cfg, policy=pol("stunt_q2h"), stunt_ref="Q2H")),
        "STUNT8": StuntMimic(sim, dict(cfg, policy=pol("stunt_h2q"), stunt_ref="H2Q")),
        "STUNT9": StuntMimic(sim, dict(cfg, policy=pol("stunt_h2qjump"), stunt_ref="H2Qjump")),
        "STUNT10": StuntMimic(sim, dict(cfg, policy=pol("stunt_h2hjump"), stunt_ref="H2Hjump")),
        "STUNT11": StuntMimic(sim, dict(cfg, policy=pol("stunt_l360dr"), stunt_ref="L360dr")),
    }
    return sim, skills


# --------------------------------------------------------------------------
# Gamepad (Linux evdev, pure Python — no python-evdev / pygame needed)
# --------------------------------------------------------------------------
class Gamepad:
    """PS5 DualSense (or generic evdev pad) reader.

    Reads /dev/input/event* directly.  Auto-detects the Sony DualSense
    (ABS_X/ABS_RX + BTN_SOUTH, name hint) or uses --gamepad-dev PATH.

    Mapping (DualSense):
      left stick   : vx (up/down) + vy (left/right), proportional
      right stick  : wz (left/right), proportional
      full stick   = v398 capability: vx +1.2 (fwd) / -0.8 (rev), vy +-0.4, wz +-0.8
      L2 (fine)    : all axes x0.4;  L2+R3 = AnyMotion loop on/off;  L2+L3 = list
      R2 (combos)  : R2+square/triangle/circle/cross/l1/r1 = AnyMotion direct;
                     R2+left/right = prev/next; R2+up/down = family prev/next;
                     R2+R3 = repeat last; R2+L3 = list
      Cross (X)    : stop (zero command)      Circle (O)  : FACTORY_STAND
      Triangle     : GETUP                    Square ([]) : FLATWALK
      L1           : SIDEFLIP (侧空翻)         R1          : BACKFLIP (后空翻)
      R3           : replay last AnyMotion (queued while a clip plays)
      L3           : AnyMotion list
      D-pad        : up=jump down=sit left=twist right=shake
      Select       : PASSIVE (motion off)     Start       : reset (R)
      PS           : stop
    """

    NAME_HINTS = ("dualsense", "sony", "playstation", "xbox", "gamepad",
                  "joystick", "8bitdo", "pad")
    BTN = {
        "cross": 0x130, "circle": 0x131, "triangle": 0x133, "square": 0x134,
        "l1": 0x136, "r1": 0x137, "select": 0x13a, "start": 0x13b,
        "ps": 0x13c, "l3": 0x13d, "r3": 0x13e,
    }
    BTN_NAMES = {v: k for k, v in BTN.items()}
    BTN_ACTION = {
        "cross": "stop", "circle": "stand", "triangle": "getup",
        "square": "walk", "l1": "sideflip", "r1": "backflip",
        "select": "passive", "start": "reset", "ps": "stop",
        "r3": "repeat_mimic",          # replay last AnyMotion clip
        "l3": "any_list",              # print AnyMotion list
    }
    DPAD_ACTION = {(0, -1): "jump", (0, 1): "sit", (-1, 0): "twist", (1, 0): "shake"}
    # ---- combo modifiers (2026-12-16): hold R2 = AnyMotion (direct / prev-next / family /
    # repeat / list); hold L2 + R3 = loop toggle, L2 + L3 = list (L2 alone = fine speed).
    COMBO_BTN_L2 = {"r3": "any_loop", "l3": "any_list"}
    COMBO_BTN_R2 = {"square": "any1", "triangle": "any2", "circle": "any3",
                    "cross": "any4", "l1": "any5", "r1": "any6",
                    "l3": "any_list", "r3": "any_repeat"}
    COMBO_DPAD_R2 = {(-1, 0): "any_prev", (1, 0): "any_next",
                     (0, -1): "any_fam_prev", (0, 1): "any_fam_next"}
    AX_X, AX_Y, AX_Z, AX_RX, AX_RY, AX_RZ = 0, 1, 2, 3, 4, 5
    AX_HATX, AX_HATY = 16, 17
    EV_KEY, EV_ABS = 1, 3
    DEADZONE = 0.12
    # full-deflection command = v398 capability (no extra cap):
    # forward vx 1.2, reverse -0.8, vy +-0.4, wz +-0.8; L2 = fine x0.4
    ENVELOPE = (1.20, 0.40, 0.80)
    ENVELOPE_REV = (0.80, 0.40, 0.80)
    FINE = 0.4

    def __init__(self, dev=None, debug=False, verbose=True):
        self.dev = dev or None
        self.debug = debug
        self.verbose = verbose
        self.fd = None
        self.path = None
        self.name = ""
        self.lock = threading.Lock()
        self.axes = {}
        self.hat = (0, 0)
        self.actions = []
        self._stop = False
        self._thread = None
        self._open_events = 0

    # ---- ioctl helpers ---------------------------------------------------
    @staticmethod
    def _ioctl(fd, req, buf):
        import fcntl
        return fcntl.ioctl(fd, req, buf)

    def _probe(self, path):
        """Return (name, cap_ok, name_ok) or None."""
        try:
            fd = os.open(path, os.O_RDONLY | getattr(os, "O_NONBLOCK", 0))
        except OSError:
            return None
        try:
            name = self._ioctl(fd, 0x81004506, b"\0" * 256).split(b"\0")[0].decode("utf-8", "replace")
            kb = self._ioctl(fd, 0x80604521, b"\0" * 96)   # EVIOCGBIT(EV_KEY, 96)
            ab = self._ioctl(fd, 0x80084523, b"\0" * 8)    # EVIOCGBIT(EV_ABS, 8)
            has = lambda bits, i: bool(bits[i // 8] >> (i % 8) & 1)
            cap_ok = (has(ab, self.AX_X) and has(ab, self.AX_RX)
                      and has(kb, 0x130) and has(ab, self.AX_HATX))
            name_ok = any(h in name.lower() for h in self.NAME_HINTS)
            return name, cap_ok, name_ok
        except Exception:
            return None
        finally:
            try:
                os.close(fd)
            except OSError:
                pass

    def _find(self):
        if self.dev:
            r = self._probe(self.dev)
            return (self.dev, r[0]) if r else None
        cands = []
        for path in sorted(glob.glob("/dev/input/event*")):
            r = self._probe(path)
            if r and r[1]:
                cands.append((2 if r[2] else 0, path, r[0]))
        if not cands:
            return None
        cands.sort(key=lambda x: -x[0])
        return cands[0][1], cands[0][2]

    # ---- thread ----------------------------------------------------------
    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def stop(self):
        self._stop = True

    def _open(self):
        found = self._find()
        if not found:
            return False
        path, name = found
        try:
            fd = os.open(path, os.O_RDONLY | getattr(os, "O_NONBLOCK", 0))
        except OSError:
            return False
        self.fd, self.path, self.name = fd, path, name
        self._open_events += 1
        if self.verbose:
            print(f"[pad] {name} @ {path}", flush=True)
            print("[pad] LX/LY=move(vx +1.2/-0.8, vy ±0.4)  RX=turn(wz ±0.8)  L2=fine(x0.4) | X=stop  O=stand  "
                  "△=getup  □=walk | L1=sideflip  R1=backflip | "
                  "D-pad: ↑jump ↓sit ←twist →shake | Select=passive  Start=reset  PS=stop | R3=重放上次 | L3=列表 | R2+□△○×L1R1=AnyMotion直选, R2+←→=上一个/下一个, R2+↑↓=家族, R2+R3=重放, R2+L3=列表 | L2+R3=循环开关, L2+L3=列表 | L2 only=fine speed",
                  flush=True)
        return True

    def _run(self):
        fmt = struct.Struct("<qqHHi")     # Linux 64-bit struct input_event (24 B)
        while not self._stop:
            if self.fd is None:
                if not self._open():
                    time.sleep(1.5)
                    continue
            try:
                r, _, _ = select.select([self.fd], [], [], 0.1)
                if not r:
                    continue
                data = os.read(self.fd, 24 * 64)
            except OSError:
                data = b""
            if not data:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
                self.fd = None
                if self.debug:
                    print("[pad] device lost, retrying", flush=True)
                time.sleep(0.5)
                continue
            for off in range(0, len(data) - 23, 24):
                _s, _us, typ, code, val = fmt.unpack_from(data, off)
                if self.debug:
                    print(f"[pad:raw] type={typ} code={code:#x} value={val}", flush=True)
                if typ == self.EV_ABS:
                    with self.lock:
                        self.axes[code] = val
                    if code in (self.AX_HATX, self.AX_HATY):
                        self._hat_event()
                elif typ == self.EV_KEY:
                    nm = self.BTN_NAMES.get(code)
                    if nm and val == 1:
                        src, act = self._button_press(nm)
                        self._emit(src, act)

    def _modifier(self):
        """Combo modifier held: 'l2' (loop/list only), 'r2' (AnyMotion) or ''."""
        with self.lock:
            l2 = float(self.axes.get(self.AX_Z, 0)) / 255.0
            r2 = float(self.axes.get(self.AX_RZ, 0)) / 255.0
        if l2 > 0.3:
            return "l2"
        if r2 > 0.3:
            return "r2"
        return ""

    def _button_press(self, nm):
        """(source, action) for a pressed button, honouring L2/R2 combo modifiers."""
        mod = self._modifier()
        if mod == "l2":
            act = self.COMBO_BTN_L2.get(nm)
            if act:
                return ("pad:l2+" + nm, act)
        elif mod == "r2":
            act = self.COMBO_BTN_R2.get(nm)
            if act:
                return ("pad:r2+" + nm, act)
        return (nm, self.BTN_ACTION.get(nm))

    def _hat_action(self, nx, ny):
        """(source, action) for a d-pad position, honouring the R2 combo modifier."""
        if self._modifier() == "r2":
            return ("pad:r2+d-pad", self.COMBO_DPAD_R2.get((nx, ny)))
        return ("d-pad", self.DPAD_ACTION.get((nx, ny)))

    def _hat_event(self):
        with self.lock:
            nx = int(self.axes.get(self.AX_HATX, 0))
            ny = int(self.axes.get(self.AX_HATY, 0))
            if (nx, ny) == self.hat:
                return
            self.hat = (nx, ny)
        src, act = self._hat_action(nx, ny)
        if act:
            self._emit(src, act)

    def _emit(self, src, act):
        if not act:
            return
        with self.lock:
            self.actions.append(act)
        if self.verbose:
            print(f"[pad] {src} -> {act}", flush=True)

    # ---- state for the main loop ----------------------------------------
    def take_actions(self):
        with self.lock:
            out, self.actions = self.actions, []
        return out

    def command(self):
        """Current stick/trigger command (vx, vy, wz) or None when centered."""
        with self.lock:
            ax = dict(self.axes)
        env = self.ENVELOPE

        def stick(code, center):
            if code not in ax:
                return 0.0
            v = (float(ax[code]) - center) / 127.0
            v = max(-1.0, min(1.0, v))
            if abs(v) < self.DEADZONE:
                return 0.0
            return float((abs(v) - self.DEADZONE) / (1.0 - self.DEADZONE) * (1 if v > 0 else -1))

        ly = stick(self.AX_Y, 127)          # up = raw<127 -> negative
        lx = stick(self.AX_X, 128)          # right = positive
        rx = stick(self.AX_RX, 128)
        fwd = -ly
        vx = (env[0] if fwd >= 0 else self.ENVELOPE_REV[0]) * fwd
        vy = env[1] * (-lx)
        wz = env[2] * (-rx)
        l2 = float(ax.get(self.AX_Z, 0)) / 255.0
        if l2 > 0.3:
            vx, vy, wz = vx * self.FINE, vy * self.FINE, wz * self.FINE
        if abs(vx) < 0.02 and abs(vy) < 0.02 and abs(wz) < 0.02:
            return None
        return (vx, vy, wz)

    def connected(self):
        return self.fd is not None

    def status(self):
        return "ok" if self.connected() else "no device"


def main():
    ap = argparse.ArgumentParser(description="AS2-W MuJoCo keyboard FSM")
    ap.add_argument("--root", default=str(Path(__file__).resolve().parent))
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--script", default="")
    ap.add_argument("--no-auto-glide", action="store_true")
    ap.add_argument("--trick", default="sit")
    ap.add_argument("--model", default="flat/as2w_scene_any.xml",
                    help="scene XML (default flat/as2w_scene_any.xml = unified world map + official "
                         "AnyMotion robot; flat/as2w_scene.xml = world only, AnyMotion disabled)")
    ap.add_argument("--flat-policy", choices=["v441", "v446", "v447", "v448", "v449", "v439", "v398", "y22", "y21", "old"],
                    default="v449",
                    help="flat walking policy: v449 = L28/D6 + entry patch + rolling/soft gates (default) | "
                         "v448 = v447 + rolling gate | v447 = L28/D6 + front-wheel-decel entry patch | v446 = L28/D6 | "
                         "v441 = Y23 v441-sim-r1 | v439 = v441 baseline | "
                         "v398 = legacy | y22 | y21 | old = flatstep")
    ap.add_argument("--heading-assist", action="store_true",
                    help="enable the graph-external heading assist (v441..v449 run raw graph by default; "
                         "only v398 was validated with it)")
    ap.add_argument("--no-heading-assist", action="store_true",
                    help="force-disable the heading assist")
    ap.add_argument("--no-lateral-feedback", action="store_true",
                    help="disable the Y22 body-velocity PI lateral feedback (y22 fallback only)")
    ap.add_argument("--gamepad-dev", default="",
                    help="evdev gamepad path (default: auto-detect DualSense / generic pad)")
    ap.add_argument("--no-gamepad", action="store_true",
                    help="disable gamepad input (keyboard only)")
    ap.add_argument("--gamepad-debug", action="store_true",
                    help="print raw gamepad events")
    ap.add_argument("--gamepad-test", type=float, default=0.0, metavar="SECS",
                    help="only monitor the gamepad for SECS seconds (no MuJoCo) and exit")
    ap.add_argument("--no-stair-assist", action="store_true",
                    help="disable the stair approach alignment / auto-climb assist (FSM-level; default on)")
    ap.add_argument("--no-input-filter", action="store_true",
                    help="disable the high-speed gamepad stick-noise filter (|vx|>=0.6: ignore |vy|<0.2 / |wz|<0.12)")
    ap.add_argument("--list-skills", action="store_true",
                    help="print the AnyMotion (104) skill index, gamepad combos and queue/loop keys, then exit")
    ap.add_argument("--cmd", default="0,0,0")
    ap.add_argument("--log", default="", help="motion log CSV path (optional)")
    args = ap.parse_args()
    root = Path(args.root).resolve()
    indexes = load_mimic_indexes(root)
    if args.list_skills:
        print_anymotion_clips(indexes["anymotion"])
        an = indexes["anymotion"]
        feat = [f"#{i}=" + ((find_anymotion_clip(an, i) or {}).get("clip", "?")) for i in ANYMOTION_PAD]
        print("", flush=True)
        print("[mimic] 手柄组合键（按住 R2 再按；直达触发）：")
        print("  R2 + □ △ ○ × L1 R1 -> AnyMotion " + ", ".join(feat))
        print("  R2 + ←/→ = 上一个/下一个（104 循环）；R2 + ↑/↓ = 上一/下一家族首项（pitch→twist→roll→jump→transition）；R2 + R3 = 重放；R2 + L3 = 列表")
        print("[mimic] 长程反复调用：播放中再次触发（键盘 y+编号 / 手柄 R2 组合 / R3）→ 排队（≤24）；"
              "z 或 L2+R3 = 循环开/关；y0 = 循环开/关；R2+R3 / R3 = 重放；L3 / L2+L3 = 列表")
        print("[mimic] 键盘: y + 编号(1-104) + 回车（y? 列表，Esc 取消）；L2 单独按住 = 精细速度 ×0.4；"
              "AnyMotion 在本体地图/同一窗口内运行（flat/as2w_scene_any.xml）")
        return

    if args.gamepad_test > 0:
        gp = Gamepad(dev=args.gamepad_dev or None, debug=args.gamepad_debug, verbose=True)
        gp.start()
        t0 = time.time()
        last = None
        while time.time() - t0 < args.gamepad_test:
            pc = gp.command()
            acts = tuple(gp.take_actions())
            st = (None if pc is None else tuple(round(float(x), 3) for x in pc), acts)
            if st != last:
                print(f"[pad:test] cmd={st[0]} actions={list(st[1])} connected={gp.connected()}",
                      flush=True)
                last = st
            time.sleep(0.02)
        gp.stop()
        return

    sim, skills = build(args)
    fsm = FSM(sim, skills, "FACTORY_STAND")
    if getattr(args, "no_stair_assist", False):
        fsm.STAIR_ALIGN = False
    anyw = AnyMotionWorld(root, sim, fsm)
    cmd = np.array([float(x) for x in args.cmd.split(",")])
    log = MotionLog(args.log, sim) if args.log else None

    if args.headless:
        # --script entries: "STATE:SECS"; "ANYMOTION:<1-104>:<reps>" plays the in-world
        # AnyMotion clip <reps> times (0 -> 1) and waits for it to finish.
        plan = []
        for part in args.script.split(","):
            if not part.strip():
                continue
            seg = [x.strip() for x in part.split(":")]
            if seg[0] == "ANYMOTION" and len(seg) == 3:
                plan.append((seg[0], int(seg[1]), float(seg[2])))
            else:
                plan.append((seg[0], None, float(seg[1])))
        out = []
        for name, arg, dur in plan:
            req_name = name if arg is None else f"{name}#{arg}"
            if name == "ANYMOTION":
                info = anyw.clip_info(arg) if anyw.ready else None
                reps = max(1, int(round(dur)))
                if info is None:
                    row = {"state": fsm.name, "req": req_name,
                           "anymotion": {"error": anyw.error or f"编号无效 {arg}"}}
                    print("[smoke]", json.dumps(row, ensure_ascii=False), flush=True)
                    out.append(row)
                    continue
                n0, f0, s0 = anyw.stats["runs"], anyw.stats["full"], anyw.stats["strict"]
                t_any = time.time()
                anyw.suppress_move = True
                anyw.queue.extend([int(arg)] * reps)
                ticks = 0
                while anyw.busy():
                    ticks += 1
                    if ticks > int(1800 / CTRL_DT):        # 30 min safety per script item
                        anyw.abort(clear=True, reason="headless timeout")
                        break
                    if anyw.active:
                        anyw.tick()
                        continue
                    if fsm.name == "PASSIVE" and fsm.flip_arm is None:
                        print("[anymotion] 机器人处于 PASSIVE，无法开始（先按 1 起身）", flush=True)
                        anyw.abort(clear=True)
                        break
                    anyw.poll(np.zeros(3))
                    if anyw.active:
                        continue
                    _out = fsm.step(np.zeros(3))
                    if getattr(fsm.sim, "self_stepped", False):
                        fsm.sim.self_stepped = False
                    else:
                        fsm.sim.apply(_out)
                        fsm.sim.step()
                anyw.suppress_move = False
                runs = anyw.stats["runs"] - n0
                row = {"state": fsm.name, "req": req_name,
                       "anymotion": {"clip": info["clip"], "reps": reps, "runs": runs,
                                     "full": anyw.stats["full"] - f0,
                                     "strict": anyw.stats["strict"] - s0,
                                     "last": anyw.results[-1] if anyw.results else None,
                                     "seconds": round(time.time() - t_any, 1)},
                       "z": round(float(fsm.sim.base_pos()[2]), 4),
                       "upright": round(float(fsm.sim.upright()), 4)}
                print("[smoke]", json.dumps(row, ensure_ascii=False), flush=True)
                out.append(row)
                continue
            # go through request(): flips arm/brake first and consecutive requests
            # queue exactly like pad/key presses in the interactive mode
            fsm.request(name)
            for _ in range(int(round(dur / CTRL_DT))):
                _out = fsm.step(cmd)
                if getattr(fsm.sim, "self_stepped", False):
                    fsm.sim.self_stepped = False
                else:
                    fsm.sim.apply(_out)
                    fsm.sim.step()
                if log is not None:
                    log.write(sim.data.time, fsm, cmd)
            st = skills[fsm.name]
            row = {"state": fsm.name, "req": req_name, "z": round(float(fsm.sim.base_pos()[2]), 4),
                   "upright": round(float(fsm.sim.upright()), 4),
                   "status": st.status()}
            print("[smoke]", json.dumps(row, ensure_ascii=False), flush=True)
            out.append(row)
        print(json.dumps(out, ensure_ascii=False))
        if log is not None:
            log.close()
        return

    import mujoco.viewer as viewer

    state_keys = {"0": "PASSIVE", "1": "GETUP", "2": "FLATWALK",
                  "6": "BACKFLIP", "8": "FACTORY_STAND",
                  "t": "SPIN", "f": "SIDEFLIP", "j": "STUNT", "k": "STUNT2", "l": "STUNT3", "b": "STUNT4", "n": "STUNT5", "m": "STUNT6", "g": "STUNT7", "h": "STUNT8", "o": "STUNT9", "u": "STUNT10", "p": "STUNT11"}
    # one key per trick tape: 3 sit, 4 shake, 5 twist, 9 jump
    trick_keys = {"3": "sit", "4": "shake", "5": "twist", "9": "jump"}
    v = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
    last_move = [0.0]
    req = {"state": None, "reset": False, "trick": None, "colors": None,
           "log": False, "trick_cycle": False, "repeat_mimic": False, "mimic": None,
           "any_loop_toggle": False}
    trick_order = ["sit", "shake", "twist", "jump"]

    # ---- gamepad: auto-detect DualSense (or --gamepad-dev PATH) -----------
    gp = None
    pad_suppress = [0.0]
    if not args.no_gamepad:
        gp = Gamepad(dev=args.gamepad_dev or None, debug=args.gamepad_debug, verbose=True)
        gp.start()

    combo = MimicCombo()

    def _request_anymotion(idx):
        """Queue/start one AnyMotion clip in the world map (suppress held stick until neutral)."""
        if anyw.request(idx):
            anyw.suppress_move = True

    def _mimic_pad(kind, arg):
        """Gamepad R2 / L2 combos for AnyMotion (in-world player; queue/loop handled by anyw)."""
        if not anyw.ready:
            print(f"[anymotion] 不可用: {anyw.error}", flush=True)
            return
        if kind == "any_list":
            print_anymotion_clips(indexes["anymotion"]); return
        if kind == "any_loop":
            anyw.toggle_loop(); return
        if kind == "anymotion":
            _request_anymotion(int(arg)); return
        if kind == "any_repeat":
            anyw.repeat_last(); return
        if kind in ("any_prev", "any_next"):
            an = indexes["anymotion"]
            n = len(an["clips"]) if an else 0
            if n <= 0:
                return
            idx = ((anyw.cursor - 1 + (1 if kind == "any_next" else -1)) % n) + 1
            _request_anymotion(idx); return
        if kind in ("any_fam_prev", "any_fam_next"):
            an = indexes["anymotion"]
            if not an:
                return
            clips = an["clips"]
            cur = next((c for c in clips if c["index"] == anyw.cursor), clips[0])
            order = ["pitch", "twist", "roll", "jump", "transition"]
            fam = order[(order.index(cur["family"]) + (1 if kind == "any_fam_next" else -1)) % len(order)]
            first = next(c["index"] for c in clips if c["family"] == fam)
            _request_anymotion(first); return

    def _combo_dispatch(act):
        kind = act.get("type")
        if kind == "start":
            n = len(indexes["anymotion"]["clips"]) if indexes["anymotion"] else 104
            print(f"\n[combo] AnyMotion 官方：输入编号 1-{n} + 回车（0=循环开/关，? 列表，Esc 取消）", flush=True)
        elif kind == "buf":
            print(f"\r[combo] anymotion #{act['buf']:<3}", end="", flush=True)
        elif kind == "list":
            print("", flush=True)
            print_anymotion_clips(indexes["anymotion"])
        elif kind == "cancel":
            print("\n[combo] 已取消", flush=True)
        elif kind == "error":
            print(f"\n[combo] {act.get('msg', '无效输入')}", flush=True)
        elif kind == "run":
            idx = int(act["index"])
            if idx == 0:
                anyw.toggle_loop()
            else:
                _request_anymotion(idx)

    def apply_key(ch):
        if combo.active or combo.pending_skip:
            act = combo.feed(ch)
            if act is not None:
                _combo_dispatch(act)
            return
        if ch.lower() in MimicCombo.PREFIX:
            _combo_dispatch(combo.feed(ch))
            return
        ch = ch.lower()
        if ch in trick_keys:
            # dedicated key per trick
            req["trick"] = trick_keys[ch]
            req["state"] = "TRICKS"
            return
        if ch == "7":
            # cycle through the four trick tapes (kept as a shortcut)
            cur = skills["TRICKS"].cfg.get("trick", "sit")
            nxt = trick_order[(trick_order.index(cur) + 1) % len(trick_order)]
            req["trick"] = nxt
            req["state"] = "TRICKS"
            return
        if ch in state_keys:
            req["state"] = state_keys[ch]
        elif ch == " ":
            v.update(vx=0.0, vy=0.0, wz=0.0)
        elif ch in ("w", "s", "a", "d", "q", "e"):
            # full key = v398 capability: vx +1.2 / -0.8, vy +-0.4, wz +-0.8;
            # axes combine (press keys together -> vx+vy+wz command vector)
            if fsm.name == "FACTORY_STAND":
                req["state"] = "FLATWALK"
            if ch == "w":
                v["vx"] = 1.2
            elif ch == "s":
                v["vx"] = -0.8
            elif ch == "a":
                v["vy"] = 0.4
            elif ch == "d":
                v["vy"] = -0.4
            elif ch == "q":
                v["wz"] = 0.8
            elif ch == "e":
                v["wz"] = -0.8
            last_move[0] = time.time()
        elif ch == "r":
            req["reset"] = True
        elif ch == "z":
            req["any_loop_toggle"] = True
        elif ch == "c":
            req["colors"] = True
        elif ch == "l":
            req["log"] = True

    def key_cb(key):
        # GLFW key codes from the viewer window: map the special keys used by the
        # skill-combo palette so x/y + digits + Enter / ? / Esc / Backspace work
        # there as well as in the terminal (letters/digits arrive as ASCII).
        special = {256: "\x1b", 257: "\r", 258: "\r", 259: "\x7f", 47: "?"}
        try:
            if key in special:
                apply_key(special[key])
            else:
                apply_key(chr(key))
        except Exception:
            pass

    if args.log:
        log = MotionLog(args.log, sim)
    else:
        log = MotionLog(time.strftime("motion-%Y%m%d-%H%M%S.csv"), sim)
        print(f"[log] recording -> {log.path}", flush=True)

    def toggle_log():
        nonlocal log
        if log is None:
            n = time.strftime("%Y%m%d-%H%M%S")
            log = MotionLog(f"motion-{n}.csv", sim)
            print(f"[log] recording -> {log.path}", flush=True)
        else:
            log.on = not log.on
            print(f"[log] {'ON' if log.on else 'OFF'} ({log.path})", flush=True)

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
                    if r:
                        ch = sys.stdin.read(1)
                        if ch:
                            apply_key(ch)
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
        except Exception:
            pass

    if sys.stdin.isatty():
        threading.Thread(target=stdin_loop, daemon=True).start()

    def make_viewer():
        w = viewer.launch_passive(fsm.sim.model, fsm.sim.data, key_callback=key_cb)
        # third-person follow camera
        try:
            w.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            w.cam.distance = 3.2
            w.cam.azimuth = 315.0      # 从出生点就能看到右侧的实验室楼梯（y=-3）
            w.cam.elevation = -18.0
        except Exception:
            pass
        # keep the force/torque arrows off by default (actuator + joint + contact force)
        try:
            for fl in ("mjVIS_ACTUATOR", "mjVIS_JOINT", "mjVIS_CONTACTFORCE",
                       "mjVIS_TENDON", "mjVIS_RANGEFINDER"):
                if hasattr(mujoco.mjtVisFlag, fl):
                    w.opt.flags[getattr(mujoco.mjtVisFlag, fl)] = 0
        except Exception:
            pass
        return w

    win = make_viewer()
    print("[keys] 8=stand 1=getup 2=walk(v449) 3=sit 4=shake 5=twist 9=jump "
          "6=backflip t=spin f=sideflip j=jump k=back360 l=left360 b=back450 n=front450 m=front450d g=stand2handstand h=handstand2stand o=hjump u=hjump2 p=l360dr 0=passive "
          "y+编号(1-104)+回车=AnyMotion（y? 列表，Esc 取消；y0=循环） z=循环开/关 手柄: R2+□△○×L1R1=AnyMotion直选, R2+←→=上一个/下一个, R2+↑↓=家族, R2+R3/R3=重放, L3/R2+L3/L2+L3=列表, L2+R3=循环 "
          "W/S=vx+1.2/-0.8 A/D=vy±0.4 Q/E=wz±0.8 (可组合,按 v398 能力满量程) space=stop R=reset  + 手柄DualSense(自动识别: 左摇杆走[满=+1.2/-0.8]/右摇杆转[满=±0.8]/L2慢速×0.4/X停/O站/△起身/□走/L1侧空翻/R1后空翻/方向键小动作)  鼠标左键拖动=旋转视角", flush=True)
    if sys.stdin.isatty():
        print("[keys] type in THIS terminal (no Enter); the viewer window steals WASD",
              flush=True)
    print(f"[keys] scene {args.model}  state {fsm.name}", flush=True)
    try:
        print(f"[flat] {skills['FLATWALK'].status()}", flush=True)
    except Exception:
        pass
    if indexes["anymotion"]:
        na = len(indexes["anymotion"]["clips"])
        print(f"[combo] 技能库: AnyMotion={na}（y+编号+回车 或 手柄 R2 组合；在本体地图/同一窗口内运行；"
              f"播放中再触发=排队，z 或 L2+R3=循环；Stunt42 已全部移除）  列表: y? / --list-skills", flush=True)
        print("[combo] 手柄: R2+□△○×L1R1=AnyMotion 直选(F2F_back360/Q2Q_jump/Q2Q_left360/F2F_back180_twist180/F2F_back720/Q2Q_back720) | "
              "R2+←/→=上一个/下一个 | R2+↑/↓=家族 | R2+R3=重放 | R3=重放上次 | L3=列表 | L2+R3=循环开/关 | L2 单独=精细速度", flush=True)
    if not anyw.ready:
        print(f"[anymotion] {anyw.error}", flush=True)
    try:
        while win.is_running():
            t0 = time.time()
            # ---------------- gamepad buttons / d-pad ----------------
            if gp is not None:
                for act in gp.take_actions():
                    if act == "stop":
                        v.update(vx=0.0, vy=0.0, wz=0.0)
                        last_move[0] = 0.0
                        pad_suppress[0] = time.time() + 0.3
                    elif act == "reset":
                        req["reset"] = True
                    elif act == "trick_cycle":
                        req["trick_cycle"] = True
                    elif act == "repeat_mimic":
                        req["repeat_mimic"] = True
                    elif act.startswith("any") and act[3:].isdigit():
                        req["mimic"] = ("anymotion", ANYMOTION_PAD[int(act[3:]) - 1])
                    elif act in ("any_prev", "any_next", "any_fam_prev", "any_fam_next",
                                 "any_repeat", "any_list", "any_loop"):
                        req["mimic"] = (act, None)
                    elif act in ("jump", "sit", "twist", "shake"):
                        req["trick"] = act
                        req["state"] = "TRICKS"
                    elif act:
                        req["state"] = {"stand": "FACTORY_STAND", "getup": "GETUP",
                                        "walk": "FLATWALK", "spin": "SPIN",
                                        "backflip": "BACKFLIP", "sideflip": "SIDEFLIP",
                                        "passive": "PASSIVE"}.get(act)
            # ---------------- movement input (key scan / stick) ----------------
            n_act = sum(1 for k in ("vx", "vy", "wz") if abs(v[k]) > 1e-9)
            if time.time() - last_move[0] > (0.6 if n_act >= 2 else 0.1):
                v.update(vx=0.0, vy=0.0, wz=0.0)
            if gp is not None and time.time() > pad_suppress[0]:
                pc = gp.command()
                if pc is not None:
                    px, py, pz = pc
                    if getattr(args, "input_filter", True) and abs(px) >= 0.60:
                        if abs(py) < 0.20:
                            py = 0.0
                        if abs(pz) < 0.12:
                            pz = 0.0
                    v.update(vx=px, vy=py, wz=pz)
                    last_move[0] = time.time()
            c = np.array([v["vx"], v["vy"], v["wz"]])
            # ---------------- AnyMotion triggers: queue / loop / repeat (never cancel) ----
            if req.get("any_loop_toggle"):
                req["any_loop_toggle"] = False
                anyw.toggle_loop()
            if req.get("repeat_mimic"):
                req["repeat_mimic"] = False
                anyw.repeat_last()
            if req.get("mimic"):
                mk, ma = req["mimic"]
                req["mimic"] = None
                _mimic_pad(mk, ma)
            # ---------------- AnyMotion in-world mode: cancel / hold input ----------------
            c_eff = c
            if anyw.ready and anyw.busy():
                if anyw.suppress_move:
                    if float(np.abs(c).max()) < 1e-6:
                        anyw.suppress_move = False     # released: future movement cancels
                elif float(np.abs(c).max()) > 1e-6:
                    anyw.abort(clear=True, reason="move")
                    anyw.suppress_move = False
                if anyw.busy():
                    c_eff = np.zeros(3)
            # ---------------- state / trick / reset requests (abort AnyMotion) -----------
            if req["reset"]:
                req["reset"] = False
                if anyw.ready and anyw.busy():
                    anyw.abort(clear=True, reason="reset")
                    anyw.suppress_move = False
                fsm.flip_arm = None
                fsm.flip_queue.clear()
                fsm.settle_t = 0.0
                fsm.stand_arm = False
                fsm.stair_locked = False
                fsm.sim.reset()
                fsm.switch("FACTORY_STAND", _direct=True)
                print("[key] reset -> FACTORY_STAND", flush=True)
            if req["trick_cycle"]:
                req["trick_cycle"] = False
                cur = skills["TRICKS"].cfg.get("trick", "sit")
                nxt = trick_order[(trick_order.index(cur) + 1) % len(trick_order)]
                req["trick"] = nxt
                req["state"] = "TRICKS"
            if req["trick"]:
                tr, req["trick"] = req["trick"], None
                if anyw.ready and anyw.busy():
                    anyw.abort(clear=True, reason="trick")
                    anyw.suppress_move = False
                skills["TRICKS"].cfg["trick"] = tr
                if fsm.name == "TRICKS":
                    fsm.skills["TRICKS"].enter()   # restart the tape in place
                print(f"[key] trick -> {tr}", flush=True)
            if req["state"]:
                want, req["state"] = req["state"], None
                if anyw.ready and anyw.busy():
                    anyw.abort(clear=True, reason="state")
                    anyw.suppress_move = False
                fsm.request(want)
                print(f"[key] -> {want} (now {fsm.name})", flush=True)
            if req["log"]:
                req["log"] = False
                toggle_log()
            if req["colors"]:
                req["colors"] = None
                fsm.sim.color_forces = not fsm.sim.color_forces
                if not fsm.sim.color_forces:
                    fsm.sim.model.geom_rgba[:] = fsm.sim._base_rgba
                print(f"[key] force colours {'ON' if fsm.sim.color_forces else 'OFF'}",
                      flush=True)
            # ---------------- AnyMotion: start pending / step active (same viewer) --------
            if anyw.ready and anyw.busy() and not anyw.active:
                anyw.poll(c_eff)
                if anyw.busy() and not anyw.active:
                    c_eff = np.zeros(3)            # brake to stand before the clip starts
            if anyw.ready and anyw.active:
                anyw.tick()
                fsm.sim.update_colors()
                if log is not None and log.on:
                    log.write(sim.data.time, fsm, c_eff)
                try:
                    p = anyw.cam_target()
                    win.cam.lookat[0] = float(p[0])
                    win.cam.lookat[1] = float(p[1])
                    win.cam.lookat[2] = float(p[2]) - 0.05
                except Exception:
                    pass
                win.sync()
                dt = time.time() - t0
                if dt < CTRL_DT:
                    time.sleep(CTRL_DT - dt)
                continue
            # ---------------- normal FSM step ----------------
            _out = fsm.step(c_eff)
            if getattr(fsm.sim, "self_stepped", False):
                fsm.sim.self_stepped = False
            else:
                fsm.sim.apply(_out)
                fsm.sim.step()
            fsm.sim.update_colors()
            if log is not None and log.on:
                log.write(sim.data.time, fsm, c_eff)
            # keep the camera centred on the robot (third-person follow)
            try:
                p = fsm.sim.base_pos()
                win.cam.lookat[0] = float(p[0])
                win.cam.lookat[1] = float(p[1])
                win.cam.lookat[2] = float(p[2])
            except Exception:
                pass
            win.sync()
            dt = time.time() - t0
            if dt < CTRL_DT:
                time.sleep(CTRL_DT - dt)
    finally:
        stop_evt.set()
        try:
            if anyw is not None and anyw.ready:
                anyw.abort(clear=True, reason="exit")
        except Exception:
            pass
        try:
            win.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
