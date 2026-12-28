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
  Y + 1..104 + Enter   AnyMotion live skill on this robot
  W/S forward/back  A/D lateral  Q/E yaw  SPACE stop  R reset
  Speed envelope = v398 capability (no extra caps): vx +1.2 / -0.8, vy ±0.4, wz ±0.8;
  keys / full stick = max; mouse drag rotates view.
  Default follow camera looks toward the lab stairs (y=-3, robot's right at spawn).
  Gamepad (PS5 DualSense, auto-detected; --no-gamepad / --gamepad-dev PATH):
  left stick = vx/vy (full deflection = capability: fwd 1.2 / rev 0.8 / vy ±0.4),
  right stick = wz (full ±0.8), L2 fine (x0.4);
  X stop, O stand, Triangle getup, Square walk, L1 sideflip, R1 backflip,
  D-pad: up jump/down sit/left twist/right shake, Select passive, Start reset,
  PS stop.  R3 = 合一模型 F160.  (--gamepad-test SECS: monitor only)
  Hold R2: D-pad left/right browse, up/down change family, then pull L2 or click R3 to play.
  2 = 合一模型 v449（默认）    v / R3 = 合一模型 F160（v453；直行/上楼）
Single unified world map: flat/as2w_scene.xml — flat/obstacle playground + lab
4-step stairs (17/15/15/13 cm + platform + 3 m ramp) + extra stair flights
(6/12/18->24 cm, 8/16/24->32 cm, small 10 cm stone steps) + gravel road
(碎石子路) + 4 conical ramps (圆锥斜坡) + 2026-12-18: wide-tread stairs
(5 steps x 0.16 m, tread 0.70 m, width 2.0 m, at y=-10.2) and long stairs
(9 steps x 0.15 m, tread 0.30 m, width 1.6 m, at y=-5.2).
2026-12-21 (later): ALL scene/geometry-aware state logic REMOVED (no approach
alignment/centering, no stair recognition, no auto handover, no top/plateau detection,
no world-position gates).  The state machine only uses body-observable signals
(IMU, joint q/dq, wheel contact forces, stick/keys, time, entry yaw for heading hold).
"合一模型" = one selectable walking model: v449 (default; flat/steer/slope/stairs,
342 obs + memory 4) and F160 (v453 up-stair/forward; 342 obs, no memory; kp55/kd2 wheel).
Keys switch models directly: 2 = v449, v = F160 (R3 on pad); 8/O stand, 0/Select passive.
F160 walks/creeps forward even at zero stick and cannot reverse/turn/strafe -> press 8
(stand; tested stable at stair tops) or 2 (v449 holds at zero) to stop.  --no-f160
disables the F160 model; --no-f160-heading-hold turns off the body-yaw heading hold.
No map/scene switching, no auto model selection.  See docs/unified-models-key-switch-20261221.md.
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
from s8_getup import S8Getup, stand_pose as s8_stand_pose, JOINT_LOW as S8_LOW, JOINT_HIGH as S8_HIGH, STOP as S8_ACT_STOP, HOLD as S8_ACT_HOLD

import mujoco
import numpy as np

from f160_stair import F160StairPolicy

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
                if b in wheel_bodies:
                    m.geom_contype[gi] = 4
                    m.geom_conaffinity[gi] = 1 | 2      # terrain + links
                elif b in robot_bodies:
                    m.geom_contype[gi] = 2
                    m.geom_conaffinity[gi] = 1 | 4      # terrain + wheels
                else:
                    m.geom_contype[gi] = 1
                    m.geom_conaffinity[gi] = 1 | 2 | 4  # robot + terrain
            # stiffer contacts where the scene left MuJoCo's soft defaults
            for gi in range(m.ngeom):
                if (abs(m.geom_solref[gi, 0] - 0.02) < 1e-9
                        and abs(m.geom_solref[gi, 1] - 1.0) < 1e-9):
                    m.geom_solref[gi] = (0.007, 1.0)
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
        if getattr(self, "am_active", False):
            return self.data.actuator_force[self.act].copy()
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


class GetUpS8(Skill):
    """S8 unified getup (P3 S8 feedback controller; getup.hpp SHA 2c1b443e…). Replaces the old v1.6 righting policy.

    Runs on the old as2w_fsm 800 Hz Euler motor plant (the plant S8 was validated on): 20 ms outer target +
    1.25 ms inner torque limiter (torque written directly to motor ctrl).  It does NOT load old getup weights/ONNX.
    Flow: CAPTURE -> (FOLD/BRACE/UNTANGLE) -> RISE -> CONFIRM -> SOFTEN -> HOLD (50/2) -> after 2.0 s stable
    FACTORY_STAND.  Up to 2 retries; 41 s STOP -> zero-torque damping.  SIM_ONLY, not real-robot cleared.
    """
    name = "GETUP"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [2.0] * 4)

    def __init__(self, sim, cfg):
        super().__init__(sim, cfg)
        self.s8 = S8Getup(hip=0.15)
        self.stand12 = s8_stand_pose(0.15)[:12]
        self.hold_ok = 0.0
        self.hold_t = 0.0
        self.done = False
        self.stop_printed = False
        self.phase = 0
        self.retry = 0
        self.status_phase = "CAPTURE"

    def enter(self):
        self.t = 0.0
        self.last_action[:] = 0.0
        self.s8.reset()
        self.hold_ok = 0.0
        self.hold_t = 0.0
        self.done = False
        self.stop_printed = False
        self.phase = 0
        self.retry = 0
        self.status_phase = "CAPTURE"
        print("[getup] S8 统一起身 GETUP  [getup.hpp SHA 2c1b443e…; 50Hz 外环 + 800Hz 内环力矩限幅; 反馈控制, 不加载旧起身权重/ONNX; "
              "收腿→侧撑/翻正→起身→确认→50/2 保持→2s 后 FACTORY_STAND; 最多重试2次; 41s STOP→阻尼; SIM_ONLY 未放行真机]", flush=True)

    def leave(self):
        # let the following skill's out be applied by the main loop on this same tick
        try:
            self.sim.self_stepped = False
        except Exception:
            pass

    def step(self, cmd):
        self.t += CTRL_DT
        sim = self.sim
        q = sim.q16(); dq = sim.dq16(); g = sim.gravity_b(); w = sim.angvel_b()
        q_s = q.copy(); q_s[:12] = np.clip(q_s[:12], S8_LOW, S8_HIGH)
        info = self.s8.tick(q_s, dq, g, w)
        self.phase = info["phase"]; self.retry = info["retry"]; self.status_phase = info["phase_name"]
        dt = float(sim.model.opt.timestep)
        nsub = max(1, int(round(CTRL_DT / dt)))
        for _ in range(nsub):
            q = sim.q16(); dq = sim.dq16()
            q_s = q.copy(); q_s[:12] = np.clip(q_s[:12], S8_LOW, S8_HIGH)
            tau = self.s8.torques(q_s, dq)
            sim.data.ctrl[sim.act] = tau
            mujoco.mj_step(sim.model, sim.data)
            qw = sim.data.qpos[sim.qadr[12:]]
            over = np.abs(qw) > 2.0 * np.pi
            if over.any():
                sim.data.qpos[sim.qadr[12:]] = np.where(over, qw - 2.0 * np.pi * np.sign(qw), qw)
        sim.self_stepped = True
        up = float(sim.upright())
        dev = float(np.max(np.abs(sim.q16()[:12] - self.stand12)))
        if self.phase == S8_ACT_HOLD:
            self.hold_t += CTRL_DT
            if up > 0.96 and dev < 0.30:
                self.hold_ok += CTRL_DT
            else:
                self.hold_ok = 0.0
            if self.hold_ok >= 2.0:
                self.done = True
                print("[getup] S8 HOLD stable 2.0 s (up=%.3f dev=%.3f) -> FACTORY_STAND" % (up, dev), flush=True)
        else:
            self.hold_t = 0.0
            self.hold_ok = 0.0
        if self.phase == S8_ACT_STOP and not self.stop_printed:
            self.stop_printed = True
            print("[getup] S8 STOP (retries=%d) -> zero-torque damping; press R/8/2" % info["retry"], flush=True)
        return sim.q16()      # ignored by main loop (sim.self_stepped=True)

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return "S8 %s%s" % (self.status_phase, (" done" if self.done else ""))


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
    """reference-tracking stunt policy (jump / back360 / ...) from the stunt package."""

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

class F160Walk(Skill):
    """v453 F160 合一模型（上楼/直行；342 obs / 16 act；SIM_ONLY）— 按键选择的第二个合一模型。

    与 v449 一样是"一个模型完成一类行走"；**不含任何场景/楼梯坐标/自动切换逻辑**：
      * 只由按键 v / 手柄 R3 进入；按 2 切回 v449；8/O 站定；0/Select 被动；全部由用户决定。
      * 只用本体可观测：IMU（gyro/gravity/四元数 yaw）、关节 q/dq、轮-地形接触法向力（摆腿限制；
        世界 + 静态地形体，排除机身/腿/轮-轮自身接触）、手柄/键盘指令、接管瞬间 yaw（航向保持参考；
        不读任何场景/世界坐标）。
      * 合同（policies/f160_v453/contract.json / SIM2REAL.md）：342 obs（6×57 newest-first；
        上拍动作=摆腿限制后）/ 16 act；ONNX 内已烘腿 EMA 0.6 + 轮 cap ±0.7558；
        摆腿限制（轮-世界法向力和 <5 N → thigh≤1.20、calf≥−2.65）；腿 target=default+0.25a、轮 target=10a；
        kp55/kd2 腿、kp0/kd2 轮、effort 60/60/90/15；进入后 30 拍零指令 settle（保持历史）。
      * 指令：只支持"前推直行/上楼"：stick vx∈[0,1.2] 线性映射到 F160 vx∈[0,0.60]（训练楼梯速度域
        0.30–0.45；交付评测含 0.30–0.65；FSM 取满 W=0.60 → 实测 flightC 也能上、lab ±10° 更稳）；
        vy、wz 不映射给 F160（该策略在 FSM 世界实测不能倒车/横移/转向）；
        航向保持 = 本体 yaw 相对进入模型瞬间 yaw：wz=clip(1.0*(heading_ref−yaw), ±0.6)
        （交付评测协议的外部航向保持；--no-f160-heading-hold 可关）。
      * 行为边界（2026-12-21 修复 load 计数 + native 物理档 + 满 W=0.60 后实测）：
        W 直行/上楼 **lab（yaw 0/±10°）/ wide（0/+10°）/ long（0/+10°）/ flightB / flightC
        均可上并 8 站定在顶平台**；flightC 需在 ~5.8–7.0 s（x0 −10.2..−10.65）按 8（4 起点 ×
        7 个时刻全部 FS 落到平台；不要拖到 7 s 以后）；long yaw−10° 仍偏弱（会停在台阶/晃，不保证）。
        零指令/松杆 **不会停**（继续约 0.47 m/s 前移）——到顶/要停请按 8/O 站定
        （F160→FACTORY_STAND 在平台上实测稳）或按 2 切 v449（零杆会刹停）；不能倒车/转向/横移
        （vy/wz 不映射；反向 stick 被钳为 0，仍缓慢前移，native 档下会有晃动 up_min≈0.69 但不倒）。
      * 物理合同档（2026-12-21 诊断后加，默认开）：F160 训练/评测是 5 ms + implicitfast + elliptic +
        impratio 10（交付 `sim/robot.xml`），而 FSM 默认 1.25 ms Euler + pyramidal + impratio 1。
        消融显示只切这四个积分/接触选项，FSM 世界里 F160 的「四轮同时失载」比例从 ~0.78 降到
        ~0.21（native 0.24–0.44），对角交替步态恢复；flightC 从 0/3 变多起点可上。
        进入 F160WALK 时 `sim.model.opt` 切到 F160 档（5 ms / implicitfast / elliptic / impratio 10，
        4 子步）；离开恢复 FSM 默认（`--f160-plant fsm` 可强制 F160 也用 FSM 默认档做对照）。
        只切物理积分档，不改机器人质量/碰撞/摩擦/增益（仍是 FSM 机器人）；纯模型合同，不读场景/位置。
      * 失败保护：upright<0.53 或 fallen → PASSIVE（沿用 FSM 倾斜保护）。
    """

    name = "F160WALK"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [2.0] * 4)
    SRC_VX = 1.2
    FWD_VX = 0.60       # full stick -> F160 vx 0.60 (delivery eval range 0.30-0.65; trained stair 0.30-0.45)
    HEADING_GAIN = 1.0
    HEADING_CLIP = 0.6
    SETTLE = 30
    FALL_GZ = -0.53

    def __init__(self, sim, cfg):
        super().__init__(sim, cfg)
        self.policy_path = cfg.get("f160_policy_path")
        self.pol = F160StairPolicy(self.policy_path) if self.policy_path else None
        self.heading_hold = bool(cfg.get("f160_heading_hold", True))
        self.wheels = {int(sim.model.body(nm).id): i for i, nm in enumerate(
            ("FL_foot", "FR_foot", "RL_foot", "RR_foot"))}
        self.rearm()

    def _yaw(self):
        w, x, y, z = [float(v) for v in self.sim.data.qpos[3:7]]
        return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

    def rearm(self):
        self.t = 0.0
        self.settle_left = self.SETTLE
        self.heading_ref = self._yaw()
        self.fallen = False
        self.last_action[:] = 0.0
        if self.pol is not None:
            self.pol.reset()

    def enter(self):
        super().enter()
        self.rearm()

    def _wheel_loads(self):
        """Wheel vs TERRAIN contact normal force sum (proprioceptive contact load).

        FIX 2026-12-21: terrain in the FSM world is NOT all in body 0 -- the lab /
        flightB / flightC / wide / long stairs are static child bodies (stair_flights,
        wide_stair, long_stair, ...).  Counting only contacts with body 0 therefore
        missed every wheel-step contact: loads collapsed to ~0 on stairs, the F160
        swing limit (load < 5 N -> thigh<=1.20, calf>=-2.65) fired on ALL four legs
        all the time, and the trot gait / climb quality degraded.  Count every wheel
        contact whose other body is NOT a robot body (world + static terrain bodies),
        which is exactly the handoff contact_scan semantics (wheel vs world).
        """
        m, d = self.sim.model, self.sim.data
        if not hasattr(self, "_robot_bodies"):
            names = ["base_link", "JT128"] + ["%s_%s" % (leg, p) for leg in ("FL", "FR", "RL", "RR")
                                               for p in ("hip", "thigh", "calf", "foot")]
            self._robot_bodies = set()
            for n in names:
                try:
                    self._robot_bodies.add(int(m.body(n).id))
                except Exception:
                    pass
        loads = np.zeros(4)
        for c in range(d.ncon):
            con = d.contact[c]
            b1 = int(m.geom_bodyid[con.geom1]); b2 = int(m.geom_bodyid[con.geom2])
            f = float(d.efc_force[con.efc_address]) if con.efc_address >= 0 else 0.0
            if b1 in self.wheels and b2 not in self._robot_bodies:
                loads[self.wheels[b1]] += f
            elif b2 in self.wheels and b1 not in self._robot_bodies:
                loads[self.wheels[b2]] += f
        return loads

    def step(self, cmd):
        self.t += CTRL_DT
        q = self.sim.q16(); dq = self.sim.dq16()
        if self.settle_left > 0:
            c = (0.0, 0.0, 0.0)
            self.settle_left -= 1
        else:
            vx = float(np.clip(cmd[0], 0.0, self.SRC_VX)) * (self.FWD_VX / self.SRC_VX)
            wz = 0.0
            if self.heading_hold:
                wz = float(np.clip(self.HEADING_GAIN * (self.heading_ref - self._yaw()),
                                   -self.HEADING_CLIP, self.HEADING_CLIP))
            c = (vx, 0.0, wz)
        rec = self.pol.act(self.sim.angvel_b(), self.sim.gravity_b(), c, q, dq, self._wheel_loads())
        self.last_action = rec["applied"].astype(np.float32)
        target = STAND.copy()
        target[:12] = rec["q_target"]
        target[12:] = rec["wheel_target"]
        if float(self.sim.gravity_b()[2]) > self.FALL_GZ:
            self.fallen = True
        return target

    def status(self):
        return "v453-F160 m160 342/16 kp55/2 wheelkd2 [合一模型·上楼/直行] settle_left=%d hdg=%s" % (
            self.settle_left, "on" if self.heading_hold else "off")


class FSM:
    # flip safety (2026-12-16): backflip/sideflip tapes assume a standing start and
    # are handed to FACTORY_STAND only once the robot is really standing.
    FLIP_REST_V = 0.08        # m/s horizontal base speed to launch a flip
    FLIP_REST_UP = 0.90       # upright to launch a flip
    FLIP_SETTLE_S = 0.20      # FACTORY_STAND hold before launching the flip
    FLIP_QUEUE_MAX = 5        # queued consecutive flip requests
    # v453 F160 合一模型（按键 v / R3；--no-f160 关闭）。无自动切换/无场景识别。
    F160_ENABLED = True
    # Physics contract profiles (model-level only; NOT scene logic).  F160 was trained and
    # evaluated in MuJoCo with 5 ms implicitfast + elliptic + impratio 10; the FSM world
    # default is 1.25 ms Euler + pyramidal + impratio 1.  Ablation: switching only these
    # four options restores near-native trot on the FSM robot (both-unloaded 0.78 -> 0.21).
    FSM_PLANT = {"dt": 0.00125, "integrator": 0, "cone": 0, "impratio": 1.0}
    F160_PLANT = {"dt": 0.005, "integrator": 3, "cone": 1, "impratio": 10.0}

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
        self.am_arm = False
        self.am_ticks = 0
        self.am_live_exit = False
        self.switch(start)

    def request_motion(self, token):
        from anymotion_fsm import LiveMotion
        if (self.name not in ("FACTORY_STAND", "FLATWALK") or self.flip_arm
                or self.flip_queue or self.am_arm or self.stand_arm):
            raise ValueError(f"AnyMotion busy in {self.name}")
        if "ANYMOTION" not in self.skills:
            factory = self.skills["FACTORY_STAND"]
            self.skills["ANYMOTION"] = LiveMotion(
                self.sim, factory.cfg["root"], CANON, STAND, factory)
        am = self.skills["ANYMOTION"]
        am.prepare(token)
        self.am_arm = True
        self.am_ticks = 0
        self.settle_t = 0.
        if self.name == "FLATWALK":
            self.stand_arm = True
        print(f"[AnyMotion] armed {am.route}", flush=True)

    def _motion_step(self):
        am = self.skills["ANYMOTION"]
        try:
            nxt = am.advance()
        except Exception:
            am.outcome = "ERROR"
            self.switch("PASSIVE", blend=0.)
            raise
        if nxt:
            am.outcome = nxt
            print(f"[AnyMotion] {am.requested} -> {nxt} pass={am.passed} "
                  f"{json.dumps(am.results, allow_nan=False)}", flush=True)
            self.switch(nxt, blend=0.)
        return self.sim.target.copy()

    # -- helpers
    def _set_plant(self, name):
        """Apply the model-level physics contract for the active unified model (no scene data)."""
        p = self.F160_PLANT if name == "F160WALK" else self.FSM_PLANT
        self.sim.set_timestep(p["dt"])
        self.sim.model.opt.integrator = int(p["integrator"])
        self.sim.model.opt.cone = int(p["cone"])
        self.sim.model.opt.impratio = float(p["impratio"])
        if hasattr(self.sim, "clear_solver"):
            try:
                self.sim.clear_solver()
            except Exception:
                pass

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
        if name.startswith("AM/"):
            return self.request_motion(name[3:])
        if name == "ANYMOTION":
            raise ValueError("Select AM/<index> or AM/<name>")
        if self.name == "ANYMOTION":
            if name == "PASSIVE":
                self.skills[self.name].outcome = "INTERRUPTED"
                self.switch(name, blend=0.)
            else:
                print(f"[AnyMotion] busy, ignored {name}", flush=True)
            return
        if self.am_arm:
            self.am_arm = self.stand_arm = False
            self.skills["ANYMOTION"].outcome = "CANCELLED"
        # 合一模型切换：v/R3 -> F160（直接切；无场景/自动判断）。v449 由 2/□ 正常进入。
        if name == "F160WALK":
            if not self.F160_ENABLED:
                print("[model] F160 合一模型 disabled (--no-f160)", flush=True)
                return
            if self._flip_busy():
                print(f"[model] flip busy, ignored {name}", flush=True)
                return
            if self.flip_arm is not None or self.flip_queue:
                self.flip_arm = None
                self.flip_queue.clear()
                self.settle_t = 0.0
                print("[flip] disarmed", flush=True)
            self.stand_arm = False
            self.switch("F160WALK", blend=0.0)
            print("[model] -> F160 合一模型 (v453 F160；前推直行/上楼；8=站定 2=v449)", flush=True)
            return
        if name == "FLATWALK" and self.name == "F160WALK":
            print("[model] -> v449 合一模型 (342+mem4；平地/转向/倒车/楼梯)", flush=True)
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
            if self.name == "F160WALK":
                # F160 has no stand/brake branch: hand to FACTORY_STAND first, then arm.
                self.switch("FACTORY_STAND")
            print(f"[flip] arm {name}: brake -> FACTORY_STAND -> flip", flush=True)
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
        if self.name == "ANYMOTION" and name != self.name:
            self.sim.am_active = False
            self.am_live_exit = name == "FACTORY_STAND"
        if name in ("PASSIVE", "GETUP"):
            if self.am_arm:
                self.skills["ANYMOTION"].outcome = "INTERRUPTED"
            self.am_arm = False
        # already in that state: never re-enter (re-entering resets the command
        # shaper to 0 and makes the motion stutter)
        if name == self.name:
            return
        if self.name == "GETUP" and hasattr(self.skills.get("GETUP"), "leave"):
            self.skills["GETUP"].leave()
        # pressing 2 enters the flat-walk policy directly (no FIXED_STAND state);
        # the pose reset that this needs is done inside FlatWalk.enter
        self.pending = None
        if blend is None:
            # the flip must reach 55/2 immediately: a gain ramp here happens exactly
            # during the launch phase and the legs are too soft to jump
            blend = (0.0 if (name in ("BACKFLIP", "SIDEFLIP", "F160WALK") or name.startswith("STUNT"))
                     else 3.0 if name == "FACTORY_STAND"
                     else 1.5 if name in ("FLATWALK", "BIPED_LAND") else 0.8)
        sk = self.skills[name]
        # the trick tapes and the backflip reference all start from the official
        # stand pose: normalise the legs so the first frame does not yank them
        if (name in ("FLATWALK", "TRICKS", "BACKFLIP", "SIDEFLIP")
                and self.name not in ("FLATWALK", "F160WALK")):
            # entering a pose-based state from stand/other: normalise legs.
            # Model switch between the two walking models (v449 <-> F160) must NOT
            # teleport the legs in mid-stride (direct key switching).
            if not (self.am_live_exit and name == "FLATWALK"):
                self._reset_legs_to_stand()
        if name != "FACTORY_STAND":
            self.am_live_exit = False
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
        self._set_plant(name)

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
        if self.name == "F160WALK":
            # F160 model consumes the raw stick itself (only forward vx is mapped);
            # no v449 command shaper / no heading-assist graph wrapper here.
            self.cmd = np.array([np.clip(target[0], -0.8, 1.2),
                                 np.clip(target[1], -0.6, 0.6),
                                 np.clip(target[2], -1.2, 1.2)], float)
            return self.cmd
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
        if self.am_arm:
            target_cmd = np.zeros(3)
            self.am_ticks += 1
            ready = (self.name == "FACTORY_STAND" and self.sim.upright() > .98
                     and np.linalg.norm(self.sim.data.qvel[:2]) < self.FLIP_REST_V
                     and np.linalg.norm(self.sim.angvel_b()) < .3)
            self.settle_t = self.settle_t + CTRL_DT if ready else 0.
            if self.settle_t >= self.FLIP_SETTLE_S:
                self.am_arm = False
                self.switch("ANYMOTION", blend=0.)
                self.sim.am_active = True
            elif self.am_ticks >= 250:
                self.am_arm = self.stand_arm = False
                self.skills["ANYMOTION"].outcome = "REST_TIMEOUT"
                print("[AnyMotion] rest timeout", flush=True)
        if self.name == "ANYMOTION":
            return self._motion_step()
        self.getup_cool = max(0.0, self.getup_cool - CTRL_DT)
        # NOTE (2026-12-21): the state machine does NOT read scene/stair geometry or
        # world position; stick -> model / keys -> model.  No approach assist, no
        # auto terrain/stair recognition, no auto top/platform detection.
        cmd = self.shape(target_cmd)
        # flip arming: brake to rest, sit in FACTORY_STAND, then launch
        if self.flip_arm is not None:
            cmd = self.shape(np.zeros(3))
            self._flip_arm_step()
        elif self.stand_arm:
            cmd = self.shape(np.zeros(3))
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
        _tilt_stop = ((self.name == "FLATWALK" or self.name == "F160WALK")
                      and (float(self.sim.upright()) < 0.53
                           or getattr(sk, "fallen", False)))
        if _tilt_stop:
            self.fall_t = 0.0
            self.flip_arm = None
            self.flip_queue.clear()
            self.settle_t = 0.0
            self.stand_arm = False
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


def build(args):
    root = Path(args.root)
    model = getattr(args, "model", "flat/as2w_scene.xml")
    sim = Sim(root / model)
    cfg = {"auto_glide": not args.no_auto_glide, "trick": args.trick,
           "root": str(root),
           "backflip_ref": str(root / "assets" / "backflip-reference.npz")}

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
        "GETUP": GetUpS8(sim, cfg),
        "FLATWALK": _flat,
        "F160WALK": F160Walk(sim, dict(
            cfg, f160_policy_path=str(root / "policies" / "f160_v453" / "policy.onnx"),
            f160_heading_hold=not getattr(args, "no_f160_heading_hold", False))),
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
      L2 (fine)    : all axes x0.4; R2 + face/shoulder buttons: AnyMotion
      Cross (X)    : stop (zero command)      Circle (O)  : FACTORY_STAND
      Triangle     : GETUP                    Square ([]) : FLATWALK
      L1           : SIDEFLIP (侧空翻)         R1          : BACKFLIP (后空翻)
      R3           : 合一模型 F160（直行/上楼；8/O 站定，2/□ 切回 v449）
      D-pad        : up=jump down=sit left=twist right=shake
      Select       : PASSIVE (motion off)     Start       : reset (R)
      PS           : stop

    --unified-pad (2026-12-28; DEFAULT ON incl. ./run.sh; also used by new-FSM legacy wrapper):
      base D-pad and L1/R1 are disabled (no jump/sit/twist/shake, no sideflip/backflip);
      R2 layer stays AnyMotion (R2+←/→ browse, R2+↑/↓ family, R2+L2/R3 play, R2+L3 preview,
      R2+□100 △82 ○70 L1 103 R1 94 direct); single R3=F160, △=getup, □=v449, ○=stand, ×=stop, PS=stop.
      --legacy-pad restores the original old-FSM flips/D-pad actions when needed.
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
        "r3": "f160walk", "l3": "camera",
    }
    DPAD_ACTION = {(0, -1): "jump", (0, 1): "sit", (-1, 0): "twist", (1, 0): "shake"}
    AM_HAT = {(-1, 0): "am_prev", (1, 0): "am_next",
              (0, -1): "am_family_prev", (0, 1): "am_family_next"}
    AM_BUTTON = {"square": "AM/100", "triangle": "AM/82", "circle": "AM/70",
                 "l1": "AM/103", "r1": "AM/94", "r3": "am_play", "l3": "am_preview"}
    AX_X, AX_Y, AX_Z, AX_RX, AX_RY, AX_RZ = 0, 1, 2, 3, 4, 5
    AX_HATX, AX_HATY = 16, 17
    EV_KEY, EV_ABS = 1, 3
    DEADZONE = 0.12
    # full-deflection command = v398 capability (no extra cap):
    # forward vx 1.2, reverse -0.8, vy +-0.4, wz +-0.8; L2 = fine x0.4
    ENVELOPE = (1.20, 0.40, 0.80)
    ENVELOPE_REV = (0.80, 0.40, 0.80)
    FINE = 0.4

    def __init__(self, dev=None, debug=False, verbose=True, unified_pad=False):
        self.dev = dev or None
        self.unified_pad = bool(unified_pad)
        self.debug = debug
        self.verbose = verbose
        self.fd = None
        self.path = None
        self.name = ""
        self.lock = threading.Lock()
        self.axes = {}
        self.hat = (0, 0)
        self.actions = []
        self.btn_action = dict(self.BTN_ACTION)
        self.dpad_action = dict(self.DPAD_ACTION)
        if self.unified_pad:
            # new-FSM legacy guest layer: no old flip/jump/sit/twist/shake on the pad;
            # R2 layer (AM_BUTTON/AM_HAT) is applied in _emit/_hat_event and is unaffected.
            self.btn_action["l1"] = None
            self.btn_action["r1"] = None
            self.dpad_action = {}
        self.r2 = False
        self._l2_ready = False
        self._repeat_at = None
        self._pending = []
        self._dropped = False
        self._neutral_required = False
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
            return (self.dev, r[0]) if r and r[1] else None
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
        if self._thread is not None:
            self._thread.join(timeout=2)

    def _sync_axes(self, fd):
        # evdev emits changes only. Read R2 and the hat even if already held.
        axes = {}
        for code in (self.AX_X, self.AX_Y, self.AX_Z, self.AX_RX, self.AX_RY,
                     self.AX_RZ, self.AX_HATX, self.AX_HATY):
            try:
                info = self._ioctl(fd, 0x80184540 + code, bytes(24))  # EVIOCGABS
                axes[code] = struct.unpack_from("<i", info)[0]
            except OSError:
                continue
        with self.lock:
            self.axes = axes
            self.hat = (axes.get(self.AX_HATX, 0), axes.get(self.AX_HATY, 0))
            self._repeat_at = None
            self.r2 = axes.get(self.AX_RZ, 0) > 180
            self._l2_ready = self.r2 and axes.get(self.AX_Z, 0) <= 25
            self._neutral_required = True

    def _disconnect(self):
        fd, self.fd = self.fd, None
        if fd is not None:
            os.close(fd)
        self._pending.clear()
        self._dropped = False
        with self.lock:
            self.axes.clear()
            self.r2 = False
            self._repeat_at = None
            self.hat = (0, 0)
            self.actions[:] = ["stop"]

    def _open(self):
        found = self._find()
        if not found:
            return False
        path, name = found
        try:
            fd = os.open(path, os.O_RDONLY | getattr(os, "O_NONBLOCK", 0))
        except OSError:
            return False
        self._sync_axes(fd)
        self.fd, self.path, self.name = fd, path, name
        self._open_events += 1
        if self.verbose:
            print(f"[pad] {name} @ {path}", flush=True)
            if self.unified_pad:
                print("[pad] LX/LY=move(vx +1.2/-0.8, vy ±0.4)  RX=turn(wz ±0.8)  L2=fine(x0.4) | X/PS=stop  O=stand  △=getup  □=walk(v449)  R3=F160 | L3=视角(follow/chase/free) | "
                      "base D-pad & L1/R1 disabled (unified-pad) | Select=passive Start=reset | "
                      "Hold R2: ←/→ browse ↑/↓ family L2/R3 play L3 preview □100 △82 ○70 L1 103 R1 94",
                      flush=True)
            else:
                print("[pad] LX/LY=move(vx +1.2/-0.8, vy ±0.4)  RX=turn(wz ±0.8)  L2=fine(x0.4) | X=stop  O=stand  "
                      "△=getup  □=walk | L1=sideflip  R1=backflip | L3=视角 follow/chase/free | "
                      "D-pad: ↑jump ↓sit ←twist →shake | Select=passive Start=reset PS=stop | "
                      "Hold R2: ←/→ browse ↑/↓ family L2 or R3 play L3 preview",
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
                self._disconnect()
                if self.debug:
                    print("[pad] device lost, retrying", flush=True)
                time.sleep(0.5)
                continue
            for off in range(0, len(data) - 23, 24):
                _s, _us, typ, code, val = fmt.unpack_from(data, off)
                if self.debug:
                    print(f"[pad:raw] type={typ} code={code:#x} value={val}", flush=True)
                self._event(typ, code, val)
        self._disconnect()

    def _event(self, typ, code, val):
        # Decode whole SYN_REPORTs so button/axis order in one USB packet
        # cannot turn an R2 shortcut into the original unmodified flip.
        if typ == 0 and code == 3:  # SYN_DROPPED
            self._pending.clear()
            self._dropped = True
            with self.lock:
                self.actions[:] = ["stop"]
                self.axes.clear()
                self.r2 = False
                self._repeat_at = None
            return
        if typ != 0 or code != 0:
            if not self._dropped and typ in (self.EV_KEY, self.EV_ABS):
                self._pending.append((typ, code, val))
            return
        if self._dropped:
            self._dropped = False
            if self.fd is not None:
                self._sync_axes(self.fd)
            return
        events, self._pending = self._pending, []
        with self.lock:
            previous = self.r2
            self.axes.update({c: v for t, c, v in events if t == self.EV_ABS})
            trigger = self.axes.get(self.AX_RZ, 0)
            self.r2 = trigger > (120 if previous else 180)
            # L2 alone is fine drive. Require R2 first and a fresh L2 pull.
            left = self.axes.get(self.AX_Z, 0)
            play = previous and self.r2 and self._l2_ready and left > 180
            if not self.r2 or left > 180:
                self._l2_ready = False
            elif left <= 25:
                self._l2_ready = True
            # Ignore ambiguous presses while pulling or releasing the trigger.
            partial = not self.r2 and (trigger > 0 or previous)
            if not self.r2:
                self._repeat_at = None
        self._hat_event(partial)
        if play and not any(t == self.EV_KEY and v == 1 and c in self.BTN_NAMES
                            for t, c, v in events):
            self._emit("r2+l2", "am_play")
        for t, c, v in events:
            if t == self.EV_KEY and v == 1:
                button = self.BTN_NAMES.get(c)
                if button and not (partial and button in self.AM_BUTTON):
                    self._emit(button, self.btn_action.get(button))

    def _hat_event(self, partial=False):
        with self.lock:
            nx = int(self.axes.get(self.AX_HATX, 0))
            ny = int(self.axes.get(self.AX_HATY, 0))
            old = self.hat
            if (nx, ny) == old:
                return
            self.hat = (nx, ny)
            modified = self.r2
            self._repeat_at = (time.monotonic() + 0.45
                               if modified and old == (0, 0) and nx and not ny else None)
        if partial or old != (0, 0):
            return
        act = (self.AM_HAT if modified else self.dpad_action).get((nx, ny))
        if act:
            self._emit("d-pad", act)

    def _emit(self, src, act):
        with self.lock:
            if self.r2 or self.axes.get(self.AX_RZ, 0) > 180:
                act = self.AM_BUTTON.get(src, act)
            if not act:
                return
            if src != "d-pad":
                self._repeat_at = None
            if act in ("stop", "reset", "passive"):
                self._neutral_required = True
            self.actions.append(act)
        if self.verbose:
            print(f"[pad] {src} -> {act}", flush=True)

    # ---- state for the main loop ----------------------------------------
    def take_actions(self):
        with self.lock:
            out, self.actions = self.actions, []
            # Only browsing repeats. A held button can never replay a skill.
            if self._repeat_at is not None and time.monotonic() >= self._repeat_at:
                if not out:
                    out.append(self.AM_HAT[self.hat])
                self._repeat_at = time.monotonic() + 0.12
        return out

    def command(self, *, motion_busy=False):
        """Current stick/trigger command (vx, vy, wz) or None when centered."""
        with self.lock:
            if motion_busy:
                self._neutral_required = True
                return None
            ax = dict(self.axes)
            if self._neutral_required:
                if any(abs(ax.get(k, 128) - 128) > 14 for k in (self.AX_X, self.AX_Y, self.AX_RX)):
                    return None
                self._neutral_required = False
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
    ap.add_argument("--list-anymotion", action="store_true", help="list the 104 live FSM clips")
    ap.add_argument("--anymotion", help="headless sequence, e.g. 100,Q2Q_back360,82")
    ap.add_argument("--script", default="")
    ap.add_argument("--no-auto-glide", action="store_true")
    ap.add_argument("--trick", default="sit")
    ap.add_argument("--model", default="flat/as2w_scene.xml",
                    help="scene XML (default flat/as2w_scene.xml = the single unified world map)")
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
    ap.add_argument("--unified-pad", action="store_true", default=True,
                    help="unified pad (DEFAULT ON since 2026-12-28, incl. ./run.sh): base D-pad & L1/R1 disabled (no jump/sit/twist/shake or sideflip/backflip); R2 layer=AnyMotion (R2+←/→ browse, R2+↑/↓ family, R2+L2/R3 play, R2+L3 preview, R2+□100 △82 ○70 L1 103 R1 94 direct); R3=F160, △=getup, □=v449, PS=stop.")
    ap.add_argument("--legacy-pad", action="store_true",
                    help="restore the old FSM standalone pad mapping (D-pad jump/sit/twist/shake; L1/R1 sideflip/backflip); R2 AnyMotion layer still works. Default is unified pad.")
    ap.add_argument("--gamepad-test", type=float, default=0.0, metavar="SECS",
                    help="only monitor the gamepad for SECS seconds (no MuJoCo) and exit")
    ap.add_argument("--no-f160", action="store_true",
                    help="disable the v453 F160 unified model (key v / R3 ignored): models = v449 only")
    ap.add_argument("--no-f160-heading-hold", action="store_true",
                    help="disable the F160 model's body-yaw heading hold (default: hold the entry yaw via IMU yaw)")
    ap.add_argument("--f160-plant", choices=["native", "fsm"], default="native",
                    help="F160WALK physics profile: native = 5 ms implicitfast/elliptic/impratio10 (F160 eval contract; default) | fsm = FSM 1.25 ms Euler")
    ap.add_argument("--no-input-filter", action="store_true",
                    help="disable the high-speed gamepad stick-noise filter (|vx|>=0.6: ignore |vy|<0.2 / |wz|<0.12)")
    ap.add_argument("--cmd", default="0,0,0")
    ap.add_argument("--log", default="", help="motion log CSV path (optional)")
    args = ap.parse_args()
    if args.legacy_pad:
        args.unified_pad = False
    if args.list_anymotion:
        from anymotion_fsm import catalog
        for i, name in enumerate(catalog(args.root)["clips"], 1):
            print(f"{i:3d} {name}")
        return
    if args.anymotion is not None:
        if args.script or args.gamepad_test or not all(s.strip() for s in args.anymotion.split(",")):
            ap.error("--anymotion needs a nonempty sequence without --script or --gamepad-test")
        args.headless = True

    if args.gamepad_test > 0:
        from anymotion_pad import MotionPicker
        picker = MotionPicker(args.root)
        gp = Gamepad(dev=args.gamepad_dev or None, debug=args.gamepad_debug, verbose=True, unified_pad=args.unified_pad)
        gp.start()
        t0 = time.time()
        last = None
        while time.time() - t0 < args.gamepad_test:
            pc = gp.command()
            acts = tuple(picker.resolve(gp.take_actions()))
            st = (None if pc is None else tuple(round(float(x), 3) for x in pc), acts,
                  gp.connected(), gp.r2)
            if st != last:
                print(f"[pad:test] cmd={st[0]} actions={list(st[1])} connected={st[2]} R2={st[3]}",
                      flush=True)
                last = st
            time.sleep(0.02)
        gp.stop()
        return

    sim, skills = build(args)
    fsm = FSM(sim, skills, "FACTORY_STAND")
    if getattr(args, "no_f160", False):
        fsm.F160_ENABLED = False
    if getattr(args, "f160_plant", "native") == "fsm":
        fsm.F160_PLANT = dict(fsm.FSM_PLANT)
    cmd = np.array([float(x) for x in args.cmd.split(",")])
    log = MotionLog(args.log, sim) if args.log and args.headless else None

    if args.headless:
        plan = [("AM/"+s.strip(), None) for s in args.anymotion.split(",")] if args.anymotion else []
        for part in args.script.split(","):
            if part.strip():
                n, d = part.split(":")
                plan.append((n.strip(), float(d)))
        out = []
        failed = False
        for name, dur in plan:
            # go through request(): flips arm/brake first and consecutive requests
            # queue exactly like pad/key presses in the interactive mode
            fsm.request(name)
            am = skills["ANYMOTION"] if name.startswith("AM/") else None
            settle = 0
            for _ in range(1500 if dur is None else int(round(dur / CTRL_DT))):
                _out = fsm.step(np.zeros(3) if dur is None else cmd)
                if getattr(fsm.sim, "self_stepped", False):
                    fsm.sim.self_stepped = False
                else:
                    fsm.sim.apply(_out)
                    fsm.sim.step()
                if log is not None:
                    log.write(sim.data.time, fsm, np.zeros(3) if dur is None else cmd)
                if dur is None and am.outcome:
                    if not am.passed or fsm.name != "FACTORY_STAND" or sim.upright() <= .98:
                        failed = True
                        break
                    settle += 1
                    if settle > 50:
                        break
            st = skills[fsm.name]
            row = {"state": fsm.name, "req": name, "z": round(float(fsm.sim.base_pos()[2]), 4),
                   "upright": round(float(fsm.sim.upright()), 4),
                   "status": st.status()}
            if am:
                failed |= not am.passed or (dur is None and settle <= 50)
                row.update(outcome=am.outcome, segments=am.results, passed=not failed)
            print("[smoke]", json.dumps(row, ensure_ascii=False), flush=True)
            out.append(row)
            if failed:
                break
        print(json.dumps(out, ensure_ascii=False))
        if log is not None:
            log.close()
        if failed:
            raise SystemExit(2)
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
           "log": False, "trick_cycle": False, "camera": False}
    trick_order = ["sit", "shake", "twist", "jump"]

    # ---- gamepad: auto-detect DualSense (or --gamepad-dev PATH) -----------
    gp = None
    pad_suppress = [0.0]
    if not args.no_gamepad:
        from anymotion_pad import MotionPicker
        picker = MotionPicker(args.root)
        gp = Gamepad(dev=args.gamepad_dev or None, debug=args.gamepad_debug, verbose=True, unified_pad=args.unified_pad)
        gp.start()
        if args.unified_pad:
            print("[pad] --unified-pad: base D-pad & L1/R1 disabled; R2=AnyMotion layer (←/→ browse, ↑/↓ family, L2/R3 play, L3 preview, □100 △82 ○70 L1 103 R1 94); R3=F160, △=getup, □=v449, ○=stand, ×/PS=stop, Select=passive, Start=reset; single L3 = 视角 follow→chase→free", flush=True)

    am_digits = None

    def apply_key(ch):
        nonlocal am_digits
        ch = ch.lower()
        if ch == "y":
            am_digits = ""
            print("[AnyMotion] type 1..104 then Enter, Esc cancels", flush=True)
            return
        if am_digits is not None:
            if ch in "0123456789" and len(am_digits) < 3:
                am_digits += ch
            elif ch in ("\b","\x7f"):
                am_digits = am_digits[:-1]
            elif ch in ("\r","\n"):
                if am_digits:
                    req["state"] = "AM/"+am_digits
                am_digits = None
            else:
                am_digits = None
            return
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
        elif ch == "v":
            req["state"] = "F160WALK"
        elif ch == "r":
            req["reset"] = True
        elif ch == "x":
            req["camera"] = True
        elif ch == "c":
            req["colors"] = True
        elif ch == "l":
            req["log"] = True

    def key_cb(key):
        try:
            apply_key({257:"\n",335:"\n",259:"\b",256:"\x1b"}.get(key, chr(key-272 if 320 <= key <= 329 else key)))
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

    # MuJoCo 3.2.3 launches a daemon render thread. close() only requests exit.
    before_viewer = set(threading.enumerate())
    win = make_viewer()
    viewer_threads = [t for t in threading.enumerate()
                      if t not in before_viewer and t.daemon and "_launch_internal" in t.name]

    # camera modes (2026-12-28): x / gamepad L3 cycles follow -> chase -> free
    #   follow: old fixed az=315 third-person position-follow (default; stable for AnyMotion flips)
    #   chase : follow robot heading (camera azimuth = robot yaw), lookat robot
    #   free  : mouse orbit; lookat still follows robot
    cam_state = {"mode": "follow", "yaw_s": None}

    def toggle_cam():
        nxt = {"follow": "chase", "chase": "free", "free": "follow"}[cam_state["mode"]]
        cam_state["mode"] = nxt
        cam_state["yaw_s"] = None
        try:
            if nxt == "follow":
                win.cam.azimuth = 315.0; win.cam.elevation = -18.0; win.cam.distance = 3.2
            elif nxt == "chase":
                win.cam.elevation = -27.0; win.cam.distance = 3.2
        except Exception:
            pass
        print("[view] camera -> %s  (x / 手柄 L3 循环: follow固定方位跟随 → chase朝向跟随 → free鼠标自由+lookat跟随)" % nxt, flush=True)

    print("[view] 默认相机 follow（跟随机器人位置，az=315）；x / 手柄 L3 切换 follow→chase→free；鼠标左键拖动=旋转视角", flush=True)
    print("[AnyMotion] Y + 1..104 + Enter | R2 + □100 △82 ○70 L1 103 R1 94 | Select=PASSIVE", flush=True)
    print("[AnyMotion] Hold R2: ←/→ browse ↑/↓ family L3 preview L2 or R3 play", flush=True)
    print("[keys] 8=stand 1=getup 2=合一模型v449 v=合一模型F160(直行/上楼；8停) 3=sit 4=shake 5=twist 9=jump "
          "6=backflip t=spin f=sideflip j=jump k=back360 l=left360 b=back450 n=front450 m=front450d g=stand2handstand h=handstand2stand o=hjump u=hjump2 p=l360dr 0=passive "
          "W/S=vx+1.2/-0.8 A/D=vy±0.4 Q/E=wz±0.8 (可组合,按 v398 能力满量程) space=stop R=reset x=视角(follow/chase/free)  + 手柄DualSense(自动识别: 左摇杆走[满=+1.2/-0.8]/右摇杆转[满=±0.8]/L2慢速×0.4/X停/O站/△起身/□走/L1侧空翻/R1后空翻/方向键小动作/L3视角)  鼠标左键拖动=旋转视角", flush=True)
    if sys.stdin.isatty():
        print("[keys] type in THIS terminal (no Enter); the viewer window steals WASD",
              flush=True)
    print(f"[keys] scene {args.model}  state {fsm.name}", flush=True)
    try:
        print(f"[flat] {skills['FLATWALK'].status()}", flush=True)
    except Exception:
        pass
    try:
        print(f"[f160] {skills['F160WALK'].status()} enabled={fsm.F160_ENABLED}", flush=True)
    except Exception:
        pass
    try:
        while win.is_running():
            t0 = time.time()
            if gp is not None:
                for act in picker.resolve(gp.take_actions()):
                    if act in ("stop", "reset", "passive"):
                        req.update(state=None, trick=None, trick_cycle=False)
                        am_digits = None
                        v.update(vx=0.0, vy=0.0, wz=0.0)
                        last_move[0] = 0.0
                        pad_suppress[0] = time.time() + 0.3
                    if act == "stop":
                        if fsm.am_arm:
                            req["state"] = "FACTORY_STAND"
                    elif act == "reset":
                        req["reset"] = True
                    elif act == "trick_cycle":
                        req["trick_cycle"] = True
                    elif act and act.startswith("AM/"):
                        req["state"] = act
                    elif act == "camera":
                        req["camera"] = True
                    elif act in ("jump", "sit", "twist", "shake"):
                        req["trick"] = act
                        req["state"] = "TRICKS"
                    elif act:
                        req["state"] = {"stand": "FACTORY_STAND", "getup": "GETUP",
                                        "walk": "FLATWALK", "spin": "SPIN",
                                        "backflip": "BACKFLIP", "sideflip": "SIDEFLIP",
                                        "passive": "PASSIVE", "f160walk": "F160WALK"}.get(act)
            if req["camera"]:
                req["camera"] = False
                toggle_cam()
            if req["reset"]:
                req["reset"] = False
                fsm.am_arm = False
                fsm.am_live_exit = False
                req["state"] = None
                am_digits = None
                fsm.flip_arm = None
                fsm.flip_queue.clear()
                fsm.settle_t = 0.0
                fsm.stand_arm = False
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
                skills["TRICKS"].cfg["trick"] = tr
                if fsm.name == "TRICKS":
                    fsm.skills["TRICKS"].enter()   # restart the tape in place
                print(f"[key] trick -> {tr}", flush=True)
            if req["state"]:
                want, req["state"] = req["state"], None
                try:
                    fsm.request(want)
                except (ValueError, OSError) as exc:
                    if not want.startswith("AM/"):
                        raise
                    print(f"[AnyMotion] rejected: {exc}", flush=True)
                    continue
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
            # 0.1 s key scan: no new key inside the window -> release.
            # combined multi-axis commands stay a little longer (0.6 s) so a
            # held key + a second key can merge into vx+vy+wz before release.
            n_act = sum(1 for k in ("vx", "vy", "wz") if abs(v[k]) > 1e-9)
            if time.time() - last_move[0] > (0.6 if n_act >= 2 else 0.1):
                v.update(vx=0.0, vy=0.0, wz=0.0)
            # Do not give the pad the keyboard's 0.1/0.6 s release timer.
            c = np.array([v["vx"], v["vy"], v["wz"]])
            if gp is not None and time.time() > pad_suppress[0]:
                pc = gp.command(motion_busy=fsm.am_arm or fsm.name == "ANYMOTION")
                if pc is not None:
                    px, py, pz = pc
                    # high-speed forward: ignore small stick lateral/yaw jitter so
                    # straight stair approaches stay centred (--no-input-filter)
                    if getattr(args, "input_filter", True) and abs(px) >= 0.60:
                        if abs(py) < 0.20:
                            py = 0.0
                        if abs(pz) < 0.12:
                            pz = 0.0
                    c[:] = px, py, pz
            if fsm.am_arm or fsm.name == "ANYMOTION":
                # Keep temporary servo settings private to the physics thread.
                with win.lock():
                    _out = fsm.step(c)
            else:
                _out = fsm.step(c)
            if getattr(fsm.sim, "self_stepped", False):
                fsm.sim.self_stepped = False
            else:
                fsm.sim.apply(_out)
                fsm.sim.step()
            fsm.sim.update_colors()
            if log is not None and log.on:
                log.write(sim.data.time, fsm, c)
            # camera: all modes keep lookat on the robot; follow/chase also set az/elev/dist
            try:
                p = fsm.sim.base_pos()
                if cam_state["mode"] == "follow":
                    win.cam.azimuth = 315.0; win.cam.elevation = -18.0; win.cam.distance = 3.2
                    win.cam.lookat[0] = float(p[0]); win.cam.lookat[1] = float(p[1]); win.cam.lookat[2] = float(p[2])
                elif cam_state["mode"] == "chase":
                    _w, _x, _y, _z = [float(v) for v in fsm.sim.data.qpos[3:7]]
                    _yaw_d = math.degrees(math.atan2(2.0 * (_w * _z + _x * _y), 1.0 - 2.0 * (_y * _y + _z * _z)))
                    if cam_state["yaw_s"] is None:
                        cam_state["yaw_s"] = _yaw_d
                    else:
                        _d = (_yaw_d - cam_state["yaw_s"] + 180.0) % 360.0 - 180.0
                        cam_state["yaw_s"] += _d * min(1.0, max(1e-3, dt_cam) / 0.25)
                    win.cam.azimuth = float(cam_state["yaw_s"]); win.cam.elevation = -27.0; win.cam.distance = 3.2
                    win.cam.lookat[0] = float(p[0]); win.cam.lookat[1] = float(p[1]); win.cam.lookat[2] = float(p[2]) + 0.15
                else:
                    win.cam.lookat[0] = float(p[0]); win.cam.lookat[1] = float(p[1]); win.cam.lookat[2] = float(p[2]) + 0.15
            except Exception:
                pass
            if gp is not None:
                picker.draw(win, sim.base_pos(), gp.r2, fsm)
            win.sync()
            dt = time.time() - t0
            if dt < CTRL_DT:
                time.sleep(CTRL_DT - dt)
    finally:
        stop_evt.set()
        if gp is not None:
            gp.stop()
        if log is not None:
            log.close()
        try:
            win.close()
        except Exception:
            pass
        for thread in viewer_threads:
            thread.join(timeout=5)


if __name__ == "__main__":
    main()
