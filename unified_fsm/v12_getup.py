"""AS2-W V12 getup integration driver for the unified FSM (SIM_ONLY).

Ported from AS2W_RL_v12_SIM/evaluate12.py (V12 main, `ck='local'`, no push):
  * selected.pt residual policy (82 -> 12) + righting.py Controller (phases 0..7)
  * compliance.npz (V12 load-yield onset .69 / 12% / knee 5 Nm), policy_v10.npz (Landing + flags)
  * control12_shared.so uses the host MjModel and MjData directly. The V12 800 Hz
    torque loop subdivides each host step; there is no second scene or terrain.

Policy runs at 25 Hz (40 ms; 32 x 1.25 ms physics steps).  FSM GETUP ticks are 20 ms, so the driver
advances every other tick.  Success follows the V12 protocol: 50 consecutive 40 ms blocks with
s[0]==0, s[7]>0 (hold checks), s[6]<1 (wheel speed) and phase==7 (HOLD) -> 2.0 s stable.
Hard protections (C++ s[0] 1..6) / exhausted (7) / 20 s timeout -> caller PASSIVE.
"""
from __future__ import annotations

import ctypes
import os
import subprocess
import sys

import numpy as np
import mujoco

_HERE = os.path.dirname(os.path.abspath(__file__))
_RC = os.path.join(_HERE, "rc2_v12")
if _RC not in sys.path:
    sys.path.insert(0, _RC)

PHASES = ["FOLD", "SIDE", "RIGHT1", "RIGHT2", "RIGHT3", "RISE", "SETTLE", "HOLD"]
STATUS_NAMES = {0: "", 1: "joint_limit", 2: "leg_speed", 3: "wheel_speed", 4: "leg_torque",
                5: "wheel_torque", 6: "invalid", 7: "exhausted"}
H_DEFAULT = 500          # 500 x 40 ms = 20 s (V12 main regression horizon)
LAG_DEFAULT = 8          # 8 x 1.25 ms = 10 ms command lag (V12 C / fixed-lag validated setting)

_TORCH = None
_NET_CACHE = {}


def _ensure_lib():
    so = os.path.join(_RC, "control12_shared.so")
    cpp = os.path.join(_RC, "control12_fsm.cpp")
    if (not os.path.isfile(so)) or os.path.getmtime(cpp) > os.path.getmtime(so):
        if not os.path.isfile(cpp):
            raise RuntimeError("control12_shared.so missing and control12_fsm.cpp not found in " + _RC)
        env = dict(os.environ)
        env["py"] = sys.executable
        subprocess.check_call(["bash", "build_v12_fsm.sh"], cwd=_RC, env=env)
    return ctypes.CDLL(so)


def _load_torch_and_net():
    global _TORCH
    if _TORCH is None:
        import torch as T
        T.set_num_threads(1)
        T.set_grad_enabled(False)
        _TORCH = T
    T = _TORCH
    if "net" not in _NET_CACHE:
        from righting import network
        pi = network(12)
        sd = T.load(os.path.join(_RC, "selected.pt"), weights_only=True, map_location="cpu")["pi"]
        pi.load_state_dict(sd)
        pi.eval()
        _NET_CACHE["net"] = pi
    return T, _NET_CACHE["net"]


class V12Getup:
    def __init__(self, H=H_DEFAULT, lag=LAG_DEFAULT):
        self.H = int(H)
        self.lag = int(lag)
        self._lib = _ensure_lib()
        void = ctypes.c_void_p
        self._lib.bind_v12.argtypes = [ctypes.c_int, void, void]
        self._lib.bind_v12.restype = void
        self._lib.advance_v12.argtypes = [void, void, void] + [ctypes.POINTER(ctypes.c_double)] * 5
        self._lib.advance_v12.restype = None
        self._lib.release_v12.argtypes = [void]
        self._lib.release_v12.restype = None
        self.memory = None
        self.sim = None
        self.snap = {}

    # ---------------------------------------------------------------- lifecycle
    def reset(self, sim, lag=None):
        """Bind controller history to the live host. Never create a second simulation."""
        if lag is not None:
            self.lag = int(lag)
        T, pi = _load_torch_and_net()
        from righting import Controller
        from contact11 import Adapt
        from landing import Landing
        self.close()
        self.sim = sim
        m = sim.model
        self._q = sim.data.qpos.copy()
        self._v = sim.data.qvel.copy()
        if not 0 <= self.lag < 16 or m.opt.timestep != .005:
            raise ValueError("V12 requires the 5 ms host and a valid command lag")
        names = [f"{leg}_{part}" for leg in ("FL", "FR", "RL", "RR")
                 for part in ("hip", "thigh", "calf")]
        names.extend(f"{leg}_foot" for leg in ("FL", "FR", "RL", "RR"))
        if not np.array_equal(m.actuator_trnid[:, 0], [sim.jid[n] for n in names]):
            raise ValueError("Invalid V12 actuator order")
        o = m.actuator_trnid[:, 0]
        self.J = T.as_tensor(m.jnt_qposadr[o[:12]], dtype=T.long)
        self.V = T.as_tensor(m.jnt_dofadr[o[:12]], dtype=T.long)
        self.W = T.as_tensor(m.jnt_dofadr[o[12:]], dtype=T.long)
        # jnt_range is [lo, hi] per joint -> 1-D lo/hi vectors (broadcast against (1,12) goals)
        self.lo = T.tensor(m.jnt_range[o[:12]][:, 0], dtype=T.float32)
        self.hi = T.tensor(m.jnt_range[o[:12]][:, 1], dtype=T.float32)
        self.cap = T.tensor([30.0, 30.0, 40.0] * 4, dtype=T.float32)
        q0 = T.as_tensor(self._q, dtype=T.float32).reshape(1, 23)
        v0 = T.as_tensor(self._v, dtype=T.float32).reshape(1, 22)
        self.ref_np = self._q[m.jnt_qposadr[o[:12]]].copy()
        self.r = T.as_tensor(self.ref_np, dtype=T.float32).reshape(1, 12)
        self.c = Controller(q0, v0, self.J, self.V, self.W, self.lo, self.hi, self.cap)
        cfg = dict(np.load(os.path.join(_RC, "policy_v10.npz")))
        pol = np.load(os.path.join(_RC, "compliance.npz"))
        self.config = cfg
        self.curve = int(pol["curve"]) if "curve" in pol else 2
        self.pi = pi
        self.patch = Landing(cfg["coef"], self.r)
        self.trained = Adapt(pol["coef"], self.r, self.c)
        u = np.zeros((1, 25), dtype=np.float64)
        u[0, 2] = self.lag
        u[0, 6] = 0.77
        u[0, 7] = 0.35
        u[0, 10] = float(cfg["lock"])
        u[0, 11] = float(cfg["pred"])
        u[0, 13] = float(cfg["fric"])
        u[0, 14] = self.H * 32
        u[0, 19:22] = [float(pol["onset"]), float(pol["full"]), float(pol["strength"])]
        u[0, 22:25] = [0.12, 0.69, 5.0]     # V12 compliance: yield 12%, load .69, knee 5 Nm
        self.u = u
        self.s = np.zeros((1, 12), dtype=np.float64)
        self.s[0, 10] = 1.0
        self.s[0, 11] = -1.0
        self.diag = np.zeros((1, 24), dtype=np.float64)
        self.k = 0
        self._tick = 0
        self.stable = 0
        self.first = 0.0
        self.phase = int(self.c.phase[0].item())
        self.retry = 0
        self.elapsed = 0.0
        self.status = 0
        self.success = False
        self.fault = ""
        self.metrics = dict(peak=0.0, speed=0.0, wheel_speed=0.0, over=0.0, clip=0, steps=0,
                            fault="", unload=False, retry=0, phase=PHASES[self.phase],
                            elapsed=0.0, hold=0.0, stable=0, remaining=0.0,
                            wheel_peak=0.0, hold_disp=0.0, xy_speed=0.0, body_rate=0.0)
        self.memory = self._lib.bind_v12(mujoco.mj_version(), m._address, sim.data._address)
        if not self.memory:
            raise RuntimeError("Unable to bind the active V12 controller (MuJoCo ABI/model)")
        self._snap()
        return self.snap

    def close(self):
        if self.memory:
            self._lib.release_v12(self.memory)
            self.memory = None
        self.sim = None

    # ---------------------------------------------------------------- V12 policy / local loop
    def _advance_once(self):
        T = _TORCH
        c = self.c
        q = self._q
        v = self._v
        c.q = T.as_tensor(q, dtype=T.float32).reshape(1, 23)
        c.v = T.as_tensor(v, dtype=T.float32).reshape(1, 22)
        # IMPORTANT: control12.cpp mutates the ref array in place (r[j]+=delta/32 each substep).
        # Recreate the tensor from the mutated numpy ref each advance (evaluate12.py does the same).
        r = T.as_tensor(self.ref_np, dtype=T.float32).reshape(1, 12)
        obs = c.observe(r)
        a = self.pi(obs)
        # V12 main: PPO output is gated to zero in fixed righting phases 1..4; strength=1 elsewhere,
        # rollstrength=0 (evaluate12.py defaults).  No extra gating in phases 0,5,6,7.
        gate = T.where((c.phase >= 1) & (c.phase <= 4), 0.0, 1.0).reshape(1, 1).to(a.dtype)
        a = a * gate
        if self.patch is not None:
            self.patch.adjust(c)
        if self.trained is not None:
            self.trained.gain(self.u)
            self.trained.correction()
        # V12: phase-dependent fore-hip prepositioning (phase 3 righting, phase 4 righting).
        signs = T.tensor([1.0, -1.0, 0.0, 0.0])
        rise = (((c.up + 0.35) / 0.8).clamp(0.0, 1.0) * ((c.phase == 3) | (c.phase == 4))).reshape(1, 1)
        c.nom[:, ::3] += rise * (-0.19) * signs
        self.u[0, 9] = float(c.phase[0].item())
        delta, p, d = c.command(r, a, self.k)
        if self.trained is not None:
            delta = self.trained.rate(delta)
            self.u[0, 18] = self.curve
        c.transition(r)
        if self.k and bool(self.config["blend"]):
            rise_gain = (self.u[0, 3] < 155.0) & (float(p[0, 0]) > self.u[0, 3])
            self.u[0, 3] = min(self.u[0, 3] + 22.0, float(p[0, 0])) if rise_gain else float(p[0, 0])
            self.u[0, 4] = min(self.u[0, 4] + 0.6, float(d[0, 0]))
        else:
            self.u[0, 3] = float(p[0, 0])
            self.u[0, 4] = float(d[0, 0])
        self.u[0, 5] = 0.0                 # no external push in FSM
        self.u[0, 8] = float(c.exhausted[0].item())
        phase = int(c.phase[0].item())
        self.last_obs = obs.detach().cpu().numpy().copy()
        self.last_a = a.detach().cpu().numpy().copy()
        self.last_delta = delta.detach().cpu().numpy().copy()
        self.last_pdq = (p.detach().cpu().numpy().copy(), d.detach().cpu().numpy().copy())
        self.last_u = self.u.copy()
        m, data = self.sim.model, self.sim.data
        dt = m.opt.timestep
        gains, biases = m.actuator_gainprm.copy(), m.actuator_biasprm.copy()
        forces = data.qfrc_applied.copy()
        step_delta = np.ascontiguousarray(delta.double().numpy())
        ptr = ctypes.POINTER(ctypes.c_double)
        try:
            # The local 800 Hz torque contract requires four microsteps per
            # 5 ms world step. Keep the exact controller cadence and guards.
            m.opt.timestep = dt / 4
            m.actuator_gainprm[:] = 0
            m.actuator_biasprm[:] = 0
            self._lib.advance_v12(self.memory, m._address, data._address,
                                  *(arr.ctypes.data_as(ptr) for arr in
                                    (self.ref_np, step_delta, self.u, self.s, self.diag)))
        finally:
            m.opt.timestep = dt
            m.actuator_gainprm[:] = gains
            m.actuator_biasprm[:] = biases
            data.qfrc_applied[:] = forces
        self._q[:] = data.qpos
        self._v[:] = data.qvel
        self.k += 1
        s = self.s[0]
        self.phase = phase
        self.retry = int(c.retry[0].item())
        self.elapsed = float(s[8])
        self.status = int(s[0])
        # evaluate12.py: stable=(stable+1)*((s[:,0]==0)&(s[:,7]>0)&(s[:,6]<1)&(phase==7))
        self.stable = (self.stable + 1) * int((s[0] == 0) and (s[7] > 0) and (s[6] < 1) and (phase == 7))
        if self.stable == 50 and self.first == 0.0:
            self.first = self.k * 0.04
        self.success = bool(self.stable >= 50)
        self.fault = STATUS_NAMES.get(self.status, "status_%d" % self.status)
        if (not self.success) and self.status == 0 and self.elapsed >= self.H * 0.04:
            self.fault = "timeout"
        elif (not self.success) and self.status == 7:
            self.fault = "exhausted"
        self.metrics = dict(
            peak=round(float(s[2]), 3), speed=round(float(s[1]), 3), wheel_speed=round(float(s[4]), 3),
            over=round(float(s[3]), 4), clip=0, steps=int(round(float(s[8]) * 800)),
            fault=self.fault if (not self.success) else "", unload=False, retry=self.retry,
            phase=PHASES[self.phase], elapsed=round(self.elapsed, 2), hold=round(float(s[7]), 2),
            stable=self.stable, remaining=round(max(0.0, self.H * 0.04 - self.elapsed), 2),
            wheel_peak=round(float(s[5]), 3), hold_disp=round(float(self.diag[0, 3]), 3),
            xy_speed=round(float(self.diag[0, 0]), 3), body_rate=round(float(self.diag[0, 4]), 3),
            first_stable=self.first)
        self._snap()

    def _snap(self):
        self.snap = dict(qpos=self._q.copy(), qvel=self._v.copy(), phase=self.phase,
                         phase_name=PHASES[self.phase], retry=self.retry, stable=self.stable,
                         status=self.status, fault=self.fault, success=self.success,
                         elapsed=self.elapsed, metrics=dict(self.metrics))
        return self.snap

    def tick(self):
        """One FSM GETUP tick (20 ms FSM time).  Advances V12 by 40 ms (32 x 1.25 ms) on every other call."""
        self._tick += 1
        if self._tick % 2 == 1:
            self._advance_once()
        return self.snap

    def snapshot(self):
        return self.snap
