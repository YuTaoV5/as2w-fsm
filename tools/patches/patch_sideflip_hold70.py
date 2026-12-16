"""Replace SideFlip with the AS2W-SF500-hold70 reference skill (runtime/sideflip_skill.py).

Phases:
  POLICY  frames 0..69, gains 55/2, target = ref + clamp(actor*scale)
  WAIT    hold waits for touchdown: frame>=70, upright>=0.90, base_z<=0.50
  CATCH   0.20 s keep the measured crouch, 55/2
  RISE    0.60 s blend crouch -> official stance, 55/2 -> 120/6 -> 200/4
  HOLD    1.00 s official stance, 200/6
  DONE    stance gate (upright>0.93, base_z>0.30, |omega|<1.0) -> hand off
  FAULT   tilt/drop or 6 s hold timeout -> zero gains (damping only)
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_cls = '''class SideFlip(Skill):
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
    H_CATCH_S, H_RISE_S, H_HOLD_S = 0.20, 0.60, 1.00
    H_KP_CATCH, H_KD_CATCH = 55.0, 2.0
    H_KP_MID, H_KP_STAND, H_KD_STAND = 120.0, 200.0, 6.0
    H_WHEEL_KD = 2.0
    H_MAX_RATE = 8.0
    H_ABORT_UP, H_ABORT_Z = 0.85, 0.20
    HOLD_MAX_S = 6.0

    def enter(self):
        super().enter()
        root = Path(str(self.cfg.get("root", ".")))
        raw = np.asarray(np.load(root / "sideflip-reference.npz")["targets"], float)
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
        ph, q12, kp, kd, wkd = self._hold_update(up, bz, q16[:12])
        if self.h_fault:
            self.fault = True
            out[:12] = q12
            self._gains(0.0, 0.0)
            return out
        if ph in ("CATCH", "RISE", "HOLD", "DONE"):
            if ph == "DONE":
                omega = float(np.linalg.norm(gyro))
                if up > 0.93 and bz > 0.30 and omega < 1.0:
                    self.done = True
                else:
                    self.hold_done_t += CTRL_DT
                    if self.hold_done_t > self.HOLD_MAX_S:
                        self.fault = True
                        self.h_reason = "hold_timeout"
                        self._gains(0.0, 0.0)
                        out[:12] = q12
                        return out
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


'''

start = s.index("class SideFlip(Skill):")
end = s.index("class Spin(Skill):")
s = s[:start] + new_cls + s[end:]

# the flip needs its own per-tick gains: no blend on entry
s = s.replace('''            blend = (0.0 if name == "BACKFLIP"''',
              '''            blend = (0.0 if name in ("BACKFLIP", "SIDEFLIP")''')
p.write_text(s, encoding="utf-8")
print("SideFlip replaced with hold70 reference")
