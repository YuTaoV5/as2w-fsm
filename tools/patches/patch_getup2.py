"""Port the GETUP v1.6 GetupController (runtime/action.py) verbatim.

State machine (50 Hz):
  righting : policy (random_getup, 42 obs) residual on the MEASURED pose
             target = q + 0.35*0.42*entry*action
             -> tidy  when up>=0.85 and h<=0.35 for 0.2 s
             -> kick  when up<-0.10 for 1.5 s, t>=2 s, kick_count<4 (rescue)
  kick     : one-sided push 0.45 s / reset 0.28 s, left/right alternating
  tidy     : 1.3 s gather (thigh->1.53, calf->-2.40, hip stays at entry)
  rise     : 1.5 s to official stand (hip -+0.15 / thigh 0.60 / calf -1.20)
  hold     : keep the official stand target
gains: legs 200/4 all phases, wheels 0/2. Targets clipped to (lo+0.06, hi-0.06).
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_cls = '''class GetUp(Skill):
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
    ADAPT_UP = 0.85
    ADAPT_SWITCH_H = 0.35
    ADAPT_HOLD = 0.20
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
        raw = np.clip(self.cfg["policy"](self._obs42()[None, :]), -2.0, 2.0)[0]
        action = np.clip(raw[:12], -2.0, 2.0)
        self.prev_out = action.astype(np.float32)
        entry = float(np.clip((self.t - 0.22) / 0.50, 0.0, 1.0))

        if self.phase == "righting":
            target = q + self.ACTION_SCALE * self.ENTRY_SCALE * entry * action
            if up >= self.ADAPT_UP and h <= self.ADAPT_SWITCH_H:
                self.stable += CTRL_DT
            else:
                self.stable = 0.0
            if self.stable >= self.ADAPT_HOLD:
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


'''

start = s.index("class GetUp(Skill):")
end = s.index("class FlatWalk(Skill):")
s = s[:start] + new_cls + s[end:]
p.write_text(s, encoding="utf-8")
print("GetUp ported from runtime/action.py")
