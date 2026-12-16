"""Implement the dr199 backflip controller exactly as its deploy.yaml specifies.

obs57  = ang_vel*0.25 | gravity | phase_triple | 12 legs - default + 4 zeros | dq*0.05 | last_action
action = policy(obs)
target = ref_tape[frame] + clip(action * scale)   (hip .125, leg .25, wheel 5)
clip   : residual leg +-0.19 rad, wheel +-6 rad/s, wheels +-65, legs to limits -0.008
tape   : 120 frames @50 Hz; at frame 60 (1.2 s) stop and blend to the official
         stance with 200/4 (landing hold, sim-verified up to +6 kg)
"""
import pathlib
import re

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_cls = '''class Backflip(Skill):
    """dr199 backflip: phase-clock obs + reference-tape residual + 200/4 landing hold."""

    name = "BACKFLIP"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [2.0] * 4)
    HOLD_FRAME = 60          # 1.2 s: stop the tape here and blend to the stance
    SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
    RES_CLIP_LEG = 0.19
    RES_CLIP_WHEEL = 6.0
    WHEEL_CLIP = 65.0
    # per-leg joint limits (FL/FR/RL/RR x hip/thigh/calf)
    LO = np.array([-0.785, -2.0, -2.7677] * 4)
    HI = np.array([0.785, 3.492, -0.8133] * 4)

    def enter(self):
        super().enter()
        self.ref = np.asarray(np.load(self.cfg["backflip_ref"])["targets"], float)
        self.frame = 0
        self.phase = "flip"
        self.pt = 0.0
        self.done = False
        self.last = np.zeros(16, np.float32)
        self.hold_from = STAND[:12].copy()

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
                # landing hold uses the official stance gains 200/4
                self.sim.set_gains(np.array([200.0] * 12 + [0.0] * 4),
                                   np.array([4.0] * 12 + [4.0] * 4))
            return np.asarray(tgt, float)

        # landing hold: blend to the official stance and keep it
        self.pt += CTRL_DT
        a = min(1.0, self.pt / 0.3)
        a = a * a * (3.0 - 2.0 * a)
        tgt = STAND.copy()
        tgt[:12] = self.hold_from + a * (STAND[:12] - self.hold_from)
        if self.pt > 1.2:
            self.done = True
        return tgt

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return f"backflip {self.phase} frame={self.frame}"

'''

start = s.index("class Backflip(Skill):")
end = s.index("class FSM:")
s = s[:start] + new_cls + s[end:]

# the tape is dropped at frame 60 for the landing hold: no demo teleport needed
s = s.replace('''        # backflip is a demo: it cannot land in this model, so put the robot back
        # on the official stand pose instead of leaving it stuck on its back
        if self.name == "BACKFLIP" and name == "FACTORY_STAND" \\
                and float(self.sim.upright()) < 0.5:
            self.sim.teleport(STAND, 0.45)
            print("[demo] backflip finished inverted -> reset to official stand",
                  flush=True)
''', "")

p.write_text(s, encoding="utf-8")
print("Backflip rewritten per dr199 contract")
