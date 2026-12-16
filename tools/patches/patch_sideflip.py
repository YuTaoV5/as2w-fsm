"""Add the SF500 side-flip skill (AS2W-SF500-warmdr-20261209_DEV_ONLY).

57 obs  = ang_vel*0.25 | gravity | phase_triple(x=phase/119, sin, cos)
          | 12 legs - default + 4 zeros | dq*0.05 | last_action
16 act  = numpy ELU MLP 57->512->256->128->16 (actor_weights.npz)
target  = ref[phase] + clamp(a*scale, +-0.15 legs / +-4.5 wheels), scale hip .125 /
          thigh/calf .25 / wheel 5, legs clipped to limits -+0.008, wheels +-65
gains   : legs 55/2, wheels kp0/kd2.0
ref     : 120 frames @50 Hz (2.4 s), action order (12 legs then 4 wheels)
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

actor_src = '''class _FlipActor:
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
    """side flip policy (SF500): phase clock + reference tape + residual policy."""

    name = "SIDEFLIP"
    kp = np.array([55.0] * 12 + [0.0] * 4)
    kd = np.array([2.0] * 12 + [2.0] * 4)
    order = None
    SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
    RES_LEG, RES_WHEEL, WHEEL_CLIP = 0.15, 4.5, 65.0
    LO = np.array([-0.785, -2.0, -2.7677] * 4)
    HI = np.array([0.785, 3.492, -0.8133] * 4)

    def enter(self):
        super().enter()
        self.ref = np.asarray(np.load(self.cfg["sideflip_ref"])["targets"], float)
        self.actor = _FlipActor(self.cfg["sideflip_actor"])
        self.frame = 0
        self.last = np.zeros(16, np.float32)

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
        a = np.clip(self.actor(self._obs()), -100.0, 100.0)
        self.last = a.astype(np.float32)
        ref = self.ref[min(self.frame, len(self.ref) - 1)].copy()
        res = a * self.SCALE
        res[:12] = np.clip(res[:12], -self.RES_LEG, self.RES_LEG)
        res[12:] = np.clip(res[12:], -self.RES_WHEEL, self.RES_WHEEL)
        tgt = ref + res
        tgt[:12] = np.clip(tgt[:12], self.LO + 0.008, self.HI - 0.008)
        tgt[12:] = np.clip(tgt[12:], -self.WHEEL_CLIP, self.WHEEL_CLIP)
        self.frame += 1
        return np.asarray(tgt, float)

    def auto_next(self):
        return "FACTORY_STAND" if self.frame >= len(self.ref) else None

    def status(self):
        return f"sideflip frame={self.frame}"


'''

anchor = "class Spin(Skill):"
s = s[:s.index(anchor)] + actor_src + s[s.index(anchor):]

s = s.replace('"SPIN": Spin(sim, cfg),',
              '"SPIN": Spin(sim, cfg),\n'
              '        "SIDEFLIP": mk(SideFlip, "sideflip"),')
s = s.replace('                  "t": "SPIN"}', '                  "t": "SPIN", "f": "SIDEFLIP"}')
s = s.replace('t=spin 0=passive', 't=spin f=sideflip 0=passive')
p.write_text(s, encoding="utf-8")
print("SideFlip skill added")
