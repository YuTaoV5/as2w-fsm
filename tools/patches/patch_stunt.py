"""Add a generic stunt-mimic skill (57 obs / 16 act, 50 Hz) from the
as2w-stunt-mimic-sim-pkg-20261210 delivery package.

Interface (CONTRACT.md):
  obs57 = angvel_b*0.25 | gravity | [x, sin, cos] | (12 leg q - nominal, 4 wheels 0)
          | dq*0.05 (16) | last_action(16)
  act   = raw*scale + ref_targets[frame]; legs scale [.125,.25,.25]x4 clamp +-0.19,
          wheels *5 clamp +-6, legs clamp to limits +-0.008, wheels +-65
  gains : legs 55/2 (position), wheels kp0/kd2 (velocity)
  reset : init_qpos [xyz, quat wxyz, q16 interleaved] / init_qvel [lin, ang_body, dq16]
refs are stored interleaved (FL,FR,RL,RR x hip,thigh,calf,foot); env order used by the
policy/doc is 12 legs (interleaved leg indices) then 4 wheels == our CANON order.
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_cls = '''class StuntMimic(Skill):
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
        d = np.load(root / "stunt" / f"{name}.npz")
        self.ref = np.asarray(d["targets"], float)          # (T,16) interleaved
        self.init_qpos = np.asarray(d["init_qpos"], float)
        self.init_qvel = np.asarray(d["init_qvel"], float)
        self.pol = self.cfg["policy"]
        self.frame = 0
        self.last_action = np.zeros(16, np.float32)
        self._reset_robot()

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
        d.qvel[sim.dadr] = dq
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
        self.frame += 1
        return np.asarray(tgt, float)

    def auto_next(self):
        return "FACTORY_STAND" if self.frame >= len(self.ref) else None

    def status(self):
        return f"stunt {self.cfg.get('stunt_ref','?')} frame={self.frame}/{len(self.ref)}"


'''

anchor = "class Spin(Skill):"
s = s[:s.index(anchor)] + new_cls + s[s.index(anchor):]

# stash the stashed ref name on the config at build time
s = s.replace('        "SIDEFLIP": SideFlip(sim, cfg),',
              '        "SIDEFLIP": SideFlip(sim, cfg),\n'
              '        "STUNT": StuntMimic(sim, dict(cfg, policy=pol("stunt"), '
              'stunt_ref="Q2Q_jump")),')
s = s.replace('                  "t": "SPIN", "f": "SIDEFLIP"}',
              '                  "t": "SPIN", "f": "SIDEFLIP", "j": "STUNT"}')
s = s.replace('t=spin f=sideflip 0=passive', 't=spin f=sideflip j=stunt 0=passive')
p.write_text(s, encoding="utf-8")
print("StuntMimic added")
