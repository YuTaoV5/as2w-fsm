"""Give SPIN a 500 Hz control path (2 ms ticks, 2 x 1 ms physics substeps).

t15 runs the official tapes with sim.step(kp=200, kd=4) at 500 Hz on a 1 ms
timestep model.  Our FSM runs at 50 Hz; for SPIN we now run 10 inner ticks per
FSM tick so the controller matches the reference.
"""
import pathlib
import re

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

# 1) Sim.step(n) + set_timestep
s = s.replace("""    def step(self):
        if self.torque:
            for _ in range(self.decim):""",
"""    def set_timestep(self, ts):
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
            for _ in range(self.decim):""")

# 2) main loops: skip the outer apply/step when the skill already stepped
s = s.replace("""                fsm.sim.apply(fsm.step(cmd))""",
"""                _out = fsm.step(cmd)
                if getattr(fsm.sim, "self_stepped", False):
                    fsm.sim.self_stepped = False
                else:
                    fsm.sim.apply(_out)""")
s = s.replace("""            fsm.sim.apply(fsm.step(c))""",
"""            _out = fsm.step(c)
            if getattr(fsm.sim, "self_stepped", False):
                fsm.sim.self_stepped = False
            else:
                fsm.sim.apply(_out)""")

# 3) Spin: rename the per-tick body and add the fast wrapper
start = s.index("class Spin(Skill):")
end = s.index("class Backflip(Skill):")
cls = s[start:end]
cls = cls.replace("    def step(self, cmd):\n        self.t += CTRL_DT\n",
                  "    def _tick(self, cmd, dt):\n        self.t += dt\n", 1)
cls = cls.replace("""    def auto_next(self):""",
"""    FAST_DT = 0.002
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

    def auto_next(self):""")
s = s[:start] + cls + s[end:]
p.write_text(s, encoding="utf-8")
print("spin fast path installed")
