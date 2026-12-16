"""Rewrite GetUp per the GETUP v1.6 42-dim contract.

obs42 = ang_vel(3) | gravity(3) | q_leg - default(12) | dq_leg(12) | prev_output(12)
action: q_cmd = default_12 + 0.35 * output      (output clipped +-2)
default = [0,0,0,0, 0.8,0.8,0.8,0.8, -1.6,-1.6,-1.6,-1.6]   (by-type hip/thigh/calf)
NOT the official stand pose (that was the bug: the policy could not right itself).
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_cls = '''class GetUp(Skill):
    """righting policy (42/12), by-type order, GETUP v1.6 contract."""

    name = "GETUP"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [0.5] * 4)
    order = O_BY_TYPE
    SCALE = 0.35
    # contract default pose (by-type: 4 hip, 4 thigh, 4 calf)
    DEFAULT12 = np.array([0.0, 0.0, 0.0, 0.0,
                          0.8, 0.8, 0.8, 0.8,
                          -1.6, -1.6, -1.6, -1.6])

    def enter(self):
        super().enter()
        self.phase = "righting"
        self.pt = 0.0
        self.prev_out = np.zeros(12, np.float32)
        q = permute(self.sim.q16(), O_BY_TYPE)[:12]
        self.start_q = q.copy()

    def _obs42(self):
        w = self.sim.angvel_b()
        g = self.sim.gravity_b()
        q = permute(self.sim.q16(), O_BY_TYPE)
        dq = permute(self.sim.dq16(), O_BY_TYPE)
        return np.concatenate([w, g, q[:12] - self.DEFAULT12, dq[:12],
                               self.prev_out]).astype(np.float32)

    def step(self, cmd):
        q_pol = permute(self.sim.q16(), O_BY_TYPE)
        if self.phase == "righting":
            raw = np.clip(self.cfg["policy"](self._obs42()[None, :]), -2.0, 2.0)
            # entry ramp: blend the first 0.22 s from the measured pose
            entry = float(np.clip((self.t - 0.22) / 0.50, 0.0, 1.0))
            q12 = self.start_q + entry * (self.DEFAULT12 + self.SCALE * raw
                                          - self.start_q)
            self.prev_out = raw.astype(np.float32)
            self.t += CTRL_DT
            self.pt += CTRL_DT
            if float(self.sim.upright()) > 0.85 and self.pt > 0.3:
                self.phase = "rise"
                self.pt = 0.0
                self.start_q = q_pol[:12].copy()
            out = q_pol.copy()
            out[12:] = 0.0
            out[:12] = np.clip(q12, permute(JOINT_LO, O_BY_TYPE)[:12] + 0.06,
                               permute(JOINT_HI, O_BY_TYPE)[:12] - 0.06)
            return unpermute(out, O_BY_TYPE)

        # rise: pull the legs to the official stand pose with 200/4
        self.pt += CTRL_DT
        ph = min(1.0, self.pt / 1.0)
        ph = ph * ph * (3.0 - 2.0 * ph)
        stand12 = permute(STAND, O_BY_TYPE)[:12]
        q12 = self.start_q + ph * (stand12 - self.start_q)
        if ph >= 1.0 and self.pt > 1.4:
            self.phase = "done"
        out = q_pol.copy()
        out[12:] = 0.0
        out[:12] = q12
        return unpermute(out, O_BY_TYPE)

    def auto_next(self):
        return "FACTORY_STAND" if self.phase == "done" else None

    def status(self):
        return self.phase


'''

start = s.index("class GetUp(Skill):")
end = s.index("class FlatWalk(Skill):")
s = s[:start] + new_cls + s[end:]
p.write_text(s, encoding="utf-8")
print("GetUp rewritten per GETUP v1.6 contract")
