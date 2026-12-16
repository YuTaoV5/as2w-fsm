"""Upgrade Spin to the v0.1 transition contract (stand -> spin entry).

From t15_stand_spin_stand.py (v0.1):
  A  = 0.5 s stand hold
  B  = 1.0 s entry blend (official 500.0 -> 501.6 replayed; we blend STAND -> spin)
  C0 = 0.3 s smoothstep blend to the spin pose, with a transition-only front calf
       extension:  +c0_fc * s  and tail  +c0_tail * max(0,(s-0.8)/0.2)
       (c0_fc = 0.14, c0_tail = 0.12 per deploy.yaml -> rear knee clears the floor)
  C  = steady spin (pitch PD + yaw feed-forward as in v0)
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_step = '''    A_HOLD, B_ENTRY, C0_BLEND = 0.5, 1.0, 0.3
    C0_FC, C0_TAIL = 0.14, 0.12

    def enter(self):
        super().enter()
        self.wz_cmd = 0.0
        self.done_t = 0.0
        self.entry_extra = 0.0

    def _spin_pose(self, calf_off=0.0):
        q = self.POSE.copy()
        q[self.FRONT_CALF[0]] += calf_off
        q[self.FRONT_CALF[1]] += calf_off
        q[self.REAR_THIGH[0]] += self.REAR_THIGH_OFFSET
        q[self.REAR_THIGH[1]] += self.REAR_THIGH_OFFSET
        q[self.REAR_CALF[0]] += self.REAR_CALF_OFFSET
        q[self.REAR_CALF[1]] += self.REAR_CALF_OFFSET
        return q

    def step(self, cmd):
        self.t += CTRL_DT
        g = self.sim.gravity_b()
        pitch = self._pitch()
        pitch_rate = float(self.sim.angvel_b()[1])
        roll = float(np.arctan2(g[1], -g[2]))

        calf_off = (self.CALF_OFFSET
                    + self.KP_PITCH * (self.PITCH_TARGET - pitch)
                    - self.KD_PITCH * pitch_rate)
        calf_off = float(np.clip(calf_off, -self.CALF_CLIP, self.CALF_CLIP))
        q_spin = self._spin_pose(calf_off)

        t = self.t
        out = np.zeros(16)
        if t < self.A_HOLD:
            # A: hold the official stand
            out[:12] = STAND[:12]
            return out
        if t < self.A_HOLD + self.B_ENTRY:
            # B: entry blend into the spin pose
            u = (t - self.A_HOLD) / self.B_ENTRY
            out[:12] = STAND[:12] + u * (q_spin[:12] - STAND[:12])
            return out
        if t < self.A_HOLD + self.B_ENTRY + self.C0_BLEND:
            # C0: settle into the spin pose with the front-calf extension that
            # keeps the rear knee off the floor during the transition
            u = (t - self.A_HOLD - self.B_ENTRY) / self.C0_BLEND
            u = u * u * (3.0 - 2.0 * u)
            extra = self.C0_FC * u + self.C0_TAIL * max(0.0, (u - 0.8) / 0.2)
            self.entry_extra = extra
            out[:12] = q_spin[:12]
            out[self.FRONT_CALF[0]] += extra
            out[self.FRONT_CALF[1]] += extra
            return out

        # C: steady spin; ramp the transition extra out over 0.2 s
        self.entry_extra = max(0.0, self.entry_extra - CTRL_DT * (0.26 / 0.2))
        out[:12] = q_spin[:12]
        out[self.FRONT_CALF[0]] += self.entry_extra
        out[self.FRONT_CALF[1]] += self.entry_extra

        wz = float(self.sim.angvel_b()[2])
        wz_req = float(np.clip(cmd[2] * (self.WZ_LIMIT / 0.8), -self.WZ_LIMIT, self.WZ_LIMIT))
        self.wz_cmd += float(np.clip(wz_req - self.wz_cmd,
                                     -self.SLEW * CTRL_DT, self.SLEW * CTRL_DT))
        d_half = self.FF_YAW * self.wz_cmd + self.KP_YAW * (self.wz_cmd - wz)
        d_half = float(np.clip(d_half, -self.D_HALF_CLIP, self.D_HALF_CLIP))
        wheels = np.clip(np.array([-d_half, d_half, -d_half, d_half]),
                         -self.DQ_MAX, self.DQ_MAX)
        out[12:] = wheels

        if float(np.abs(cmd).max()) < 0.01:
            self.done_t += CTRL_DT
        else:
            self.done_t = 0.0
        return out

    def auto_next(self):
        return "FACTORY_STAND" if self.done_t > 0.5 else None

    def status(self):
        return f"spin wz_cmd={self.wz_cmd:.1f}"
'''

start = s.index("    def enter(self):\n        super().enter()\n        self.wz_cmd = 0.0")
end = s.index("class Backflip(Skill):")
# replace from Spin.enter through the end of Spin.autonext/status (just before Backflip)
s = s[:start] + new_step + "\n\n" + s[end:]
# the old enter/step/auto_next/status are all inside the replaced span
p.write_text(s, encoding="utf-8")
print("Spin upgraded to v0.1 transition")
