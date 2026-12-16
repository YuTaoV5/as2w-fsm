"""Replicate t15 stand->spin->stand exactly (where data allows).

- wheels: kd = 4 (t15 calls sim.step(kp=200, kd=4) for every joint)
- C and D keep a common wheel offset +3.0 rad/s (c_eff = common)
- E0: 0.3 s smoothstep from the spin pose to the official 504.8 s pose (c_eff = 0)
- E : 1.7 s from the official 504.8 pose to the official stance
"""
import pathlib
import re

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

s = s.replace("    kd = np.array([4.0] * 12 + [1.0] * 4)", "    kd = np.array([4.0] * 12 + [4.0] * 4)", 1)
s = s.replace("    D_S, E0_S, E_S = 0.4, 0.5, 1.0", "    D_S, E0_S, E_S = 0.4, 0.3, 1.7")
s = s.replace("    COMMON_TORQUE = 3.0      # common-mode wheel torque (t15 c_eff=common)",
              "    COMMON_SPEED = 3.0       # t15 c_eff: common wheel speed offset during C/D")

old = """        total_exit = self.D_S + self.E0_S + self.E_S
        keep = max(0.0, 1.0 - self.done_t / 1.8)
        if self.done_t <= self.D_S:
            self.phase = "D"
            self.kp = np.array([200.0] * 12 + [0.0] * 4)
            self.kd = np.array([6.0] * 12 + [1.0] * 4)
            out[:12] = q_spin[:12]
            out[12:] = wheels(self.wz_cmd * keep)
        elif self.done_t <= self.D_S + self.E0_S:
            self.phase = "E0"
            if self.exit_q0 is None:
                self.exit_q0 = self.sim.q16()[:12].copy()
            out[:12] = self.exit_q0
            out[12:] = wheels(self.wz_cmd * keep)
        elif self.done_t <= total_exit:
            self.phase = "E"
            if self.exit_q0 is None:
                self.exit_q0 = self.sim.q16()[:12].copy()
            u = float(np.clip((self.done_t - self.D_S - self.E0_S) / self.E_S, 0.0, 1.0))
            u = u * u * (3.0 - 2.0 * u)
            out[:12] = self.exit_q0 + u * (STAND[:12] - self.exit_q0)
            out[12:] = wheels(self.wz_cmd * keep)
        else:"""
new = """        total_exit = self.D_S + self.E0_S + self.E_S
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
            out[:12] = q_spin[:12] + u * (self.EXIT_POSE - q_spin[:12])
        elif self.done_t <= total_exit:
            # E: official 504.8 s pose -> official stance
            self.phase = "E"
            u = float(np.clip((self.done_t - self.D_S - self.E0_S) / self.E_S, 0.0, 1.0))
            u = u * u * (3.0 - 2.0 * u)
            out[:12] = self.EXIT_POSE + u * (STAND[:12] - self.EXIT_POSE)
        else:"""
assert old in s
s = s.replace(old, new, 1)

# C phase: common offset added to the wheel targets
s = s.replace("""            out[12:] = wheels(wz_req) + self.COMMON_TORQUE / max(float(self.kd[12]), 1e-6)""",
              """            out[12:] = wheels(wz_req) + self.COMMON_SPEED""")
p.write_text(s, encoding="utf-8")
print("Spin exit replicated from t15")
