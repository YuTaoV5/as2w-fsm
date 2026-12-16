"""Spin: replay the official transition tapes extracted from the lowstate cache.

entry tape : official 500.0 -> 501.6 s (81 rows @50 Hz), played over B=1.0 s
C0         : entry[-1] -> t15 spin pose (front calf +0.14*s + 0.12*tail)
C          : t15 spin pose + pitch PD + yaw controller + common wheel offset
E0         : spin pose -> official 504.8 s pose (exit[0])
E          : official 504.8 -> 506.5 s replay (86 rows @50 Hz, 1.7 s)
F          : hold 506.5 pose briefly, then hand off
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

# 1) enter(): load the tapes
s = s.replace(
"""    def enter(self):
        super().enter()
        self.wz_cmd = 0.0
        self.entry_extra = 0.0
        self.exit_q0 = None""",
"""    def enter(self):
        super().enter()
        root = Path(str(self.cfg.get("root", ".")))
        tp = np.load(root / "spin_tapes.npz")
        self.t_entry = np.asarray(tp["entry"], float)
        self.t_exit = np.asarray(tp["exit"], float)
        self.q_spin15 = np.asarray(tp["spin"], float)
        self.wz_cmd = 0.0
        self.entry_extra = 0.0
        self.exit_q0 = None""")

# 2) spin pose comes from the tape (t15 variant with the offsets)
s = s.replace("        q_spin = self._spin_pose(calf_off)",
              "        q_spin = self.q_spin15.copy()\n"
              "        q_spin[self.FRONT_CALF[0]] += calf_off\n"
              "        q_spin[self.FRONT_CALF[1]] += calf_off")

# 3) B: official entry replay
s = s.replace(
"""        if not self.spin_started and self.t < self.A_HOLD + self.B_ENTRY:
            u = (self.t - self.A_HOLD) / self.B_ENTRY
            u = u * u * (3.0 - 2.0 * u)
            out[:12] = STAND[:12] + u * (q_spin[:12] - STAND[:12])
            self.phase = "B"
            return out""",
"""        if not self.spin_started and self.t < self.A_HOLD + self.B_ENTRY:
            u = (self.t - self.A_HOLD) / self.B_ENTRY
            idx = float(np.clip(u * (len(self.t_entry) - 1), 0, len(self.t_entry) - 1))
            i0 = int(idx); i1 = min(i0 + 1, len(self.t_entry) - 1); f = idx - i0
            out[:12] = self.t_entry[i0] * (1 - f) + self.t_entry[i1] * f
            self.phase = "B"
            return out""")

# 4) C0: from the end of the entry tape to the spin pose, with the v0.1 extras
s = s.replace(
"""            extra = self.C0_FC * u + self.C0_TAIL * max(0.0, (u - 0.8) / 0.2)
            out[:12] = q_spin[:12]
            out[self.FRONT_CALF[0]] += extra
            out[self.FRONT_CALF[1]] += extra""",
"""            extra = self.C0_FC * u + self.C0_TAIL * max(0.0, (u - 0.8) / 0.2)
            base = self.t_entry[-1]
            out[:12] = base + u * (q_spin[:12] - base)
            out[self.FRONT_CALF[0]] = base[self.FRONT_CALF[0]] + u * (q_spin[self.FRONT_CALF[0]] - base[self.FRONT_CALF[0]]) + extra
            out[self.FRONT_CALF[1]] = base[self.FRONT_CALF[1]] + u * (q_spin[self.FRONT_CALF[1]] - base[self.FRONT_CALF[1]]) + extra""")

# 5) restore the v0.1 C0 amplitudes now that the real tapes are used
s = s.replace("    C0_FC, C0_TAIL = 0.05, 0.04", "    C0_FC, C0_TAIL = 0.14, 0.12")

# 6) E0 / E / F: official 504.8->506.5 replay
old_exit = """        elif self.done_t <= self.D_S + self.E0_S:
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
            out[12:] = np.full(4, 1.0 * (1.0 - u))   # keep a little wheel support
        else:
            self.phase = "DONE"
            self.done = True
            out[:12] = STAND[:12]"""
new_exit = """        elif self.done_t <= self.D_S + self.E0_S:
            # E0: 0.3 s smoothstep spin pose -> official 504.8 s pose
            self.phase = "E0"
            u = float(np.clip((self.done_t - self.D_S) / self.E0_S, 0.0, 1.0))
            u = u * u * (3.0 - 2.0 * u)
            out[:12] = q_spin[:12] + u * (self.t_exit[0] - q_spin[:12])
        elif self.done_t <= self.D_S + self.E0_S + self.E_S:
            # E: replay the official 504.8 -> 506.5 s trajectory
            self.phase = "E"
            u = float(np.clip((self.done_t - self.D_S - self.E0_S) / self.E_S, 0.0, 1.0))
            idx = float(np.clip(u * (len(self.t_exit) - 1), 0, len(self.t_exit) - 1))
            i0 = int(idx); i1 = min(i0 + 1, len(self.t_exit) - 1); f = idx - i0
            out[:12] = self.t_exit[i0] * (1 - f) + self.t_exit[i1] * f
        elif self.done_t <= total_exit + 0.3:
            self.phase = "F"
            out[:12] = self.t_exit[-1]
        else:
            self.phase = "DONE"
            self.done = True
            out[:12] = self.t_exit[-1]"""
assert old_exit in s
s = s.replace(old_exit, new_exit, 1)
p.write_text(s, encoding="utf-8")
print("Spin now replays the official tapes")
