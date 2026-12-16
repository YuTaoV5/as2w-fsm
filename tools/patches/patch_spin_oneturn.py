"""Rewrite SPIN as a self-triggered one-turn demo: stand -> 360 deg spin -> stand.

Pressing T starts the sequence; no key needs to be held.  The spin phase uses the
t15 yaw-target controller (k_yaw=2.5, wz_max=4.5 rad/s) and finishes one full turn
(2*pi + margin) before running the D / E0 / E exit back to the official stance.
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_cls = '''class Spin(Skill):
    """one-turn scripted spin: stand -> spin 360 deg -> stand (press T)."""

    name = "SPIN"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [1.0] * 4)
    order = None
    POSE = np.array([0.338, 1.067, -1.115,
                     -0.422, 0.925, -1.040,
                     -0.420, -0.175, -1.487,
                     0.224, -0.071, -1.502])
    FRONT_CALF = (2, 5)
    REAR_THIGH, REAR_CALF = (7, 10), (8, 11)
    PITCH_TARGET = np.deg2rad(2.0)
    KP_PITCH, KD_PITCH = 0.6, 0.08
    CALF_OFFSET, CALF_CLIP = 0.0, 0.45
    REAR_THIGH_OFFSET, REAR_CALF_OFFSET = -0.10, -0.40
    FF_YAW = 5.5
    D_HALF_CLIP, DQ_MAX = 75.0, 90.0
    # entry / exit timings (v0.1 t15)
    A_HOLD, B_ENTRY, C0_BLEND = 0.5, 1.0, 0.3
    C0_FC, C0_TAIL = 0.05, 0.04
    # one-turn yaw controller
    K_YAW, WZ_MAX = 2.5, 4.5
    YAW_TARGET = 2.0 * np.pi
    # exit timings
    D_S, E0_S, E_S = 0.4, 0.5, 1.0

    def _pitch(self):
        w, x, y, z = [float(v) for v in self.sim.data.qpos[3:7]]
        return float(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))

    @staticmethod
    def _yaw_quat(q):
        w, x, y, z = [float(v) for v in q]
        return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

    def enter(self):
        super().enter()
        self.wz_cmd = 0.0
        self.entry_extra = 0.0
        self.exit_q0 = None
        self.yaw0 = self._yaw_quat(self.sim.data.qpos[3:7])
        self.yaw = 0.0
        self.prev_yaw = self.yaw0
        self.spin_started = False
        self.phase = "ENTRY"
        self.done_t = 0.0
        self.done = False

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
        gyro = self.sim.angvel_b()
        pitch = self._pitch()
        calf_off = float(np.clip(self.CALF_OFFSET
                                 + self.KP_PITCH * (self.PITCH_TARGET - pitch)
                                 - self.KD_PITCH * float(gyro[1]),
                                 -self.CALF_CLIP, self.CALF_CLIP))
        q_spin = self._spin_pose(calf_off)
        out = np.zeros(16)

        # unwrapped accumulated yaw
        y = self._yaw_quat(self.sim.data.qpos[3:7])
        dy = (y - self.prev_yaw + np.pi) % (2 * np.pi) - np.pi
        self.yaw += dy
        self.prev_yaw = y

        def wheels(wz):
            d_half = float(np.clip(self.FF_YAW * wz, -self.D_HALF_CLIP, self.D_HALF_CLIP))
            return np.clip(np.array([-d_half, d_half, -d_half, d_half]),
                           -self.DQ_MAX, self.DQ_MAX)

        # ---- entry: A (hold) / B (blend) / C0 (settle with front-calf lift)
        if not self.spin_started and self.t < self.A_HOLD:
            out[:12] = STAND[:12]
            self.phase = "A"
            return out
        if not self.spin_started and self.t < self.A_HOLD + self.B_ENTRY:
            u = (self.t - self.A_HOLD) / self.B_ENTRY
            u = u * u * (3.0 - 2.0 * u)
            out[:12] = STAND[:12] + u * (q_spin[:12] - STAND[:12])
            self.phase = "B"
            return out
        if not self.spin_started and self.t < self.A_HOLD + self.B_ENTRY + self.C0_BLEND:
            u = (self.t - self.A_HOLD - self.B_ENTRY) / self.C0_BLEND
            u = u * u * (3.0 - 2.0 * u)
            extra = self.C0_FC * u + self.C0_TAIL * max(0.0, (u - 0.8) / 0.2)
            out[:12] = q_spin[:12]
            out[self.FRONT_CALF[0]] += extra
            out[self.FRONT_CALF[1]] += extra
            self.phase = "C0"
            return out

        # ---- spin: one turn with the yaw-target controller
        if not self.spin_started and self.yaw < self.YAW_TARGET - 0.02:
            self.phase = "C"
            wz_req = float(np.clip(self.K_YAW * (self.YAW_TARGET - self.yaw),
                                   0.0, self.WZ_MAX))
            self.wz_cmd = wz_req
            out[:12] = q_spin[:12]
            out[12:] = wheels(wz_req)
            return out
        if not self.spin_started:
            self.spin_started = True
            self.done_t = 0.0
            self.phase = "D"

        # ---- exit: D (spin down) -> E0 (catch) -> E (stand)
        self.done_t += CTRL_DT
        if self.done_t <= self.D_S:
            self.phase = "D"
            out[:12] = q_spin[:12]
            out[12:] = wheels(0.0) * max(0.0, 1.0 - self.done_t / self.D_S)
        elif self.done_t <= self.D_S + self.E0_S:
            self.phase = "E0"
            if self.exit_q0 is None:
                self.exit_q0 = self.sim.q16()[:12].copy()
            out[:12] = self.exit_q0
        elif self.done_t <= self.D_S + self.E0_S + self.E_S:
            self.phase = "E"
            if self.exit_q0 is None:
                self.exit_q0 = self.sim.q16()[:12].copy()
            u = float(np.clip((self.done_t - self.D_S - self.E0_S) / self.E_S, 0.0, 1.0))
            u = u * u * (3.0 - 2.0 * u)
            out[:12] = self.exit_q0 + u * (STAND[:12] - self.exit_q0)
        else:
            self.phase = "DONE"
            self.done = True
            out[:12] = STAND[:12]
        return out

    def auto_next(self):
        return "FACTORY_STAND" if self.done else None

    def status(self):
        return f"spin {self.phase} yaw={np.degrees(self.yaw):.0f}deg"


'''

start = s.index("class Spin(Skill):")
end = s.index("class Backflip(Skill):")
s = s[:start] + new_cls + s[end:]
p.write_text(s, encoding="utf-8")
print("Spin rewritten as one-turn demo")
