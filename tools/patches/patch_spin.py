"""Add the scripted SPIN skill from AS2W_SPIN_SCRIPTED_v0_DEPLOY_20261209.

Control law (scripted_contract.md):
  q_leg = official 502.5 s spin pose
          + front_thigh_offset + front calf (calf_off)
          + rear_thigh_offset (-0.10) + rear_calf_offset (-0.40)
          + FL/FR hip +-hip_off(roll)
  calf_off = calf_offset + kp_pitch*(pitch_target - pitch) - kd_pitch*pitch_rate
             + ki_pitch*I + kp_z*(z_ref - z) - kd_z*vz     (clip +-0.45)
  wz_cmd  = slew(wz_req, +-slew*dt)                        (clip +-14)
  d_half  = ff_yaw*wz_cmd + kp_yaw*(wz_cmd-wz)             (clip +-75)
  wheel target: FL=RL=-d_half, FR=RR=+d_half               (clip +-dq_max)
"""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

new_cls = '''class Spin(Skill):
    """scripted front-axle spin: official 502.5 s pose + pitch PD + yaw feed-forward."""

    name = "SPIN"
    kp = np.array([200.0] * 12 + [0.0] * 4)
    kd = np.array([4.0] * 12 + [1.0] * 4)
    order = O_CANON
    POSE = np.array([0.338, 1.067, -1.115,      # FL hip/thigh/calf
                     -0.422, 0.925, -1.040,     # FR
                     -0.420, -0.175, -1.487,    # RL
                     0.224, -0.071, -1.502])    # RR
    FRONT_CALF = (2, 5)         # FL_calf, FR_calf in CANON
    REAR_THIGH, REAR_CALF = (7, 10), (8, 11)
    PITCH_TARGET = np.deg2rad(2.0)
    KP_PITCH, KD_PITCH = 0.6, 0.08
    CALF_OFFSET, CALF_CLIP = 0.0, 0.45
    FRONT_THIGH_OFFSET = 0.0
    REAR_THIGH_OFFSET, REAR_CALF_OFFSET = -0.10, -0.40
    KP_ROLL, KD_ROLL, HIP_CLIP = 0.0, 0.0, 0.25
    KP_Z, KD_Z, Z_REF = 0.0, 0.0, 0.2726
    FF_YAW, KP_YAW = 5.5, 0.0
    D_HALF_CLIP, DQ_MAX, WZ_LIMIT, SLEW = 75.0, 90.0, 14.0, 20.0

    def enter(self):
        super().enter()
        self.wz_cmd = 0.0
        self.done_t = 0.0

    def _pitch(self):
        w, x, y, z = [float(v) for v in self.sim.data.qpos[3:7]]
        return float(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))

    def step(self, cmd):
        self.t += CTRL_DT
        g = self.sim.gravity_b()
        pitch = self._pitch()
        pitch_rate = float(self.sim.angvel_b()[1])
        roll = float(np.arctan2(g[1], -g[2]))
        wz = float(self.sim.angvel_b()[2])

        # yaw command: the SPIN key maps the walk-command scale (0.8) onto 14 rad/s
        wz_req = float(np.clip(cmd[2] * (self.WZ_LIMIT / 0.8), -self.WZ_LIMIT, self.WZ_LIMIT))
        self.wz_cmd += float(np.clip(wz_req - self.wz_cmd,
                                     -self.SLEW * CTRL_DT, self.SLEW * CTRL_DT))

        calf_off = (self.CALF_OFFSET
                    + self.KP_PITCH * (self.PITCH_TARGET - pitch)
                    - self.KD_PITCH * pitch_rate
                    + self.KP_Z * (self.Z_REF - float(self.sim.base_pos()[2]))
                    - self.KD_Z * float(self.sim.data.qvel[2]))
        calf_off = float(np.clip(calf_off, -self.CALF_CLIP, self.CALF_CLIP))

        q = self.POSE.copy()
        q[self.FRONT_CALF[0]] += calf_off
        q[self.FRONT_CALF[1]] += calf_off
        for i in range(4):
            q[i] += float(np.clip(self.KP_ROLL * roll + self.KD_ROLL * float(self.sim.angvel_b()[0]),
                                  -self.HIP_CLIP, self.HIP_CLIP))
        q[self.REAR_THIGH[0]] += self.REAR_THIGH_OFFSET
        q[self.REAR_THIGH[1]] += self.REAR_THIGH_OFFSET
        q[self.REAR_CALF[0]] += self.REAR_CALF_OFFSET
        q[self.REAR_CALF[1]] += self.REAR_CALF_OFFSET
        q[:12] = np.clip(q[:12], JOINT_LO[:12] + 0.06, JOINT_HI[:12] - 0.06)

        d_half = self.FF_YAW * self.wz_cmd + self.KP_YAW * (self.wz_cmd - wz)
        d_half = float(np.clip(d_half, -self.D_HALF_CLIP, self.D_HALF_CLIP))
        wheels = np.array([-d_half, d_half, -d_half, d_half])
        wheels = np.clip(wheels, -self.DQ_MAX, self.DQ_MAX)

        # stop spinning 0.5 s after the key is released
        if float(np.abs(cmd).max()) < 0.01:
            self.done_t += CTRL_DT
        else:
            self.done_t = 0.0

        out = np.zeros(16)
        out[:12] = q[:12]
        out[12:] = wheels
        return out

    def auto_next(self):
        return "FACTORY_STAND" if self.done_t > 0.5 else None

    def status(self):
        return f"spin wz_cmd={self.wz_cmd:.1f}"


'''

anchor = "class Backflip(Skill):"
s = s[:s.index(anchor)] + new_cls + s[s.index(anchor):]

# register + hotkey
s = s.replace('"BACKFLIP": mk(Backflip, "backflip"),',
              '"BACKFLIP": mk(Backflip, "backflip"),\n        "SPIN": Spin(sim, cfg),')
s = s.replace('state_keys = {"0": "PASSIVE", "1": "GETUP", "2": "FLATWALK",\n                  "6": "BACKFLIP", "8": "FACTORY_STAND"}',
              'state_keys = {"0": "PASSIVE", "1": "GETUP", "2": "FLATWALK",\n'
              '                  "6": "BACKFLIP", "8": "FACTORY_STAND",\n'
              '                  "t": "SPIN"}')
s = s.replace('6=backflip 0=passive', '6=backflip t=spin 0=passive')
p.write_text(s, encoding="utf-8")
print("Spin skill added")
