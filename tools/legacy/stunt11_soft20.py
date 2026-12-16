"""B (run5 STUNT11) + late soft-catch hold (55/2 CATCH -> 120/6 -> 200/4), 20 seeds."""
import os
import numpy as np
import as2w_fsm as A

LOW = np.array([[-.785, -2., -2.7677]] * 2 + [[-.785, -1.3, -2.7677]] * 2).ravel()
HIGH = np.array([[.785, 3.492, -.8133]] * 2 + [[.785, 4.19, -.8133]] * 2).ravel()
SPEED = np.array([25., 25., 16.67] * 4 + [98.47] * 4)
JIT = 0.008
ORIG = A.StuntMimic._reset_robot


class StuntSoft(A.StuntMimic):
    TRIGGER_FRAME = int(os.environ.get("TF", "100"))
    TRIGGER_UP = float(os.environ.get("TUP", "0.93"))
    TRIGGER_Z = 0.25
    FORCE = os.environ.get("FORCE", "0") == "1"
    CATCH_S, RISE_S, HOLD_S = 0.20, 0.60, 1.00
    KP0, KD0, KP_MID, KP1, KD1 = 55.0, 2.0, 120.0, 200.0, 6.0
    RATE = 8.0
    MAX_HOLD = 4.0

    def enter(self):
        super().enter()
        self.phase = "WAIT"
        self.pt = 0.0
        self.q_catch = None
        self.prev = None
        self.hold_frame = -1
        self.hold_done_t = 0.0

    def start_hold(self):
        self.phase = "CATCH"
        self.pt = 0.0
        self.hold_frame = self.frame
        self.q_catch = self.sim.q16()[:12].copy()
        self.prev = np.concatenate([self.q_catch, np.zeros(4)])
        self.sim.set_gains(np.array([self.KP0] * 12 + [0.0] * 4),
                           np.array([self.KD0] * 12 + [2.0] * 4))

    def _target(self, kp, kd, tgt):
        self.sim.set_gains(np.array([kp] * 12 + [0.0] * 4),
                           np.array([kd] * 12 + [2.0] * 4))
        tgt = np.asarray(tgt, float).copy()
        tgt[12:] = 0.0
        lim = self.RATE * A.CTRL_DT
        tgt[:12] = np.clip(tgt[:12], self.prev[:12] - lim, self.prev[:12] + lim)
        self.prev = tgt.copy()
        return tgt

    def step(self, cmd):
        if self.phase == "WAIT":
            out = super().step(cmd)
            up = float(self.sim.upright())
            z = float(self.sim.base_pos()[2])
            if self.frame >= self.TRIGGER_FRAME and (self.FORCE or up < self.TRIGGER_UP or z < self.TRIGGER_Z):
                self.start_hold()
            return out
        self.t += A.CTRL_DT
        self.pt += A.CTRL_DT
        up = float(self.sim.upright())
        z = float(self.sim.base_pos()[2])
        if self.phase == "CATCH":
            if self.pt >= self.CATCH_S:
                self.phase = "RISE"
                self.pt = 0.0
            else:
                self.frame += 1
                return self._target(self.KP0, self.KD0, self.prev)
        if self.phase == "RISE":
            u = min(1.0, self.pt / self.RISE_S)
            s = u * u * (3.0 - 2.0 * u)
            kp = (self.KP0 + (self.KP_MID - self.KP0) * min(1.0, u / 0.5)
                  if u < 0.5 else
                  self.KP_MID + (self.KP1 - self.KP_MID) * min(1.0, (u - 0.5) / 0.5))
            kd = self.KD0 + (self.KD1 - self.KD0) * u
            tgt = self.prev.copy()
            tgt[:12] = self.q_catch + s * (A.STAND[:12] - self.q_catch)
            out = self._target(kp, kd, tgt)
            if u >= 1.0:
                self.phase = "HOLD"
                self.pt = 0.0
            self.frame += 1
            return out
        # HOLD
        self.frame += 1
        return self._target(self.KP1, self.KD1, np.concatenate([A.STAND[:12], np.zeros(4)]))

    def auto_next(self):
        if self.phase == "WAIT":
            if self.frame >= len(self.ref):
                up = float(self.sim.upright())
                z = float(self.sim.base_pos()[2])
                om = float(np.linalg.norm(self.sim.angvel_b()))
                if up > 0.93 and z > 0.30 and om < 1.0:
                    return "FACTORY_STAND"
                self.start_hold()
            return None
        if self.phase != "HOLD" or self.pt < self.HOLD_S:
            return None
        up = float(self.sim.upright())
        z = float(self.sim.base_pos()[2])
        om = float(np.linalg.norm(self.sim.angvel_b()))
        if up > 0.93 and z > 0.30 and om < 1.0:
            return "FACTORY_STAND"
        self.hold_done_t += A.CTRL_DT
        if self.hold_done_t > self.MAX_HOLD:
            return "PASSIVE"
        return None


def run(seed):
    a = type("Args", (), {})()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = "flat/as2w_terrain.xml"
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    for _ in range(100):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()

    def patched(self):
        ORIG(self)
        rng = np.random.default_rng(seed)
        q = sim.data.qpos[sim.qadr].copy()
        q[:12] += rng.normal(0.0, JIT, 12)
        sim.data.qpos[sim.qadr] = q
        A.mujoco.mj_forward(sim.model, sim.data)

    A.StuntMimic._reset_robot = patched
    fsm.switch("STUNT11")
    rows, states = [], []
    hf = -1
    for k in range(400):
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()
        p = sim.base_pos()
        q = sim.data.qpos[3:7].copy()
        rows.append([k * 0.02, sim.upright(), *p, *q, *sim.q16(), *sim.dq16()])
        states.append(fsm.name)
        sk = skills["STUNT11"]
        if getattr(sk, "hold_frame", -1) >= 0 and hf < 0:
            hf = sk.hold_frame
    arr = np.array(rows)
    q = arr[:, 9:21]
    dq = arr[:, 25:41]
    exc = np.clip(np.maximum(q - HIGH, LOW - q), 0, None)[:128]
    speed = (np.abs(dq[:128]) / SPEED).max()
    quat = arr[:, 5:9]
    a0 = quat[0]
    scalar = (quat * a0).sum(1)
    vector = a0[0] * quat[:, 1:] - quat[:, :1] * a0[1:] - np.cross(quat[:, 1:], a0[1:])
    wind = 2 * np.unwrap(np.arctan2(-vector[:, 0], scalar), period=np.pi)
    return dict(seed=seed, state=str(states[-1]), hold_frame=hf,
                q_exc=round(float(exc.max()), 4), speed=round(float(speed), 3),
                wind=round(float(np.degrees(wind[-1])), 1),
                final_up=round(float(arr[-1, 1]), 3),
                final_z=round(float(arr[-1, 4]), 3),
                min_up=round(float(arr[:, 1].min()), 3),
                fall=("PASSIVE" in states) or ("GETUP" in states))


A.StuntMimic = StuntSoft
N = int(os.environ.get("N", "20"))
ok = 0
for s in range(N):
    m = run(s)
    ok += int(m["state"] == "FACTORY_STAND")
    print(m, flush=True)
print("FACTORY_STAND", ok, "/", N, flush=True)
