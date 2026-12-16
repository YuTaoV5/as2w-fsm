"""B (run5 STUNT11) + late stance-gated 200/4 fallback, 20 seeds, jitter 0.008."""
import numpy as np
import os
import as2w_fsm as A

LOW = np.array([[-.785, -2., -2.7677]] * 2 + [[-.785, -1.3, -2.7677]] * 2).ravel()
HIGH = np.array([[.785, 3.492, -.8133]] * 2 + [[.785, 4.19, -.8133]] * 2).ravel()
SPEED = np.array([25., 25., 16.67] * 4 + [98.47] * 4)
JIT = 0.008
ORIG = A.StuntMimic._reset_robot


class StuntHold(A.StuntMimic):
    TRIGGER_FRAME = 100
    HOLD_S = 0.5
    KP, KD = 200.0, 4.0
    MAX_HOLD = 4.0
    RATE = 8.0
    TRIGGER_UP = float(os.environ.get("TUP", "0.93"))
    TRIGGER_Z = 0.25

    def enter(self):
        super().enter()
        self.holding = False
        self.hold_t = 0.0
        self.hold_from = None
        self.prev = None
        self.hold_done_t = 0.0
        self.hold_frame = -1

    def start_hold(self):
        self.holding = True
        self.hold_t = 0.0
        self.hold_done_t = 0.0
        self.hold_frame = self.frame
        self.hold_from = self.sim.q16()[:12].copy()
        self.prev = np.concatenate([self.hold_from, np.zeros(4)])
        self.sim.set_gains(np.array([self.KP] * 12 + [0.0] * 4),
                           np.array([self.KD] * 12 + [2.0] * 4))

    def step(self, cmd):
        if not self.holding:
            out = super().step(cmd)
            up = float(self.sim.upright())
            z = float(self.sim.base_pos()[2])
            if self.frame >= self.TRIGGER_FRAME and (up < self.TRIGGER_UP or z < self.TRIGGER_Z):
                self.start_hold()
            return out
        self.t += A.CTRL_DT
        self.hold_t += A.CTRL_DT
        u = min(1.0, self.hold_t / self.HOLD_S)
        s = u * u * (3.0 - 2.0 * u)
        tgt = np.concatenate([self.hold_from + s * (A.STAND[:12] - self.hold_from),
                              np.zeros(4)])
        lim = self.RATE * A.CTRL_DT
        tgt[:12] = np.clip(tgt[:12], self.prev[:12] - lim, self.prev[:12] + lim)
        self.prev = tgt.copy()
        self.frame += 1
        return tgt

    def auto_next(self):
        if self.holding:
            if self.hold_t < self.HOLD_S:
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
        if self.frame >= len(self.ref):
            up = float(self.sim.upright())
            z = float(self.sim.base_pos()[2])
            om = float(np.linalg.norm(self.sim.angvel_b()))
            if up > 0.93 and z > 0.30 and om < 1.0:
                return "FACTORY_STAND"
            self.start_hold()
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
    rows, states, hf = [], [], -1
    for k in range(400):
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()
        p = sim.base_pos()
        q = sim.data.qpos[3:7].copy()
        rows.append([k * 0.02, sim.upright(), *p, *q, *sim.q16(), *sim.dq16()])
        states.append(fsm.name)
        if getattr(skills["STUNT11"], "hold_frame", -1) >= 0 and hf < 0:
            hf = skills["STUNT11"].hold_frame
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


A.StuntMimic = StuntHold
N = int(os.environ.get("N", "20"))
ok = 0
for s in range(N):
    m = run(s)
    ok += int(m["state"] == "FACTORY_STAND")
    print(m, flush=True)
print("FACTORY_STAND", ok, "/", N, flush=True)
