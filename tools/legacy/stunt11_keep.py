"""B (STUNT11) with the policy kept running on ref[-1] until upright, then handoff."""
import os
import numpy as np
import as2w_fsm as A

LOW = np.array([[-.785, -2., -2.7677]] * 2 + [[-.785, -1.3, -2.7677]] * 2).ravel()
HIGH = np.array([[.785, 3.492, -.8133]] * 2 + [[.785, 4.19, -.8133]] * 2).ravel()
SPEED = np.array([25., 25., 16.67] * 4 + [98.47] * 4)
JIT = 0.008
ORIG = A.StuntMimic._reset_robot


class StuntKeep(A.StuntMimic):
    KEEP_MAX = int(os.environ.get("KEEP", "50"))

    def auto_next(self):
        if self.frame < len(self.ref):
            return None
        up = float(self.sim.upright())
        z = float(self.sim.base_pos()[2])
        om = float(np.linalg.norm(self.sim.angvel_b()))
        if up > 0.93 and z > 0.30 and om < 1.0:
            return "FACTORY_STAND"
        if self.frame >= len(self.ref) + self.KEEP_MAX:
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
    for k in range(400):
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()
        p = sim.base_pos()
        q = sim.data.qpos[3:7].copy()
        rows.append([k * 0.02, sim.upright(), *p, *q, *sim.q16(), *sim.dq16()])
        states.append(fsm.name)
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
    return dict(seed=seed, state=str(states[-1]),
                q_exc=round(float(exc.max()), 4), speed=round(float(speed), 3),
                wind=round(float(np.degrees(wind[-1])), 1),
                final_up=round(float(arr[-1, 1]), 3),
                final_z=round(float(arr[-1, 4]), 3),
                min_up=round(float(arr[:, 1].min()), 3),
                fall=("PASSIVE" in states) or ("GETUP" in states))


A.StuntMimic = StuntKeep
N = int(os.environ.get("N", "20"))
ok = 0
for s in range(N):
    m = run(s)
    ok += int(m["state"] == "FACTORY_STAND")
    print(m, flush=True)
print("FACTORY_STAND", ok, "/", N, flush=True)
