"""Run the stunt-mimic DR sideflip (STUNT11 / L360dr) in the as2w_fsm harness and
compute the package-style metrics, for comparison with SIDEFLIP (m500 + hold)."""
import numpy as np
import as2w_fsm as A

LOW = np.array([[-.785, -2., -2.7677]] * 2 + [[-.785, -1.3, -2.7677]] * 2).ravel()
HIGH = np.array([[.785, 3.492, -.8133]] * 2 + [[.785, 4.19, -.8133]] * 2).ravel()
SPEED = np.array([25., 25., 16.67] * 4 + [98.47] * 4)


class Args:
    pass


def run(skill, n=400):
    a = Args()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = "flat/as2w_terrain.xml"
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    for _ in range(100):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()
    fsm.switch(skill)
    rows, states = [], []
    for k in range(n):
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()
        p = sim.base_pos()
        quat = sim.data.qpos[3:7].copy()
        rows.append([k * 0.02, sim.upright(), *p, *quat, *sim.q16(), *sim.dq16()])
        states.append(fsm.name)
    return np.array(rows), np.array(states), sim


def metrics(arr, states):
    t, up, z = arr[:, 0], arr[:, 1], arr[:, 4]
    q = arr[:, 9:21]
    dq = arr[:, 25:41]
    exc = np.clip(np.maximum(q - HIGH, LOW - q), 0, None)
    exct = exc[:128] if len(exc) >= 128 else exc
    speed = (np.abs(dq[:128]) / SPEED).max() if len(dq) >= 128 else (np.abs(dq) / SPEED).max()
    quat = arr[:, 5:9]
    a = quat[0]
    scalar = (quat * a).sum(1)
    vector = a[0] * quat[:, 1:] - quat[:, :1] * a[1:] - np.cross(quat[:, 1:], a[1:])
    wind = 2 * np.unwrap(np.arctan2(-vector[:, 0], scalar), period=np.pi)
    up_tail = up[-18:].min()
    return dict(
        final_state=states[-1],
        min_up=round(float(up.min()), 3),
        final_up=round(float(up[-1]), 3),
        final_z=round(float(z[-1]), 3),
        q_excess=round(float(exct.max()), 4),
        peak_speed=round(float(speed), 3),
        winding_deg=round(float(np.degrees(wind[-1])), 1),
        up_tail=round(float(up_tail), 3),
        z_tail=[round(float(z[-18:].min()), 3), round(float(z[-18:].max()), 3)],
    )


for skill in ("STUNT11", "SIDEFLIP"):
    arr, states, sim = run(skill)
    m = metrics(arr, states)
    print(skill, m, flush=True)
    np.savez(f"/tmp/{skill}_trace.npz", trace=arr, states=states)
