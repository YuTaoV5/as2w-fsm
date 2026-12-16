"""Collect side-flip (SF500) failure data for handing to an agent.

Columns of the numeric trace (after the fix):
  0 t, 1 upright, 2:5 base xyz, 5 |v|, 6 |w|, 7:23 q16, 23:39 dq16, 39:55 tau16, 55:71 target16
"""
import csv
import numpy as np
import mujoco
import as2w_fsm as A


class Args:
    pass


LO = np.array([-0.785, -2.0, -2.7677] * 4)
HI = np.array([0.785, 3.492, -0.8133] * 4)
DQ_LIM = np.array([25.0, 25.0, 16.67] * 4 + [98.47] * 4)


def make(jitter, seed):
    rng = np.random.default_rng(seed)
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
    if jitter > 0:
        d = sim.data
        qa = sim.qadr
        q = np.array(d.qpos[qa], float)
        q[:12] += rng.normal(0.0, jitter, 12)
        d.qpos[qa] = q
        mujoco.mj_forward(sim.model, d)
    return sim, skills, fsm


def run_trial(seed, jitter=0.008, n_ticks=400):
    sim, skills, fsm = make(jitter, seed)
    fsm.switch("SIDEFLIP")
    rows = []
    states = []
    for k in range(n_ticks):
        out = fsm.step(np.zeros(3))
        tgt = sim.target.copy()
        sim.apply(out)
        sim.step()
        tau = sim.display_torque()
        q = sim.q16()
        dq = sim.dq16()
        p = sim.base_pos()
        states.append(fsm.name)
        rows.append(
            [round(k * 0.02, 3), round(float(sim.upright()), 4)]
            + [round(float(v), 4) for v in p]
            + [round(float(np.linalg.norm(sim.data.qvel[:3])), 4),
               round(float(np.linalg.norm(sim.data.qvel[3:6])), 4)]
            + [round(float(v), 4) for v in q]
            + [round(float(v), 4) for v in dq]
            + [round(float(v), 3) for v in tau]
            + [round(float(v), 4) for v in tgt]
        )
    return rows, np.array(rows, float), states


def metrics(arr, states, n_ref=120):
    t, up = arr[:, 0], arr[:, 1]
    z = arr[:, 4]
    vlin, vang = arr[:, 5], arr[:, 6]
    q = arr[:, 7:19]
    dq = arr[:, 23:39]
    tape = slice(0, n_ref)
    qlim = np.maximum(q[tape] - HI, LO - q[tape])
    q_excess = float(np.clip(qlim, 0, None).max())
    spd = float((np.abs(dq[tape]) / DQ_LIM).max())
    hold = slice(n_ref, min(n_ref + 30, len(up)))
    hold_min = float(up[hold].min()) if hold.stop > hold.start else float(up[-1])
    fall = np.where(up < 0.45)[0]
    return dict(
        min_up=round(float(up.min()), 3),
        max_z=round(float(z.max()), 3),
        tape_end_up=round(float(up[n_ref - 1]), 3),
        tape_end_z=round(float(z[n_ref - 1]), 3),
        hold_min_up=round(hold_min, 3),
        q_limit_excess=round(q_excess, 4),
        peak_speed_ratio=round(spd, 3),
        vlin_end=round(float(vlin[n_ref - 1]), 3),
        vang_end=round(float(vang[n_ref - 1]), 3),
        fall_t=round(float(t[fall[0]]), 2) if len(fall) else "",
        final_up=round(float(up[-1]), 3),
        final_state=states[-1],
    )


def main():
    summary = []
    worst_trace = None
    worst_fail = -999.0
    worst_states = None
    for i in range(10):
        seed = 2934 + i
        rows, arr, states = run_trial(seed, jitter=0.008 if i else 0.0)
        m = {"trial": i, "seed": seed, **metrics(arr, states)}
        summary.append(m)
        fail = -m["min_up"] + (0 if m["hold_min_up"] > 0.9 else 1)
        if fail > worst_fail:
            worst_fail = fail
            worst_trace = arr
            worst_states = states
        print({k: m[k] for k in ("trial", "min_up", "tape_end_up", "q_limit_excess",
                                 "peak_speed_ratio", "hold_min_up", "final_state")}, flush=True)

    keys = list(summary[0].keys())
    with open("sideflip_fixed_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(summary)
    if worst_trace is not None:
        np.savez("sideflip_fixed_trace.npz", trace=worst_trace,
                 states=np.array(worst_states), ref=np.load("sideflip-reference.npz")["targets"])
    print("saved sideflip_fixed_summary.csv / sideflip_fixed_trace.npz")


if __name__ == "__main__":
    main()
