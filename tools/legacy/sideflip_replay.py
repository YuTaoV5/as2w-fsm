#!/usr/bin/env python3
"""MuJoCo side-flip replay with an optional backflip-style landing hold.

This is a cross-engine sanity check, not the Isaac gate: the package's MuJoCo
lib/model were not delivered, so the AS2-W flat/terrain model from as2w_fsm is
used. The reference and residual actor are the delivered side-flip artifacts.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SIDE = HERE / 'sideflip'
ROOT = HERE
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'sideflip'))
import as2w_fsm as F  # noqa: E402
from actor_numpy import Actor  # noqa: E402

SCALE = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
SPEED = np.array([25.0, 25.0, 16.67, 98.47] * 4)
EFFORT = np.array([60.0, 60.0, 90.0, 15.0] * 4)
LIM = .15
WLIM = 4.5


def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3.0 - 2.0 * u)


def run(hold_frame, kp0, kp1, kd0, kd1, catch, blend, hold_s, wheel_kd, frames=120, seed=0):
    ref = np.load(SIDE / "sideflip-reference.npz")["targets"].astype(float)
    actor = Actor(SIDE / "actor_weights.npz")
    sim = F.Sim(ROOT / "flat/as2w_terrain.xml")
    sim.reset()
    sim.set_gains(np.array([55.0] * 12 + [0.0] * 4),
                  np.array([2.0] * 12 + [2.0] * 4))
    last = np.zeros(16, np.float32)
    rows = []
    hold = False
    pt = 0.0
    hold_from = F.STAND[:12].copy()
    phase = 0
    while phase < frames:
        q = sim.q16()
        dq = sim.dq16()
        if hold_frame is not None and phase >= hold_frame:
            hold = True
        if hold:
            if pt == 0.0:
                hold_from = q[:12].copy()
                sim.set_gains(np.array([kp0] * 12 + [0.0] * 4),
                              np.array([kd0] * 12 + [wheel_kd] * 4))
            if pt < catch:
                target = F.STAND.copy()
                target[:12] = hold_from
                kp, kd = kp0, kd0
            else:
                u = min(1.0, (pt - catch) / max(blend, 1e-3))
                ss = smooth(u)
                target = F.STAND.copy()
                target[:12] = hold_from + ss * (F.STAND[:12] - hold_from)
                kp = kp0 + (kp1 - kp0) * ss
                kd = kd0 + (kd1 - kd0) * ss
            sim.set_gains(np.array([kp] * 12 + [0.0] * 4),
                          np.array([kd] * 12 + [wheel_kd] * 4))
            pt += F.CTRL_DT
            if pt > catch + blend + hold_s:
                break
        else:
            w = sim.angvel_b() * .25
            g = sim.gravity_b()
            x = float(phase) / max(1, len(ref) - 1)
            ph = np.array([x, np.sin(2. * np.pi * x), np.cos(2. * np.pi * x)])
            qrel = q - F.STAND
            qrel[12:] = 0.0
            obs = np.concatenate([w, g, ph, qrel, dq * .05, last]).astype(np.float32)
            a = np.clip(actor(obs), -100, 100).astype(np.float32)
            last = a
            res = a * SCALE
            res[:12] = np.clip(res[:12], -LIM, LIM)
            res[12:] = np.clip(res[12:], -WLIM, WLIM)
            target = ref[min(phase, len(ref) - 1)].copy() + res
            target[:12] = np.clip(target[:12], F.JOINT_LO[:12] + .008, F.JOINT_HI[:12] - .008)
            target[12:] = np.clip(target[12:], -65., 65.)
            phase += 1
        sim.apply(target)
        sim.step()
        tau = sim.display_torque()
        rows.append((sim.data.time, sim.upright(), *sim.base_pos(),
                     float(np.linalg.norm(sim.data.qvel[0:3])),
                     float(np.linalg.norm(sim.data.qvel[3:6])),
                     q.copy(), dq.copy(), tau.copy()))
        if len(rows) > 500:
            break
    arr = rows
    up = np.array([r[1] for r in arr])
    z = np.array([r[4] for r in arr])
    sp = np.array([r[5] for r in arr])
    om = np.array([r[6] for r in arr])
    dqs = np.array([r[8] for r in arr])
    taus = np.array([r[9] for r in arr])
    ratio = np.abs(dqs[:, :12]) / SPEED[:12]
    eff = np.abs(taus[:, :12]) / EFFORT[:12]
    return dict(hold_frame=hold_frame, kp0=kp0, kp1=kp1, kd0=kd0, kd1=kd1, catch=catch, blend=blend,
                wheel_kd=wheel_kd, frames=phase,
                up_min=float(up.min()), up_final=float(up[-1]),
                z_max=float(z.max()), z_final=float(z[-1]),
                speed_final=float(sp[-1]), omega_final=float(om[-1]),
                peak_speed_ratio=float(ratio.max()),
                peak_effort_fraction=float(eff.max()),
                displacement=float(np.linalg.norm(np.array([r[2] for r in arr])[-1]
                                                  - np.array([r[2] for r in arr])[0])))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--hold-frame", type=int, default=-1)
    ap.add_argument("--kp0", type=float, default=120.)
    ap.add_argument("--kp1", type=float, default=200.)
    ap.add_argument("--kd0", type=float, default=2.)
    ap.add_argument("--kd1", type=float, default=6.)
    ap.add_argument("--catch", type=float, default=0.2)
    ap.add_argument("--blend", type=float, default=.6)
    ap.add_argument("--hold", type=float, default=1.2)
    ap.add_argument("--wheel-kd", type=float, default=2.)
    ap.add_argument("--frames", type=int, default=120)
    args = ap.parse_args()
    hf = None if args.hold_frame < 0 else args.hold_frame
    r = run(hf, args.kp0, args.kp1, args.kd0, args.kd1, args.catch, args.blend,
            args.hold, args.wheel_kd, args.frames)
    print(r)
