#!/usr/bin/env python3
"""Backflip landing diagnostic: same 500-tick CSV as backflip_diag.csv, with
sweepable landing-hold kd / blend / hold time.

Runs on the P3 MuJoCo FSM:
  /home/robot/venvs/mujoco/bin/python diag_backflip.py --out diag.csv \
      --kd 6 --blend 0.6 --hold 2.5
"""
import argparse
import csv
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import as2w_fsm as F  # noqa: E402

HEADER = (["t", "state", "upright", "x", "y", "z", "vlin", "vang",
           "gx", "gy", "gz"]
          + [f"q{i}" for i in range(16)] + [f"dq{i}" for i in range(16)]
          + [f"tau{i}" for i in range(16)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--kp", type=float, default=200.0)
    ap.add_argument("--kp-start", type=float, default=120.0)
    ap.add_argument("--kp-ramp", type=float, default=0.8)
    ap.add_argument("--kd", type=float, default=6.0)
    ap.add_argument("--wheel-kd", type=float, default=4.0)
    ap.add_argument("--blend", type=float, default=0.6)
    ap.add_argument("--hold", type=float, default=1.2)
    ap.add_argument("--warmup", type=float, default=2.0)
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--model", default="flat/as2w_terrain.xml")
    args = ap.parse_args()

    F.Backflip.HOLD_KP = args.kp
    F.Backflip.HOLD_KP_START = args.kp_start
    F.Backflip.HOLD_KP_RAMP_S = args.kp_ramp
    F.Backflip.HOLD_KD = args.kd
    F.Backflip.HOLD_WHEEL_KD = args.wheel_kd
    F.Backflip.BLEND_S = args.blend
    F.Backflip.HOLD_S = args.hold

    ns = SimpleNamespace(root=str(HERE), no_auto_glide=False, trick="sit",
                         model=args.model)
    sim, skills = F.build(ns)
    fsm = F.FSM(sim, skills, "FACTORY_STAND")
    cmd = np.zeros(3)

    # warm up on the official stand, exactly like the original diag run
    fsm.switch("FACTORY_STAND")
    for _ in range(int(round(args.warmup / F.CTRL_DT))):
        sim.apply(fsm.step(cmd))
        sim.step()

    fsm.switch("BACKFLIP")
    rows = 0
    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        for _ in range(int(round(args.duration / F.CTRL_DT))):
            sim.apply(fsm.step(cmd))
            sim.step()
            t = float(sim.data.time)
            p = sim.base_pos()
            q = sim.q16()
            dq = sim.dq16()
            tau = sim.display_torque()
            g = sim.gravity_b()
            vlin = float(np.linalg.norm(sim.data.qvel[0:3]))
            vang = float(np.linalg.norm(sim.data.qvel[3:6]))
            w.writerow([round(t, 3), fsm.name, round(float(sim.upright()), 4),
                        round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4),
                        round(vlin, 4), round(vang, 4),
                        round(float(g[0]), 4), round(float(g[1]), 4), round(float(g[2]), 4)]
                       + [round(float(x), 4) for x in q]
                       + [round(float(x), 4) for x in dq]
                       + [round(float(x), 3) for x in tau])
            rows += 1
    print(f"{args.out}: {rows} rows, kp={args.kp_start}->{args.kp} kd={args.kd} blend={args.blend} hold={args.hold}")


if __name__ == "__main__":
    main()
