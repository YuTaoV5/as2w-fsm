"""A/B test: side-flip tape + 200/4 landing hold (controller-side fix).

Run on P3:
  /home/robot/venvs/mujoco/bin/python test_sideflip_hold.py --hold 0.6
"""
import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import as2w_fsm as A  # noqa: E402
import collect_sideflip_fail as C  # noqa: E402


class SideFlipHold(A.SideFlip):
    HOLD_S = 0.6
    HOLD_START = 119
    KP, KD, WKD = 200.0, 4.0, 2.0
    HOLD_EXTRA = 0.2
    GATE = True

    def enter(self):
        super().enter()
        self.hold_t = 0.0
        self._holding = False
        self._hold_from = None

    def step(self, cmd):
        if self.frame < self.HOLD_START:
            return super().step(cmd)
        if not self._holding:
            self._holding = True
            self._hold_from = self.sim.q16()[:12].copy()
            self.sim.set_gains(np.array([self.KP] * 12 + [0.0] * 4),
                               np.array([self.KD] * 12 + [self.WKD] * 4))
        self.hold_t += A.CTRL_DT
        u = min(1.0, self.hold_t / max(self.HOLD_S, 1e-3))
        s = u * u * (3.0 - 2.0 * u)
        tgt = A.STAND.copy()
        tgt[:12] = self._hold_from + s * (A.STAND[:12] - self._hold_from)
        tgt[12:] = 0.0
        return tgt

    def auto_next(self):
        if self.hold_t <= self.HOLD_S + self.HOLD_EXTRA:
            return None
        if not self.GATE:
            return "FACTORY_STAND"
        up = float(self.sim.upright())
        z = float(self.sim.base_pos()[2])
        om = float(np.linalg.norm(self.sim.data.qvel[3:6]))
        return "FACTORY_STAND" if (up > 0.93 and z > 0.30 and om < 1.0) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hold", type=float, default=0.6)
    ap.add_argument("--start", type=int, default=119)
    ap.add_argument("--kp", type=float, default=200.0)
    ap.add_argument("--kd", type=float, default=4.0)
    ap.add_argument("--wkd", type=float, default=2.0)
    ap.add_argument("--n", type=int, default=10)
    args = ap.parse_args()
    SideFlipHold.HOLD_S = args.hold
    SideFlipHold.HOLD_START = args.start
    SideFlipHold.KP, SideFlipHold.KD, SideFlipHold.WKD = args.kp, args.kd, args.wkd
    A.SideFlip = SideFlipHold
    n_ok = 0
    for i in range(args.n):
        rows, arr, states = C.run_trial(2934 + i, jitter=0.008 if i else 0.0)
        m = C.metrics(arr, states)
        n_ok += int(m["final_state"] == "FACTORY_STAND")
        print(i, {k: m[k] for k in ("min_up", "tape_end_up", "hold_min_up",
                                    "q_limit_excess", "peak_speed_ratio", "final_state")},
              flush=True)
    print("start", args.start, "hold", args.hold, "kp", args.kp, "kd", args.kd, "stand_final", n_ok, "/", args.n)


if __name__ == "__main__":
    main()
