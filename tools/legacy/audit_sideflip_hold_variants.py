"""A/B the two side-flip landing-hold designs on the same m500 actor (MuJoCo, P3).

variants:
  b   = current as2w_fsm.py: frame 104 -> hard 200/4, 1.0 s blend to STAND, gated
  a1  = 2026-12-09 design: frame 70 -> CATCH 0.2 s at 55/2 -> RISE 0.6 s (55->120->200)
        -> HOLD 1.0 s at 200/6, then gated handoff
  a2  = same as a1 but hand off unconditionally after HOLD (design as written)

Usage (cwd /home/robot/as2w_fsm):
  /home/robot/venvs/mujoco/bin/python audit_sideflip_hold_variants.py --variant a1 --seeds 2950:2970 --csv a1.csv
"""

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import as2w_fsm as A  # noqa: E402
import collect_sideflip_fail as C  # noqa: E402


class Hold70(A.SideFlip):
    TRIGGER = 70
    CATCH_S, RISE_S, HOLD_S = 0.20, 0.60, 1.00
    KP0, KD0 = 55.0, 2.0
    KP_MID, KP1 = 120.0, 200.0
    KD1 = 6.0
    RATE = 8.0
    GATE = True

    def enter(self):
        super().enter()
        self.phase = "WAIT"
        self.pt = 0.0
        self.q_catch = None
        self.prev = None
        self.handoff_t = None

    def _hold_target(self, kp, kd, tgt):
        self.sim.set_gains(np.array([kp] * 12 + [0.0] * 4),
                           np.array([kd] * 12 + [2.0] * 4))
        tgt = np.asarray(tgt, float).copy()
        tgt[12:] = 0.0
        if self.prev is not None:
            lim = self.RATE * A.CTRL_DT
            tgt[:12] = np.clip(tgt[:12], self.prev[:12] - lim, self.prev[:12] + lim)
        self.prev = tgt.copy()
        return tgt

    def step(self, cmd):
        up = float(self.sim.upright())
        z = float(self.sim.base_pos()[2])
        if self.phase == "WAIT":
            if not (self.frame >= self.TRIGGER and up >= 0.90 and z <= 0.50):
                return super().step(cmd)
            self.t += A.CTRL_DT
            self.phase = "CATCH"
            self.pt = 0.0
            self.q_catch = self.sim.q16()[:12].copy()
            self.prev = np.concatenate([self.q_catch, np.zeros(4)])
            self.frame += 1
            return self._hold_target(self.KP0, self.KD0, self.prev)

        self.t += A.CTRL_DT
        self.pt += A.CTRL_DT
        if up < 0.85 or z < 0.20:
            self.phase = "ABORT"
            self.frame += 1
            return self.sim.q16()
        if self.phase == "CATCH":
            if self.pt >= self.CATCH_S:
                self.phase = "RISE"
                self.pt = 0.0
            else:
                self.frame += 1
                return self._hold_target(self.KP0, self.KD0, self.prev)
        if self.phase == "RISE":
            u = min(1.0, self.pt / self.RISE_S)
            s = u * u * (3.0 - 2.0 * u)
            kp = self.KP0 + (self.KP_MID - self.KP0) * min(1.0, u / 0.5) if u < 0.5 \
                else self.KP_MID + (self.KP1 - self.KP_MID) * min(1.0, (u - 0.5) / 0.5)
            kd = self.KD0 + (self.KD1 - self.KD0) * u
            tgt = self.prev.copy()
            tgt[:12] = self.q_catch + s * (A.STAND[:12] - self.q_catch)
            out = self._hold_target(kp, kd, tgt)
            if u >= 1.0:
                self.phase = "HOLD"
                self.pt = 0.0
                self.prev = np.concatenate([A.STAND[:12], np.zeros(4)])
            self.frame += 1
            return out
        # HOLD / ABORT
        self.frame += 1
        return self._hold_target(self.KP1, self.KD1, self.prev)

    def auto_next(self):
        if self.phase == "ABORT":
            return "PASSIVE"
        if self.phase != "HOLD" or self.pt < self.HOLD_S:
            return None
        if not self.GATE:
            self.handoff_t = self.t
            return "FACTORY_STAND"
        up = float(self.sim.upright())
        z = float(self.sim.base_pos()[2])
        om = float(np.linalg.norm(self.sim.data.qvel[3:6]))
        if up > 0.93 and z > 0.30 and om < 1.0:
            self.handoff_t = self.t
            return "FACTORY_STAND"
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", choices=("b", "a1", "a2"), default="a1")
    ap.add_argument("--seeds", default="2950:2970")
    ap.add_argument("--jitter", type=float, default=0.008)
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    lo, hi = (int(x) for x in a.seeds.split(":"))
    if a.variant == "a1":
        Hold70.GATE = True
        A.SideFlip = Hold70
    elif a.variant == "a2":
        Hold70.GATE = False
        A.SideFlip = Hold70
    ok, rows = 0, []
    for seed in range(lo, hi):
        sim_holder = {}
        _, arr, states = C.run_trial(seed, jitter=a.jitter, n_ticks=400)
        m = C.metrics(arr, states)
        ok += int(m["final_state"] == "FACTORY_STAND")
        # time of first FACTORY_STAND
        ht = None
        for i in range(1, len(states)):
            if states[i] == "FACTORY_STAND" and states[i - 1] != "FACTORY_STAND":
                ht = round(float(arr[i, 0]), 2)
                break
        row = (seed, m["final_state"], round(m["final_up"], 3), round(m["min_up"], 3),
               round(m["q_limit_excess"], 4), round(m["hold_min_up"], 3),
               ht if ht is not None else -1, round(float(m["peak_speed_ratio"]), 3))
        rows.append(row)
        print("%d %-13s final_up=%.3f min_up=%.3f qexc=%.4f hold_min=%.3f handoff=%s peak=%.3f"
              % (row[0], row[1], row[2], row[3], row[4], row[5], row[6], row[7]), flush=True)
    print("VARIANT=%s FACTORY_STAND %d/%d" % (a.variant, ok, len(rows)), flush=True)
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["seed", "final_state", "final_up", "min_up", "q_limit_excess",
                        "hold_min_up", "handoff_t", "peak_speed_ratio"])
            w.writerows(rows)


if __name__ == "__main__":
    main()
