"""Held-out A/B for the side-flip (SF500) landing hold, MuJoCo, P3.

fixed   = current as2w_fsm.py (frame 104 -> 200/4 + stance-gated hold)
pre-fix = as2w_fsm.py.bak-sideflip-fix-20261209 (55/2 tape hold, 0.6 s, no gate)

Usage (cwd /home/robot/as2w_fsm):
  /home/robot/venvs/mujoco/bin/python audit_sideflip_holdout.py --seeds 2950:2970
  /home/robot/venvs/mujoco/bin/python audit_sideflip_holdout.py --pre --seeds 2950:2960
"""

import argparse
import csv
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import collect_sideflip_fail as C  # noqa: E402


def load(pre):
    if not pre:
        import as2w_fsm as A
        return A
    bak = HERE / "as2w_fsm.py.bak-sideflip-fix-20261209"
    if not bak.exists():
        raise SystemExit("missing pre-fix module: %s" % bak)
    dst = Path("/tmp/as2w_fsm_pre.py")
    shutil.copy(bak, dst)
    sys.path.insert(0, "/tmp")
    import as2w_fsm_pre as A
    return A


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pre", action="store_true")
    ap.add_argument("--seeds", default="2950:2970", help="lo:hi")
    ap.add_argument("--jitter", type=float, default=0.008)
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    lo, hi = (int(x) for x in a.seeds.split(":"))
    A = load(a.pre)
    C.A = A
    ok, rows = 0, []
    for seed in range(lo, hi):
        _, arr, states = C.run_trial(seed, jitter=a.jitter, n_ticks=400)
        m = C.metrics(arr, states)
        ok += int(m["final_state"] == "FACTORY_STAND")
        row = (seed, m["final_state"], float(arr[-1, 1]), m["min_up"],
               m["q_limit_excess"], m["hold_min_up"])
        rows.append(row)
        print("%d %s final_up=%.3f min_up=%.3f qexc=%.4f hold_min=%.3f" % row, flush=True)
    print("MODE=%s FACTORY_STAND %d/%d" % ("pre-fix" if a.pre else "fixed", ok, len(rows)))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["seed", "final_state", "final_up", "min_up",
                        "q_limit_excess", "hold_min_up"])
            w.writerows(rows)


if __name__ == "__main__":
    main()
