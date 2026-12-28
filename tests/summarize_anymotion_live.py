"""Validate the sweep and report per-clip results. No extra filtering of failed trials."""

import csv
import json
import math
from pathlib import Path
import sys

out = Path(sys.argv[1])


def load(name):
    with (out / name).open() as f:
        return list(csv.DictReader(f))


native = load("native.csv")
assert len(native) == 104 and len(set(r["clip"] for r in native)) == 104
angles = (0.0, 0.3, -0.3, 0.8, -0.8, 1.57)


def check(rows, ids, moving):
    keys = {(int(r["index"]), float(r["yaw"])) for r in rows}
    assert len(keys) == len(rows) and keys == {(i, y) for i in ids for y in angles}
    for r in rows:
        assert r["moving"] == str(moving)
        assert int(r["warm"]) == (25 + 25 * angles.index(float(r["yaw"])) if moving else 50)
        assert r["clip"] == native[int(r["index"]) - 1]["clip"]
        seg = json.loads(r["segments"])
        assert seg and all(math.isfinite(s["env_peak"]) for s in seg)
        assert [s["clip"] for s in seg] == r["route"].split()[: len(seg)]
        main = next((s for s in seg if s["clip"] == r["clip"]), {})
        assert r["strict"] == str(main.get("task_success", False))
        r["peak"] = max(s["env_peak"] for s in seg)
        passed = (
            r["stand_1s"] == "True"
            and r["strict"] == "True"
            and len(seg) == len(r["route"].split())
            and all(
                s["task_success"]
                and s["pmsm"]["pct_env_over_1"] == 0
                and s["pmsm"]["max_pmsm_env"] <= 1.0
                for s in seg
            )
        )
        assert r["passed"] == str(passed)
    return rows


def counts(rows):
    return dict(
        n=len(rows),
        **{k: sum(r[k] == "True" for r in rows) for k in ("reached", "strict", "stand_1s", "passed")},
        peak=max(r["peak"] for r in rows),
        over_1_plus_1e_12=sum(r["peak"] > 1 + 1e-12 for r in rows),
    )


rows = check([r for i in range(1, 7) for r in load(f"part{i}.csv")], range(1, 105), False)
moving = check(load("moving.csv"), (100, 94, 103, 82, 70, 54, 7), True)
summary = []
for n in native:
    group = [r for r in rows if r["clip"] == n["clip"]]
    z = next(r for r in group if float(r["yaw"]) == 0.0)
    summary.append(
        dict(
            index=n["index"],
            clip=n["clip"],
            family=n["family"],
            native_strict=n["task_success"],
            strict_yaw0=z["strict"],
            stand_yaw0=z["stand_1s"],
            passed_yaw0=z["passed"],
            **counts(group),
            failed_yaws=" ".join(r["yaw"] for r in group if r["passed"] == "False"),
        )
    )
with (out / "skills.csv").open("w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(summary[0]))
    w.writeheader()
    w.writerows(summary)
print("native", sum(n["task_success"] == "True" for n in native))
print("nominal", counts([r for r in rows if float(r["yaw"]) == 0.0]))
print("all", counts(rows))
print("all six", {k: sum(s[k] == 6 for s in summary) for k in ("strict", "stand_1s", "passed")})
print("moving", counts(moving))
for s in summary:
    if s["passed"] < 6:
        print(s["index"], s["clip"], s["strict"], s["stand_1s"], s["passed"], s["peak"])
