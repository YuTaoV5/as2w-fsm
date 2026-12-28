"""P3 CPU diagnostic for the existing FSM scene. Never connect to a viewer or a device."""

import argparse
import csv
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import mujoco
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import as2w_fsm as A
from anymotion_fsm import POLICY_ID, catalog


def build():
    sim, skills = A.build(SimpleNamespace(root=ROOT, no_auto_glide=False, trick="sit"))
    return sim, A.FSM(sim, skills)


def tick(sim, fsm, cmd=(0.0, 0.0, 0.0)):
    t = sim.data.time
    target = fsm.step(np.array(cmd))
    if getattr(sim, "self_stepped", False):
        sim.self_stepped = False
    else:
        sim.apply(target)
        sim.step()
    assert abs(sim.data.time - t - A.CTRL_DT) < 1e-9, (fsm.name, t, sim.data.time)
    assert np.isfinite(sim.data.qpos).all() and np.isfinite(sim.data.qvel).all()


def trial(idx, warm=50, yaw=0.0, moving=False):
    sim, fsm = build()
    m, d = sim.model, sim.data
    if yaw:
        d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        mujoco.mj_forward(m, d)
    for _ in range(warm):
        tick(sim, fsm)
    if moving:
        for _ in range(80):
            tick(sim, fsm, (0.4, 0, 0))
        assert fsm.name == "FLATWALK"
    p0 = sim.base_pos().copy()
    fsm.request("AM/" + str(idx))
    am = fsm.skills["ANYMOTION"]
    route = am.route.copy()
    original_step = mujoco.mj_step
    # No unobserved writes to position or velocity between physics steps.
    last = [d.qpos.copy(), d.qvel.copy()]

    def checked_step(model, data):
        assert model is m and data is d
        assert np.array_equal(data.qpos, last[0]) and np.array_equal(data.qvel, last[1])
        original_step(model, data)
        last[:] = [data.qpos.copy(), data.qvel.copy()]

    mujoco.mj_step = checked_step
    try:
        for i in range(1500):
            tick(sim, fsm)
            if am.outcome:
                break
    finally:
        mujoco.mj_step = original_step
    assert am.outcome and sim.model is m and sim.data is d
    main = next((r for r in am.results if r["clip"] == am.requested), {})
    ok = am.outcome == "FACTORY_STAND"
    if ok:
        assert [r["clip"] for r in am.results] == route
        assert all(r["full"] for r in am.results)
        for _ in range(50):
            tick(sim, fsm)
            ok &= fsm.name == "FACTORY_STAND" and sim.upright() > 0.98
    exit_ok = bool(ok)
    if moving and ok:
        for _ in range(60):
            tick(sim, fsm, (0.4, 0, 0))
            assert fsm.name == "FLATWALK"
    return dict(
        index=idx,
        clip=am.requested,
        warm=warm,
        yaw=yaw,
        moving=moving,
        route=" ".join(route),
        reached=bool(main),
        strict=main.get("task_success", False),
        exit=am.outcome,
        stand_1s=exit_ok,
        passed=bool(am.passed and exit_ok),
        steps=i + 1,
        up=sim.upright(),
        dx=sim.base_pos()[0] - p0[0],
        dy=sim.base_pos()[1] - p0[1],
        max_env=max((r["pmsm"]["max_pmsm_env"] for r in am.results), default=None),
        segments=json.dumps(am.results, allow_nan=False),
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--start", type=int, default=1)
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--moving", action="store_true")
    ap.add_argument("--sweep", action="store_true")
    args = ap.parse_args()
    print(POLICY_ID, mujoco.__version__, np.__version__, ort.__version__)
    clips = list(catalog(ROOT)["clips"])
    cases = ((i, 50, 0.0, False) for i in range(args.start, 105, args.stride))
    if args.sweep:
        cases = ((i, 50, y, False) for i in range(args.start, 105, args.stride)
                 for y in (0., .3, -.3, .8, -.8, 1.57))
    if args.moving:
        cases = (
            (i, 25 + 25 * j, y, True)
            for i in (100, 94, 103, 82, 70, 54, 7)
            for j, y in enumerate((0.0, 0.3, -0.3, 0.8, -0.8, 1.57))
        )
    with open(args.out, "x", newline="") as f:
        writer = None
        for case in cases:
            row = trial(*case)
            assert row["clip"] == clips[case[0] - 1]
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            f.flush()
