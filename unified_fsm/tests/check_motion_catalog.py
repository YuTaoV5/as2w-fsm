"""SIM_ONLY deterministic replay of every release entry on one F160 world."""
import argparse
import json
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from unified_fsm import DEFAULT_MODEL, H3D, H3D_ID, UnifiedFSM
from anymotion_single import catalog, POLICY_ID


def physics(m):
    o = m.opt
    return (o.timestep, o.integrator, o.solver, o.cone, o.impratio, o.iterations,
            o.ls_iterations, o.tolerance, o.gravity.tobytes(), m.body_mass.tobytes(),
            m.body_inertia.tobytes(), m.dof_frictionloss.tobytes(), m.dof_armature.tobytes(),
            m.geom_friction.tobytes(), m.geom_solref.tobytes(), m.geom_solimp.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--h3d", action="store_true", help="Check the main H3D delivery and resume command")
    args = parser.parse_args()
    model = H3D if args.h3d else DEFAULT_MODEL
    f = UnifiedFSM(lane="flat", model=model)
    sim = f.sim
    m, d = sim.model, sim.data
    initial = physics(m)
    results = []
    for i, name in enumerate(catalog()["clips"], 1):
        f.reset_lane("flat", quiet=True)
        f.start_motion(i)
        start = d.qpos.copy()
        n = 0
        while f.state == "ANYMOTION":
            f.step()
            n += 1
            assert n < 10000 and np.isfinite(d.qpos).all()
            assert f.sim.model is m and f.sim.data is d
            assert abs(d.time - .02 * n) < 1e-7
        assert physics(m) == initial
        am = f.motion
        assert am.requested == name
        results.append(dict(id=i, clip=name, passed=bool(am.passed), state=f.state, ticks=n,
                            displacement=(d.qpos[:3] - start[:3]).tolist(), metrics=am.results))
        if args.h3d:
            if am.passed:
                assert f.model == H3D and f.post_motion_gains == H3D
                assert f.step((.48, 0., 0.))["policy_id"] == H3D_ID
                assert f.h3d.ctl.ticks == 1
            else:
                assert f.state in ("FACTORY_STAND", "PASSIVE")
    print("CATALOG", len(results), "PASS", sum(x["passed"] for x in results))
    print(json.dumps(dict(policy_id=POLICY_ID, model=model, lane="flat", clips=results), allow_nan=False))


if __name__ == "__main__":
    main()
