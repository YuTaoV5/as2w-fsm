"""SIM_ONLY. Verify H3D controller isolation, pad handoff and shared-world routes."""
import json
from pathlib import Path
import sys

import numpy as np

from check_motion_catalog import UnifiedFSM, physics
from h3d_pilot import H3D, POLICY_ID
from unified_fsm import lane_top


def check_controls(f):
    m, d, ctl = f.sim.model, f.sim.data, f.h3d.ctl
    baseline = physics(m)
    assert f.model == "him_p9500_d05"
    assert f.handle_pad_action("w3_toggle") and f.model == "him_d04_pp5"
    arrays = ("actuator_gainprm", "actuator_biasprm", "actuator_ctrllimited",
              "actuator_ctrlrange", "actuator_forcelimited", "actuator_forcerange")
    pp5 = {k: getattr(m, k).copy() for k in arrays}
    assert f.handle_pad_action("w3_toggle") and f.model == H3D
    assert not m.actuator_ctrllimited.any() and m.actuator_forcelimited.all()
    assert ctl.wheel_mode == "motor" and ctl.sampling == "replay45"
    assert ctl.model is m and ctl._data is d and ctl.ticks == 0
    q = d.qpos[ctl.qadr[:12]].copy()
    for _ in range(80):
        f.step((0., 0., 0.))
        if ctl.ticks == 1:
            for term in ctl.history.values():
                assert np.all(term == term[0])
            np.testing.assert_allclose(ctl.history["joint_pos_rel"][0], q - ctl.default[:12], atol=1e-7)
    assert ctl.braked and ctl.observation.shape == (1, 560)
    t = f.step((.48, 0., 0.))
    assert t["policy_id"] == POLICY_ID and not ctl.braked
    np.testing.assert_allclose(d.ctrl[ctl.act[:12]], ctl.default[:12] + .25*ctl.last_action[:12])
    np.testing.assert_allclose(ctl.wheel_target, 8*ctl.last_action[12:])
    assert np.max(np.abs(d.ctrl[ctl.act[12:]])) <= 15
    np.testing.assert_allclose(d.actuator_force[ctl.act[12:]], d.ctrl[ctl.act[12:]], atol=1e-7)
    assert f.handle_pad_action("weight_prev") and f.model == "him_d04_pp5"
    for name, val in pp5.items():
        np.testing.assert_array_equal(getattr(m, name), val)
    assert f.handle_key("]") and f.model == H3D and ctl.ticks == 0
    assert not ctl.braked and not ctl.last_action.any() and not ctl.observation.any()
    for _ in range(50):
        f.step((.48, 0., 0.))
    f.start_motion(100)
    assert f.h3d.saved is None
    for _ in range(800):
        f.step()
        if f.state != "ANYMOTION":
            break
    assert f.motion.passed and f.post_motion_gains == H3D and f.model == H3D
    assert f.step((0., .3, 0.))["cmd"][1] == .3 and ctl.ticks == 1
    assert f.handle_pad_action("lane_next") and f.lane == "lab" and f.state == "READY"
    assert f.model == H3D and f.h3d.saved is None
    assert f.step((.5, 0., 0.))["policy_id"] == POLICY_ID and ctl.ticks == 1
    f.handle_pad_action("passive")
    assert f.state == "PASSIVE" and f.h3d.saved is None
    assert f.sim.model is m and f.sim.data is d and physics(m) == baseline
    print("PASS H3D input history, motor torque, brake, PP5 restore, jump, lane and Select")


def route(f, lane, seed):
    # Diagnostic only. Route geometry is used by this test, never by the pilot.
    yaw = 0. if seed == 0 else float(np.random.default_rng(seed).uniform(-2., 2.))
    f.reset_lane(lane, yaw_deg=yaw, quiet=True)
    f.request("FLATWALK")
    assert f.model == H3D and f.h3d.ctl.ticks == 0
    start = f.sim.root_xyz().copy()
    top = lane_top(lane)
    ok = False
    for i in range(650 if top else 200):
        t = f.step((.48, 0., 0.))
        if t["state"] != "F160WALK":
            break
        assert t["policy_id"] == POLICY_ID and np.isfinite(f.sim.data.qpos).all()
        x, y, z = f.sim.root_xyz()
        if top:
            ok = bool(top["x_min"]+.25 <= x <= top["ramp_x"]-.2
                      and abs(y-top["yc"]) < top["half"]-.2 and z > top["top_h"]+.3)
            if ok:
                break
        else:
            ok = bool(i == 199 and x-start[0] > 1.5)
    return dict(lane=lane, seed=seed, yaw=yaw, reached=ok, ticks=i+1, end=t["state"],
                xyz=f.sim.root_xyz().tolist(), guard=t["state"] != "F160WALK")


def main():
    f = UnifiedFSM(lane="flat")
    check_controls(f)
    rows = []
    for lane in ("flat", "lab", "wide", "long", "flightB", "flightC"):
        cases = [route(f, lane, s) for s in (0, 101, 102, 103, 104, 105, 106)]
        rows.extend(cases)
        print("ROUTE", lane, "nominal", cases[0]["reached"], "yaw", sum(r["reached"] for r in cases[1:]),
              "/6", "guards", sum(r["guard"] for r in cases), flush=True)
    if len(sys.argv) == 2:
        Path(sys.argv[1]).write_text(json.dumps(dict(policy_id=POLICY_ID, rows=rows), indent=2, allow_nan=False))
    assert rows[0]["reached"] and rows[7]["reached"]


if __name__ == "__main__":
    main()
