"""Experiment: would the FSM's own skills still work under the AnyMotion (mjlab) env config?

Two env configs on the SAME FSM robot model (flat/as2w_scene_any.xml, our robot; official
AnyMotion robot parked & contacts off):
  fsm      : dt 1.25 ms Euler / iters 100 / ls 50; ground mu 0.62; solref (0.007,1)
  mjlab    : dt 5 ms implicitfast / iters 10 / ls 20; ground mu 1.0; solref (0.02,1)
Scenarios: flat walk, backflip, sideflip, lab stairs climb.
"""
import sys
import numpy as np

sys.path.insert(0, "/home/robot/as2w_fsm")
import mujoco  # noqa: E402
import as2w_fsm as A  # noqa: E402

ROOT = "/home/robot/as2w_fsm"
SCENE = "flat/as2w_scene_any.xml"


class Args:
    pass


def mkargs():
    a = Args()
    a.root = ROOT
    a.model = SCENE
    a.no_auto_glide = False
    a.trick = "sit"
    a.flat_policy = "v449"
    a.no_heading_assist = False
    a.heading_assist = False
    a.no_lateral_feedback = False
    a.no_stair_assist = False
    a.no_input_filter = False
    a.gamepad_dev = ""
    a.no_gamepad = True
    a.log = ""
    return a


def run(env, start, yaw, cmd, script):
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    m, d = sim.model, sim.data
    if env == "mjlab":
        m.opt.timestep = 0.005
        m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        m.opt.iterations = 10
        m.opt.ls_iterations = 20
        m.opt.tolerance = 1e-8
        sim.decim = 4
        m.geom_friction[int(m.geom("ground").id), 0] = 1.0
        for gi, old in getattr(sim, "solref_changed", []):
            m.geom_solref[gi] = old
    d.qpos[:3] = [start[0], start[1], 0.45]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)
    up_min, zmax = 1.0, 0.0
    states = []
    for name, dur in script:
        fsm.request(name)
        for _ in range(int(round(dur / A.CTRL_DT))):
            out = fsm.step(cmd)
            if getattr(sim, "self_stepped", False):
                sim.self_stepped = False
            else:
                sim.apply(out)
                sim.step()
            up_min = min(up_min, float(sim.upright()))
            zmax = max(zmax, float(sim.base_pos()[2]))
    return dict(state=fsm.name, pos=sim.base_pos().round(3).tolist(), upright=round(float(sim.upright()), 3),
                up_min=round(up_min, 3), zmax=round(zmax, 3))


def main():
    cmd1 = np.array([1.0, 0.0, 0.0])
    cmd0 = np.zeros(3)
    cases = [
        ("flat walk 2.0s", (0.0, 0.0), 0.0, cmd1, [("FACTORY_STAND", 0.4), ("FLATWALK", 2.0)]),
        ("backflip", (6.0, -8.0), 0.0, cmd0, [("FACTORY_STAND", 0.4), ("BACKFLIP", 3.6)]),
        ("sideflip", (6.0, -8.0), 0.0, cmd0, [("FACTORY_STAND", 0.4), ("SIDEFLIP", 3.6)]),
        ("lab stairs 11s", (0.0, -3.0), 0.0, cmd1, [("FACTORY_STAND", 0.4), ("FLATWALK", 11.0)]),
    ]
    print(f"{'scenario':<16} {'env':<6} {'state':<14} {'pos':<26} {'up':>5} {'up_min':>6} {'zmax':>5}")
    for tag, start, yaw, cmd, script in cases:
        for env in ("fsm", "mjlab"):
            r = run(env, start, yaw, cmd, script)
            print(f"{tag:<16} {env:<6} {r['state']:<14} {str(r['pos']):<26} {r['upright']:>5} {r['up_min']:>6} {r['zmax']:>5}", flush=True)


if __name__ == "__main__":
    main()
