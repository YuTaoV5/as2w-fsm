"""Misc checks on the unified official model: AnyMotion pose restore, STUNT 11, TRICKS."""
import sys
import numpy as np

sys.path.insert(0, "/home/robot/as2w_fsm")
import mujoco  # noqa: E402
import as2w_fsm as A  # noqa: E402

ROOT = "/home/robot/as2w_fsm"; SCENE = "flat/as2w_scene_official.xml"


class Args:
    pass


def mkargs(trick="sit"):
    a = Args()
    a.root = ROOT; a.model = SCENE; a.no_auto_glide = False; a.trick = trick; a.flat_policy = "v449"
    a.no_heading_assist = False; a.heading_assist = False; a.no_lateral_feedback = False
    a.no_stair_assist = False; a.no_input_filter = False; a.gamepad_dev = ""; a.no_gamepad = True; a.log = ""
    return a


def step_fsm(sim, fsm, cmd, anyw=None):
    if anyw is not None and anyw.active:
        return anyw.tick()
    out = fsm.step(cmd)
    if getattr(sim, "self_stepped", False):
        sim.self_stepped = False
    else:
        sim.apply(out); sim.step()
    return None


def anymotion_flow():
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    anyw = A.AnyMotionWorld(ROOT, sim, fsm)
    d = sim.data
    d.qpos[:3] = [6.0, -8.0, 0.45]; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0
    mujoco.mj_forward(sim.model, d)
    cmd = np.zeros(3)
    for _ in range(25):
        step_fsm(sim, fsm, cmd)
    fsm.request("FLATWALK")
    cmd = np.array([0.8, 0.0, 0.0])
    for _ in range(50):
        step_fsm(sim, fsm, cmd)
    pre_pos = sim.base_pos().copy(); pre_quat = d.qpos[3:7].copy(); pre_q = sim.q16().copy()
    print("walk before AnyMotion: state", fsm.name, "pos", pre_pos.round(3).tolist())
    anyw.suppress_move = True
    anyw.request(100); anyw.request(2)
    ticks = 0
    while anyw.busy():
        ticks += 1
        assert ticks < 4000
        if anyw.active:
            anyw.tick()
        else:
            anyw.poll(np.zeros(3))
            if not anyw.active:
                step_fsm(sim, fsm, np.zeros(3))
    anyw.suppress_move = False
    pos_after = sim.base_pos().copy()
    print("after AnyMotion (2 clips): state", fsm.name, "pos", pos_after.round(3).tolist(),
          "| pose restored:", bool(np.allclose(pos_after, pre_pos, atol=1e-9) and np.allclose(d.qpos[3:7], pre_quat, atol=1e-9)
                                   and np.allclose(sim.q16(), pre_q, atol=1e-9)),
          "| results", [r["clip"] + ":" + str(r["strict"]) for r in anyw.results])
    # walk again
    for _ in range(60):
        step_fsm(sim, fsm, cmd)
    print("walk after AnyMotion: state", fsm.name, "pos", sim.base_pos().round(3).tolist(), "up", round(float(sim.upright()), 3))


def run_short(state, dur=3.0, start=(6.0, -8.0), trick=None):
    sim, skills = A.build(mkargs() if trick is None else mkargs(trick))
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    d = sim.data
    d.qpos[:3] = [start[0], start[1], 0.45]; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0
    mujoco.mj_forward(sim.model, d)
    cmd0 = np.zeros(3)
    for _ in range(20):
        step_fsm(sim, fsm, cmd0)
    fsm.request(state)
    up_min = 1.0
    for _ in range(int(round(dur / A.CTRL_DT))):
        step_fsm(sim, fsm, cmd0)
        up_min = min(up_min, float(sim.upright()))
    return fsm.name, float(sim.upright()), float(sim.base_pos()[2]), up_min


def main():
    anymotion_flow()
    print("--- STUNT 1..11 ---")
    for i in range(1, 12):
        key = "STUNT" if i == 1 else f"STUNT{i}"
        st, up, z, upmin = run_short(key, 3.2)
        print(f"  {key:<7} end={st:<13} up={up:.3f} z={z:.3f} up_min={upmin:.3f}")
    print("--- TRICKS ---")
    for tr in ("sit", "shake", "twist", "jump"):
        st, up, z, upmin = run_short("TRICKS", 3.0, trick=tr)
        print(f"  trick {tr:<6} end={st:<13} up={up:.3f} z={z:.3f} up_min={upmin:.3f}")


if __name__ == "__main__":
    main()
