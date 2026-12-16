"""In-world AnyMotion tests (need MuJoCo; run on P3 / the robot sim box).

    cd <repo-root> && python tests/test_anymotion_world.py

Checks:
  1. flat/as2w_scene_any.xml (world + official AnyMotion robot) leaves our robot's FSM
     behaviour unchanged vs flat/as2w_scene.xml (flat walk / backflip);
  2. AnyMotion clips run INSIDE the FSM world/viewer model: strict results, our robot
     keeps standing, options/friction/contacts restored, official robot parked;
  3. queue + loop ordering and abort/cleanup (long-horizon repeated invocation).
"""
import sys
import time

import numpy as np

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))

import mujoco  # noqa: E402
import as2w_fsm as A  # noqa: E402

ROOT = "."
SCENE = "flat/as2w_scene_any.xml"
SCENE_OLD = "flat/as2w_scene.xml"


class Args:
    pass


def mkargs(model):
    a = Args()
    a.root = ROOT
    a.model = model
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


def run_our(model, start, yaw, cmd, script):
    sim, skills = A.build(mkargs(model))
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    d = sim.data
    d.qpos[:3] = [start[0], start[1], 0.45]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)
    rec = []
    for name, dur in script:
        fsm.request(name)
        for _ in range(int(round(dur / A.CTRL_DT))):
            out = fsm.step(cmd)
            if getattr(sim, "self_stepped", False):
                sim.self_stepped = False
            else:
                sim.apply(out)
                sim.step()
            rec.append((fsm.name, sim.base_pos().copy(), sim.q16().copy(), float(sim.upright())))
    return rec


def test_model_equivalence():
    # our robot alone should behave the same in the combined map (official robot parked,
    # contacts off) as in the single-robot map
    for tag, start, cmd, script, tol in [
        ("walk", (6.0, -8.0), np.array([0.8, 0.0, 0.0]),
         [("FACTORY_STAND", 0.4), ("FLATWALK", 1.5)], 1e-5),
        ("backflip", (6.0, -8.0), np.zeros(3),
         [("FACTORY_STAND", 0.4), ("BACKFLIP", 3.5)], 1e-6),
    ]:
        ra = run_our(SCENE_OLD, start, 0.0, cmd, script)
        rb = run_our(SCENE, start, 0.0, cmd, script)
        assert len(ra) == len(rb), (tag, len(ra), len(rb))
        assert all(ra[i][0] == rb[i][0] for i in range(len(ra))), tag
        dp = max(float(np.abs(ra[i][1] - rb[i][1]).max()) for i in range(len(ra)))
        dq = max(float(np.abs(ra[i][2] - rb[i][2]).max()) for i in range(len(ra)))
        print(f"model equivalence: {tag}: states equal, max|dpos|={dp:.2e} max|dq|={dq:.2e} (tol {tol:g})")
        assert dp < tol and dq < 1e-3, (tag, dp, dq)
    print("model equivalence OK")


def make_world():
    sim, skills = A.build(mkargs(SCENE))
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    anyw = A.AnyMotionWorld(ROOT, sim, fsm)
    assert anyw.ready, anyw.error
    return sim, fsm, anyw


def run_ticks(sim, fsm, anyw, max_ticks=4000):
    """Steady loop: same as the headless ANYMOTION handling (no viewer)."""
    ticks = 0
    while anyw.busy():
        ticks += 1
        assert ticks < max_ticks, "stuck"
        if anyw.active:
            anyw.tick()
            continue
        anyw.poll(np.zeros(3))
        if anyw.active:
            continue
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()


def opts(m):
    return (m.opt.timestep, m.opt.integrator, m.opt.iterations, m.opt.ls_iterations, m.opt.tolerance)


def test_inworld_clips_and_cleanup():
    sim, fsm, anyw = make_world()
    m = sim.model
    o0 = opts(m)
    mu0 = float(m.geom_friction[int(m.geom("ground").id), 0])
    assert abs(mu0 - 0.62) < 1e-9, mu0
    g = anyw._ground
    up_min = 1.0
    for idx, name in ((100, "Q2Q_jump"), (2, "F2F_back360")):
        anyw.request(idx)
        anyw.suppress_move = True
        ticks = 0
        while anyw.busy():
            ticks += 1
            assert ticks < 4000
            if anyw.active:
                anyw.tick()
                up_min = min(up_min, float(sim.upright()))
            else:
                anyw.poll(np.zeros(3))
                if not anyw.active:
                    out = fsm.step(np.zeros(3))
                    sim.apply(out)
                    sim.step()
        anyw.suppress_move = False
        last = anyw.results[-1]
        assert last["clip"] == name and last["full"] and last["strict"], last
        print(f"in-world clip #{idx} {name}: full/strict OK, drot={last['drot']} env={last['env']}, our robot upright_min so far {up_min:.4f}")
    assert up_min > 0.95, up_min
    # state restored after the session: options, ground friction, official robot parked & off
    assert opts(m) == o0, (opts(m), o0)
    assert abs(float(m.geom_friction[g, 0]) - 0.62) < 1e-9
    assert not anyw.active and not anyw.queue
    assert m.geom_contype[sim.official_geoms].max() == 0
    assert abs(float(sim.data.qpos[anyw.player.rq]) - 40.0) < 1e-6
    assert fsm.name == "FACTORY_STAND"
    print("cleanup OK (options/friction restored, official robot parked/off, FSM in FACTORY_STAND)")


def test_queue_and_loop_order():
    sim, fsm, anyw = make_world()
    anyw.toggle_loop()               # loop ON -> queue [last or cursor (2)]
    assert anyw.loop and anyw.queue == [2], anyw.queue
    anyw.request(100)                # queue [2, 100]
    assert anyw.queue == [2, 100], anyw.queue
    seq = []
    ticks = 0
    while len(seq) < 4:
        ticks += 1
        assert ticks < 6000
        if anyw.active:
            n_before = len(anyw.results)
            anyw.tick()
            if len(anyw.results) > n_before:
                seq.append(anyw.results[-1]["clip"])
            continue
        anyw.poll(np.zeros(3))
        if anyw.active:
            continue
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()
    # loop keeps appending the finished clip to the tail: 2, 100, 2, 100 ...
    assert seq == ["F2F_back360", "Q2Q_jump", "F2F_back360", "Q2Q_jump"], seq
    assert anyw.active and anyw.loop
    anyw.abort(clear=True, reason="test")
    assert not anyw.active and not anyw.queue and not anyw.loop
    assert fsm.name == "FACTORY_STAND"
    print("queue+loop order OK:", seq, "| abort cleared queue/loop")


if __name__ == "__main__":
    test_model_equivalence()
    test_inworld_clips_and_cleanup()
    test_queue_and_loop_order()
    print("ALL IN-WORLD ANYMOTION TESTS PASSED")
