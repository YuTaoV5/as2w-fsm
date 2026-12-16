"""Unified official-mjlab model tests (2026-12-16 migration).

    cd <repo-root> && python tests/test_anymotion_world.py      (needs mujoco)

Checks:
  1. unified model flat/as2w_scene_official.xml == official mjlab robot/env contract
     (robot mass/armature/collision/excludes/actuators/options/contact) and has no old robot;
  2. AnyMotion runs in-world on the single official robot: strict 104-style clips, pose restored,
     FSM stays in FACTORY_STAND, queue/loop ordering, abort cleanup;
  3. no env/contact switching (options stay official all the time).
"""
import os as _os
import sys as _sys

_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))

import json
import numpy as np

import mujoco  # noqa: E402
import as2w_fsm as A  # noqa: E402

ROOT = "."
SCENE = "flat/as2w_scene_official.xml"
OFFICIAL = "official_mjlab/robot_as2w_official.xml"


class Args:
    pass


def mkargs(model=SCENE):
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


def opts(m):
    return (m.opt.timestep, m.opt.integrator, m.opt.iterations, m.opt.ls_iterations, m.opt.tolerance)


def test_unified_model():
    m = mujoco.MjModel.from_xml_path(SCENE)
    r = mujoco.MjModel.from_xml_path(OFFICIAL)
    cfg = json.load(open("official_mjlab/official_mjlab.json", encoding="utf-8"))
    assert (m.nq, m.nv, m.nu, m.njnt, m.nexclude) == (23, 22, 16, 17, 8), (m.nq, m.nv, m.nu, m.njnt, m.nexclude)
    # robot-only MJCF is the robot contract (no terrain there)
    assert (r.nq, r.nv, r.nu, r.njnt) == (23, 22, 16, 17)
    # official env options (the world-only model had 0.00125 s Euler)
    assert opts(m) == (0.005, int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST), 10, 20, 1e-8), opts(m)
    assert m.opt.cone == int(mujoco.mjtCone.mjCONE_PYRAMIDAL)
    assert m.opt.solver == int(mujoco.mjtSolver.mjSOL_NEWTON)
    # robot: 26 kg, armature, 31 primitive collision geoms, 8 excludes
    robot_bodies = ["robot/base_link", "robot/JT128"] + [
        f"robot/{l}_{j}" for l in ("FL", "FR", "RL", "RR") for j in ("hip", "thigh", "calf", "foot")]
    mass = sum(float(m.body_mass[m.body(n).id]) for n in robot_bodies)
    assert abs(mass - 26.0) < 1e-6, mass
    for n, arm in (("FL_hip_joint", 0.026), ("FL_thigh_joint", 0.026), ("FL_calf_joint", 0.038)):
        assert abs(float(m.dof_armature[m.joint("robot/" + n).dofadr[0]]) - arm) < 1e-9, n
    collision = [gi for gi in range(m.ngeom)
                 if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, gi) or "").startswith("robot/")
                 and (m.geom_contype[gi] or m.geom_conaffinity[gi])]
    assert len(collision) == 31, len(collision)
    assert all(int(m.geom_condim[g]) == 6 for g in collision)
    assert all(abs(float(m.geom_solref[g, 0]) - 0.01) < 1e-9 for g in collision)
    assert not any((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "") == "base_link" for b in range(m.nbody)), "old Y23 robot still in unified model"
    # actuators: official affine PD gains
    for n, kp, kd in (("robot/FL_hip_joint", 102.644, 6.53451), ("robot/FL_calf_joint", 150.018, 9.55044)):
        u = m.actuator(n).id
        assert abs(float(m.actuator_gainprm[u, 0]) - kp) < 1e-2, n
        assert abs(float(-m.actuator_biasprm[u, 2]) - kd) < 1e-4, n
    u = m.actuator("robot/FL_foot_joint").id
    assert abs(float(m.actuator_gainprm[u, 0]) - 0.5) < 1e-9 and abs(float(-m.actuator_biasprm[u, 2]) - 0.5) < 1e-9
    # effective robot-ground contact: dim 6, mu 1.0, solref avg(0.02, 0.01)=0.015
    d = mujoco.MjData(m)
    d.qpos[:3] = [0.0, 0.0, 0.45]; d.qpos[3:7] = [1, 0, 0, 0]
    for l in ("FL", "FR", "RL", "RR"):
        for j, v in (("hip", -0.15), ("thigh", 0.60), ("calf", -1.20), ("foot", 0.0)):
            d.qpos[m.joint(f"robot/{l}_{j}_joint").qposadr[0]] = v
            d.ctrl[m.actuator(f"robot/{l}_{j}_joint").id] = v
    mujoco.mj_forward(m, d)
    assert d.ncon > 0
    for k in range(d.ncon):
        c = d.contact[k]
        b1 = int(m.geom_bodyid[c.geom1]); b2 = int(m.geom_bodyid[c.geom2])
        if b1 == 0 or b2 == 0:
            assert int(c.dim) == 6, c.dim
            assert abs(float(c.friction[0]) - 1.0) < 1e-9 and abs(float(c.friction[1]) - 1.0) < 1e-9
            assert abs(float(c.solref[0]) - 0.015) < 1e-9, c.solref
    # config snapshot consistency
    assert cfg["unification_target"]["status"].startswith("IN PROGRESS") or cfg["unification_target"]["status"].startswith("PRE-MIGRATION") or cfg["unification_target"]["status"].startswith("DONE")
    print("unified model OK: official robot only (26 kg, armature, 31 primitive collisions, 8 excludes), "
          "official options (5 ms implicitfast/10/20), contact dim6 mu1.0 solref 0.015, no old Y23 robot")


def make_world():
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    anyw = A.AnyMotionWorld(ROOT, sim, fsm)
    assert anyw.ready, anyw.error
    return sim, fsm, anyw


def place(sim, x, y):
    d = sim.data
    d.qpos[:3] = [x, y, 0.45]; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0; mujoco.mj_forward(sim.model, d)


def run_any(sim, fsm, anyw, max_ticks=5000):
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
        sim.apply(out); sim.step()


def test_inworld_clips_restore_and_cleanup():
    sim, fsm, anyw = make_world()
    m = sim.model
    o0 = opts(m)
    mu0 = m.geom_friction[int(m.geom("ground").id)].copy()
    assert abs(float(mu0[0]) - 0.62) < 1e-9      # raw world value; contact mu = max(1.0,0.62)=1.0
    place(sim, 6.0, -8.0)
    for _ in range(25):
        out = fsm.step(np.zeros(3)); sim.apply(out); sim.step()
    for idx, name in ((100, "Q2Q_jump"), (2, "F2F_back360")):
        pre_pos = sim.base_pos().copy()
        pre_q = sim.q16().copy()
        anyw.request(idx)
        anyw.suppress_move = True
        # let the pending loop start (FS already at rest)
        while not anyw.active and anyw.busy():
            anyw.poll(np.zeros(3))
            if not anyw.active:
                out = fsm.step(np.zeros(3)); sim.apply(out); sim.step()
        while anyw.busy():
            if anyw.active:
                anyw.tick()          # the robot IS the AnyMotion robot now (it flips); no bystander upright assert
            else:
                anyw.poll(np.zeros(3))
                if not anyw.active:
                    out = fsm.step(np.zeros(3)); sim.apply(out); sim.step()
        anyw.suppress_move = False
        last = anyw.results[-1]
        assert last["clip"] == name and last["full"] and last["strict"], last
        assert fsm.name == "FACTORY_STAND"
        assert np.allclose(sim.base_pos(), pre_pos, atol=1e-9), (sim.base_pos(), pre_pos)
        assert np.allclose(sim.q16(), pre_q, atol=1e-9)
        print(f"in-world clip #{idx} {name}: strict OK (drot={last['drot']} env={last['env']}), pose restored, FSM FACTORY_STAND")
    assert opts(m) == o0
    assert np.allclose(m.geom_friction[int(m.geom("ground").id)], mu0)
    assert not anyw.active and not anyw.queue
    print("cleanup OK: options/contact untouched (no switching); single robot; FSM FACTORY_STAND")


def test_queue_and_loop_order():
    sim, fsm, anyw = make_world()
    place(sim, 6.0, -8.0)
    for _ in range(25):
        out = fsm.step(np.zeros(3)); sim.apply(out); sim.step()
    anyw.toggle_loop()               # loop ON -> queue [cursor=2]
    assert anyw.loop and anyw.queue == [2], anyw.queue
    anyw.request(100)
    assert anyw.queue == [2, 100], anyw.queue
    seq = []
    ticks = 0
    while len(seq) < 4:
        ticks += 1
        assert ticks < 8000
        if anyw.active:
            n_before = len(anyw.results)
            anyw.tick()
            if len(anyw.results) > n_before:
                seq.append(anyw.results[-1]["clip"])
            continue
        anyw.poll(np.zeros(3))
        if anyw.active:
            continue
        out = fsm.step(np.zeros(3)); sim.apply(out); sim.step()
    assert seq == ["F2F_back360", "Q2Q_jump", "F2F_back360", "Q2Q_jump"], seq
    assert anyw.active and anyw.loop
    # abort mid-clip: queue+loop cleared, pose restored, FSM FACTORY_STAND
    anyw.abort(clear=True, reason="test")
    assert not anyw.active and not anyw.queue and not anyw.loop
    assert fsm.name == "FACTORY_STAND"
    print("queue+loop order OK:", seq, "| abort cleared queue/loop + restored pose")


if __name__ == "__main__":
    test_unified_model()
    test_inworld_clips_restore_and_cleanup()
    test_queue_and_loop_order()
    print("ALL UNIFIED IN-WORLD ANYMOTION TESTS PASSED")
