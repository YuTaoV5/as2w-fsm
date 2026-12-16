"""Diagnose B-alone (STUNT11) seed 0: when does it lose upright?"""
import numpy as np
import as2w_fsm as A

JIT = 0.008
ORIG = A.StuntMimic._reset_robot


def run(seed):
    a = type("Args", (), {})()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = "flat/as2w_terrain.xml"
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    for _ in range(100):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()

    def patched(self):
        ORIG(self)
        rng = np.random.default_rng(seed)
        q = sim.data.qpos[sim.qadr].copy()
        q[:12] += rng.normal(0.0, JIT, 12)
        sim.data.qpos[sim.qadr] = q
        A.mujoco.mj_forward(sim.model, sim.data)

    A.StuntMimic._reset_robot = patched
    fsm.switch("STUNT11")
    prev = None
    for k in range(250):
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()
        t = k * 0.02
        if t >= 1.2 and (prev is None or fsm.name != prev):
            print("t=%.2f state=%s up=%.3f z=%.3f" % (t, fsm.name, sim.upright(), sim.base_pos()[2]))
        prev = fsm.name
        if abs(t - round(t, 1)) < 1e-9 and t >= 1.2 and t <= 3.2:
            print("  t=%.1f up=%.3f z=%.3f state=%s" % (t, sim.upright(), sim.base_pos()[2], fsm.name))


run(0)
