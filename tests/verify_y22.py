"""Y22-r1 verification for as2w_fsm (run on P3: /home/robot/venvs/mujoco/bin/python verify_y22.py).

  A) flat tracking (terrain origin): auto mode (=flat 0) vs manual slope(-145)/fb vs y21
  B) lab stairs: auto mode (flat->stairs->slope->flat) from teleport, and manual modes
  C) lab ramp: tracking with/without lateral PI feedback (auto: slope mode on ramp)
  D) release/hold: mid-stairs stop + resume, ramp stop + resume, reverse from lab start
  E) terrain slope box crossing (flat mode)
"""
import numpy as np
import mujoco

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


SCENE = "flat/as2w_scene.xml"
CMDS = [(0.4, 0, 0), (0, 0.2, 0), (0, 0, 0.4), (0.4, 0.2, 0.4), (0.4, -0.2, -0.4), (0, 0, 0)]


def build(policy="y22", mode="flat", fb=True, auto=True):
    a = Args()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = SCENE
    a.flat_policy = policy
    a.mode = mode
    a.no_lateral_feedback = not fb
    a.no_auto_mode = not auto
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    # legacy flat-policy verification: isolate from the 2026-12-21 F160 stair handover.
    fsm.F160_ENABLED = False
    fsm.F160_AUTO = False
    return sim, skills, fsm


def place(sim, x, y, z=0.45):
    d = sim.data
    d.qpos[:3] = [x, y, z]
    d.qpos[3:7] = [1, 0, 0, 0]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)


def bodyvel(sim):
    R = sim.data.xmat[sim.base].reshape(3, 3)
    vb = R.T @ sim.data.qvel[:3]
    return float(vb[0]), float(vb[1]), float(sim.data.qvel[5])


def warm(sim, fsm, n=25):
    for _ in range(n):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()


def drive(sim, fsm, cmd, secs):
    ups = []
    for _ in range(int(secs / 0.02)):
        out = fsm.step(np.array(cmd, float))
        sim.apply(out)
        sim.step()
        ups.append(float(sim.upright()))
    return min(ups)


def track(sim, fsm, cmd, secs=4.0, tail=1.5):
    warm(sim, fsm)
    fsm.switch("FLATWALK")
    vs, ups = [], []
    for _ in range(int(secs / 0.02)):
        out = fsm.step(np.array(cmd, float))
        sim.apply(out)
        sim.step()
        vs.append(bodyvel(sim))
        ups.append(float(sim.upright()))
    m = np.array(vs)[-int(tail / 0.02):].mean(0)
    return m, min(ups)


def part_a():
    print("=== A) FLAT tracking (terrain origin, 4 s/cmd, tail 1.5 s) ===")
    cfgs = [("y22", "flat", True, True, "auto(s=0)"),
            ("y22", "slope", True, False, "s=-145 fb"),
            ("y22", "slope", False, False, "s=-145 nofb"),
            ("y21", "flat", False, False, "y21")]
    for pol, mode, fb, auto, label in cfgs:
        errs = []
        for c in CMDS:
            sim, skills, fsm = build(pol, mode, fb, auto)
            place(sim, 0.0, 0.0)
            m, upmin = track(sim, fsm, c)
            e = (abs(m[0] - c[0]), abs(m[1] - c[1]), abs(m[2] - c[2]))
            ok = e[0] <= 0.10 and e[1] <= 0.08 and e[2] <= 0.10 and upmin >= 0.94
            errs.append(ok)
            print("%-9s %-12s cmd=%-18s v=(%+.3f,%+.3f,%+.3f) err=(%.3f,%.3f,%.3f) up_min=%.3f %s" % (
                pol, label, str(c), m[0], m[1], m[2], e[0], e[1], e[2], upmin, "PASS" if ok else "fail"))
        print("  -> %s: %d/%d pass" % (label, sum(errs), len(errs)))


def part_b():
    print("=== B) LAB STAIRS: auto from teleport (0.55,-3.0), vx=0.4, 16 s ===")
    sim, skills, fsm = build("y22", "flat", False, True)
    place(sim, 0.55, -3.0)
    warm(sim, fsm)
    zmax, upmin = 0.0, 1.0
    for _ in range(800):
        out = fsm.step(np.array([0.4, 0.0, 0.0]))
        sim.apply(out)
        sim.step()
        zmax = max(zmax, float(sim.base_pos()[2]))
        upmin = min(upmin, float(sim.upright()))
    print("auto: z_max=%.3f up_min=%.3f end=(%.2f,%.2f,%.2f) state=%s mode=%s" % (
        zmax, upmin, *sim.base_pos(), fsm.name, skills["FLATWALK"].mode_name()))
    for mode in ("slope", "stairs", "flat"):
        sim, skills, fsm = build("y22", mode, False, False)
        place(sim, 0.55, -3.0)
        warm(sim, fsm)
        fsm.switch("FLATWALK")
        zmax, upmin = 0.0, 1.0
        for _ in range(700):
            out = fsm.step(np.array([0.4, 0.0, 0.0]))
            sim.apply(out)
            sim.step()
            zmax = max(zmax, float(sim.base_pos()[2]))
            upmin = min(upmin, float(sim.upright()))
        print("manual %-6s: z_max=%.3f up_min=%.3f end=(%.2f,%.2f,%.2f) %s" % (
            mode, zmax, upmin, *sim.base_pos(), fsm.name))


def part_c():
    print("=== C) LAB RAMP descent from platform (x=2.35), auto=>slope, 6 s ===")
    for fb in (True, False):
        for c in ((0.4, 0, 0), (0.4, 0.2, 0.3), (0.4, -0.2, -0.3)):
            sim, skills, fsm = build("y22", "flat", fb, True)
            place(sim, 2.35, -3.0, z=0.60 + 0.455)
            warm(sim, fsm)
            fsm.switch("FLATWALK")
            vs, ups = [], []
            for _ in range(300):
                out = fsm.step(np.array(c, float))
                sim.apply(out)
                sim.step()
                p = sim.base_pos()
                if 2.95 < p[0] < 5.2 and p[2] > 0.35:
                    vs.append(bodyvel(sim))
                ups.append(float(sim.upright()))
            vs = np.array(vs) if vs else np.zeros((1, 3))
            m = vs.mean(0)
            print("fb=%d cmd=%-16s n_ramp=%3d v=(%+.3f,%+.3f,%+.3f) err=(%.3f,%.3f,%.3f) up_min=%.3f end=(%.2f,%.2f,%.2f)" % (
                fb, str(c), len(vs), m[0], m[1], m[2],
                abs(m[0] - c[0]), abs(m[1] - c[1]), abs(m[2] - c[2]),
                min(ups), *sim.base_pos()))


def part_d():
    print("=== D) release/hold ===")
    sim, skills, fsm = build("y22", "flat", False, True)
    place(sim, 0.55, -3.0)
    warm(sim, fsm)
    drive(sim, fsm, [0.4, 0, 0], 3.0)
    upmin = drive(sim, fsm, [0, 0, 0], 2.5)
    print("mid-stairs release 2.5s: pos=%s up=%.3f up_min=%.3f state=%s mode=%s" % (
        np.round(sim.base_pos(), 2), float(sim.upright()), upmin, fsm.name, skills["FLATWALK"].mode_name()))
    upmin = drive(sim, fsm, [0.4, 0, 0], 10.0)
    print("resume W 10s: pos=%s up_min=%.3f state=%s mode=%s" % (
        np.round(sim.base_pos(), 2), upmin, fsm.name, skills["FLATWALK"].mode_name()))

    sim, skills, fsm = build("y22", "flat", False, True)
    place(sim, 0.55, -3.0)
    warm(sim, fsm)
    drive(sim, fsm, [0.4, 0, 0], 4.6)
    upmin = drive(sim, fsm, [0, 0, 0], 3.0)
    print("ramp release 3s: pos=%s up=%.3f up_min=%.3f state=%s mode=%s" % (
        np.round(sim.base_pos(), 2), float(sim.upright()), upmin, fsm.name, skills["FLATWALK"].mode_name()))

    sim, skills, fsm = build("y22", "flat", False, True)
    place(sim, 0.55, -3.0)
    warm(sim, fsm)
    upmin = drive(sim, fsm, [-0.4, 0, 0], 3.0)
    print("reverse S 3s: pos=%s up_min=%.3f state=%s mode=%s" % (
        np.round(sim.base_pos(), 2), upmin, fsm.name, skills["FLATWALK"].mode_name()))


def part_e():
    print("=== E) terrain slope box crossing: (2.9,0) W 8 s (auto=flat) ===")
    sim, skills, fsm = build("y22", "flat", False, True)
    place(sim, 2.9, 0.0)
    warm(sim, fsm)
    zmax, upmin = 0.0, 1.0
    for _ in range(400):
        out = fsm.step(np.array([0.4, 0, 0]))
        sim.apply(out)
        sim.step()
        zmax = max(zmax, float(sim.base_pos()[2]))
        upmin = min(upmin, float(sim.upright()))
    print("slope box: z_max=%.3f up_min=%.3f end=(%.2f,%.2f,%.2f) state=%s" % (
        zmax, upmin, *sim.base_pos(), fsm.name))


if __name__ == "__main__":
    part_a()
    part_b()
    part_c()
    part_d()
    part_e()
