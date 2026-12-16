"""AS2W v441-sim-r1 verification for as2w_fsm on the single unified world map.

Run on P3:  cd <repo-root> && python verify_v441.py

Runtime contract (package actual_runtime_flags.json): 342 obs + memory[4] -> 16 + 4;
raw graph, NO heading assist by default; memory zeros on reset, next_memory fed back;
action raw*[.5,1,1]*4+[.5]*4 clipped +-100 -> legs default+0.25*a, wheels 10*a; 55/2, wheel kd1.
Capability envelope: vx +1.2 / -0.8, vy +-0.4, wz +-0.8 (as in v398; v441 re-validated on
stairs at 0.85/1.0 m/s, +-10/15 deg, 14/18/20 cm, 4/8 steps).
"""
import numpy as np
import mujoco

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


SCENE = _os.environ.get("AS2W_TEST_SCENE", "flat/as2w_scene_official.xml")


def build(policy="v441", hdg=False):
    a = Args()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = SCENE
    a.flat_policy = policy
    a.no_heading_assist = not hdg
    a.heading_assist = hdg
    a.no_lateral_feedback = False
    sim, skills = A.build(a)
    return sim, skills, A.FSM(sim, skills, "FACTORY_STAND")


def place(sim, x, y, yaw=0.0, z=0.45):
    d = sim.data
    d.qpos[:3] = [x, y, z]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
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
    rec = []
    for _ in range(int(secs / 0.02)):
        out = fsm.step(np.array(cmd, float))
        sim.apply(out)
        sim.step()
        rec.append((*bodyvel(sim), float(sim.upright()), float(sim.base_pos()[2])))
    return rec


def run(label, cmd, x0=0.0, y0=0.0, yaw=0.0, secs=6.0, tail=2.0, policy="v441"):
    sim, skills, fsm = build(policy)
    place(sim, x0, y0, yaw)
    warm(sim, fsm)
    rec = drive(sim, fsm, cmd, secs)
    a = np.array(rec)
    n = max(1, int(tail / 0.02))
    m = a[-n:, :3].mean(0)
    print("%-26s cmd=%-16s v=(%+.3f,%+.3f,%+.3f) up_min=%.3f z_max=%.2f end=(%.2f,%.2f,%.2f) state=%s" % (
        label, str(cmd), m[0], m[1], m[2], a[:, 3].min(), a[:, 4].max(),
        *sim.base_pos(), fsm.name))


def part_flat():
    print("=== A) flat capability & tracking (clear flat, -9,-0.5) ===")
    for c in ((0.4, 0, 0), (0.8, 0, 0), (1.0, 0, 0), (1.2, 0, 0), (-0.4, 0, 0), (-0.8, 0, 0)):
        run("flat", c, x0=-9.0, y0=-0.5, secs=7.0 if c[0] > 0 else 4.5,
            tail=2.0 if c[0] > 0 else 1.5)
    for c in ((0, 0.4, 0), (0, 0, 0.8), (1.2, 0.4, 0.8), (1.2, -0.4, -0.8), (0.8, 0.3, 0.6), (-0.6, 0.25, -0.5)):
        run("flat", c, x0=-3.5, y0=-5.0, secs=5.0, tail=1.5)


def part_stop():
    print("=== B) stop / hold / resume (flat, -9,-0.5) ===")
    sim, skills, fsm = build()
    place(sim, -9.0, -0.5)
    warm(sim, fsm)
    drive(sim, fsm, (0.8, 0, 0), 3.0)
    rec = drive(sim, fsm, (0, 0, 0), 3.0)
    a = np.array(rec)
    print("stop 3s: last1s |v|=(%.3f,%.3f,%.3f) up_min=%.3f state=%s" % (
        abs(a[-50:, 0]).mean(), abs(a[-50:, 1]).mean(), abs(a[-50:, 2]).mean(), a[-50:, 3].min(), fsm.name))
    rec = drive(sim, fsm, (1.2, 0, 0), 2.5)
    a = np.array(rec)
    print("resume 1.2 2.5s: last1s v=(%+.3f,%+.3f,%+.3f) up_min=%.3f state=%s" % (
        a[-50:, 0].mean(), a[-50:, 1].mean(), a[-50:, 2].mean(), a[-50:, 3].min(), fsm.name))


def part_lab():
    print("=== C) lab stairs (0.55,-3.0) at 0.4 / 0.8 / 1.0 / 1.2 ===")
    for v, secs in ((0.4, 16.0), (0.8, 14.0), (1.0, 14.0), (1.2, 12.0)):
        run("lab stairs", (v, 0, 0), x0=0.55, y0=-3.0, secs=secs, tail=2.0)


def part_flights():
    print("=== D) flights B (6/12/18->24) & C (8/16/24->32) at 0.4 / 0.8 / 1.2 ===")
    for v, secs in ((0.4, 14.0), (0.8, 13.0), (1.2, 11.0)):
        run("flightB", (v, 0, 0), x0=-10.6, y0=-2.0, secs=secs, tail=2.0)
        run("flightC", (v, 0, 0), x0=-10.6, y0=-6.2, secs=secs, tail=2.0)


def part_diag():
    print("=== E) diagonal high-speed stairs (v441 headline: +-10/15 deg, 0.85/1.0) ===")
    for name, y0, x0 in (("lab stairs (17/15/15/13)", -3.0, -0.8), ("flightB (6/12/18)", -2.0, -11.2)):
        for yaw_deg in (0, 10, -10, 15, -15):
            for v in (0.85, 1.0):
                run("%s yaw%+d" % (name.split()[0], yaw_deg), (v, 0, 0), x0=x0, y0=y0,
                    yaw=np.deg2rad(yaw_deg), secs=10.0, tail=2.0)


def part_terrain():
    print("=== F) gravel / cone / stones at 1.2 ===")
    run("gravel 1.2", (1.2, 0, 0), x0=-5.0, y0=8.4, secs=9.0, tail=2.0)
    run("cone1 1.2", (1.2, 0, 0), x0=7.8, y0=-0.3, yaw=np.pi / 2, secs=8.0, tail=2.0)
    run("stones 1.2", (1.2, 0, 0), x0=-4.2, y0=0.0, yaw=np.pi / 2, secs=5.0, tail=1.0)


def part_baseline():
    print("=== G) v439 baseline on lab stairs & flightB at 0.85/1.0 (straight + -10 deg) ===")
    for v in (0.85, 1.0):
        run("v439 lab", (v, 0, 0), x0=0.55, y0=-3.0, secs=12.0, tail=2.0, policy="v439")
        run("v439 flightB", (v, 0, 0), x0=-10.6, y0=-2.0, secs=10.0, tail=2.0, policy="v439")


if __name__ == "__main__":
    part_flat()
    part_stop()
    part_lab()
    part_flights()
    part_diag()
    part_terrain()
    part_baseline()
