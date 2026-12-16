"""Probe FSM skills on the unified official-mjlab model (world + official robot/env/PD/PMSM)."""
import sys
import numpy as np

sys.path.insert(0, "/home/robot/as2w_fsm")
import mujoco  # noqa: E402
import as2w_fsm as A  # noqa: E402

ROOT = "/home/robot/as2w_fsm"
SCENE = "flat/as2w_scene_official.xml"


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


def run(tag, start, yaw, cmd, script, print_ticks=False):
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    d = sim.data
    d.qpos[:3] = [start[0], start[1], 0.45]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)
    rec = []
    states = []
    for name, dur in script:
        fsm.request(name)
        last = None
        for _ in range(int(round(dur / A.CTRL_DT))):
            out = fsm.step(cmd)
            if getattr(sim, "self_stepped", False):
                sim.self_stepped = False
            else:
                sim.apply(out)
                sim.step()
            p = sim.base_pos()
            rec.append((fsm.name, float(p[0]), float(p[1]), float(p[2]), float(sim.upright())))
            if fsm.name != last:
                states.append((round(sum(r[4] for r in rec[-1:]) if False else len(rec) * A.CTRL_DT, 2), fsm.name))
                last = fsm.name
    import collections
    by = collections.OrderedDict()
    for st, x, y, z, up in rec:
        e = by.setdefault(st, dict(n=0, up_min=1.0, zmax=-9, x=[], y=[]))
        e["n"] += 1; e["up_min"] = min(e["up_min"], up); e["zmax"] = max(e["zmax"], z)
        e["x"].append(x); e["y"].append(y)
    print(f"=== {tag} ===")
    for st, e in by.items():
        print(f"  {st:<14} ticks={e['n']:<4} up_min={e['up_min']:.3f} zmax={e['zmax']:.3f} end=({e['x'][-1]:.2f},{e['y'][-1]:.2f})")
    print(f"  final: {fsm.name} pos={sim.base_pos().round(3).tolist()} upright={sim.upright():.3f} states={states[:8]}")


def main():
    cmd0 = np.zeros(3)
    cmd1 = np.array([1.0, 0.0, 0.0])
    run("FACTORY_STAND 1.5", (6, -8), 0.0, cmd0, [("FACTORY_STAND", 1.5)])
    run("BACKFLIP", (6, -8), 0.0, cmd0, [("FACTORY_STAND", 0.5), ("BACKFLIP", 4.0)])
    run("SIDEFLIP", (6, -8), 0.0, cmd0, [("FACTORY_STAND", 0.5), ("SIDEFLIP", 4.0)])
    run("SPIN", (6, -8), 0.0, cmd0, [("FACTORY_STAND", 0.5), ("SPIN", 7.0)])
    run("TRICKS sit", (6, -8), 0.0, cmd0, [("FACTORY_STAND", 0.5), ("TRICKS", 3.0)])
    run("STUNT (Q2Q_jump)", (6, -8), 0.0, cmd0, [("FACTORY_STAND", 0.5), ("STUNT", 4.0)])
    run("PASSIVE 2s -> GETUP 15s", (6, -8), 0.0, cmd0, [("FACTORY_STAND", 0.5), ("PASSIVE", 2.0), ("GETUP", 15.0)])
    run("flat walk 2.5s cmd1.0", (0, 0), 0.0, cmd1, [("FACTORY_STAND", 0.5), ("FLATWALK", 2.5)])


if __name__ == "__main__":
    main()
