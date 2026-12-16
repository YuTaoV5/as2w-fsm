"""Second tuning batch for unified official model: sideflip full-tape, backflip tape tweaks, spin substep."""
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
    a.root = ROOT; a.model = SCENE; a.no_auto_glide = False; a.trick = "sit"; a.flat_policy = "v449"
    a.no_heading_assist = False; a.heading_assist = False; a.no_lateral_feedback = False
    a.no_stair_assist = False; a.no_input_filter = False; a.gamepad_dev = ""; a.no_gamepad = True; a.log = ""
    return a


def run(skill, dur=4.0, start=(6.0, -8.0)):
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    d = sim.data
    d.qpos[:3] = [start[0], start[1], 0.45]
    d.qpos[3:7] = [1, 0, 0, 0]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0
    mujoco.mj_forward(sim.model, d)
    cmd0 = np.zeros(3)
    rec = []
    t = 0.0
    fsm.request("FACTORY_STAND")
    for _ in range(25):
        out = fsm.step(cmd0)
        if getattr(sim, "self_stepped", False):
            sim.self_stepped = False
        else:
            sim.apply(out); sim.step()
        rec.append((round(t, 2), fsm.name, round(float(d.qpos[2]), 3), round(float(sim.upright()), 3)))
        t += A.CTRL_DT
    fsm.request(skill)
    for _ in range(int(round(dur / A.CTRL_DT))):
        out = fsm.step(cmd0)
        if getattr(sim, "self_stepped", False):
            sim.self_stepped = False
        else:
            sim.apply(out); sim.step()
        rec.append((round(t, 2), fsm.name, round(float(d.qpos[2]), 3), round(float(sim.upright()), 3)))
        t += A.CTRL_DT
    return sim, fsm, rec


def summarize(tag, sim, fsm, rec):
    zmax = max(r[2] for r in rec); upmin = min(r[3] for r in rec)
    states = []
    for r in rec:
        if not states or states[-1][1] != r[1]:
            states.append((r[0], r[1]))
    ok = fsm.name == "FACTORY_STAND" and float(sim.upright()) > 0.95 and float(sim.base_pos()[2]) > 0.42
    print(f"{tag:<52} ok={ok} end={fsm.name:<13} z={sim.base_pos()[2]:.3f} up={sim.upright():.3f} zmax={zmax:.3f} upmin={upmin:.3f} pos=({sim.base_pos()[0]:.2f},{sim.base_pos()[1]:.2f}) states={states[:5]}")
    return ok


def main():
    print("--- SIDEFLIP: full-tape handover variants ---")
    keys = ("H_START_FRAME", "H_WAIT_MAX_S", "H_ENTRY_Z", "H_ENTRY_UP", "H_ABORT_UP", "H_ABORT_Z", "H_RISE_S", "H_CATCH_S", "H_HOLD_S")
    base = {k: getattr(A.SideFlip, k) for k in keys}
    for tag, ov in [
        ("H_START=100 WAIT=.05", {"H_START_FRAME": 100, "H_WAIT_MAX_S": 0.05}),
        ("H_START=110 WAIT=.05", {"H_START_FRAME": 110, "H_WAIT_MAX_S": 0.05}),
        ("H_START=115 WAIT=.05", {"H_START_FRAME": 115, "H_WAIT_MAX_S": 0.05}),
        ("H_START=120 WAIT=.05", {"H_START_FRAME": 120, "H_WAIT_MAX_S": 0.05}),
        ("H_START=120 WAIT=.05 ENTRY_Z=.35", {"H_START_FRAME": 120, "H_WAIT_MAX_S": 0.05, "H_ENTRY_Z": 0.35}),
        ("H_START=120 WAIT=.05 ENTRY_Z=.45", {"H_START_FRAME": 120, "H_WAIT_MAX_S": 0.05, "H_ENTRY_Z": 0.45}),
    ]:
        for k, v in base.items(): setattr(A.SideFlip, k, v)
        for k, v in ov.items(): setattr(A.SideFlip, k, v)
        sim, fsm, rec = run("SIDEFLIP", 4.5)
        summarize(tag, sim, fsm, rec)
    for k, v in base.items(): setattr(A.SideFlip, k, v)

    print("--- BACKFLIP: tape speed / scale tweaks ---")
    keys = ("HOLD_FRAME", "FRAME_STEP", "REF_SCALE", "SCALE", "BLEND_S", "HOLD_S")
    base = {k: getattr(A.Backflip, k) for k in keys}
    for tag, ov in [
        ("FS=1.2 HOLD=60", {"FRAME_STEP": 1.2}),
        ("FS=1.4 HOLD=60", {"FRAME_STEP": 1.4}),
        ("FS=1.2 HOLD=70", {"FRAME_STEP": 1.2, "HOLD_FRAME": 70}),
        ("REF_SCALE=1.1 HOLD=70", {"REF_SCALE": 1.1, "HOLD_FRAME": 70}),
        ("REF_SCALE=1.2 HOLD=70", {"REF_SCALE": 1.2, "HOLD_FRAME": 70}),
        ("REF_SCALE=1.2 HOLD=60", {"REF_SCALE": 1.2, "HOLD_FRAME": 60}),
        ("REF_SCALE=1.2 FS=1.2 HOLD=70", {"REF_SCALE": 1.2, "FRAME_STEP": 1.2, "HOLD_FRAME": 70}),
        ("REF_SCALE=1.15 RESx1.3 HOLD=70", {"REF_SCALE": 1.15, "SCALE": base["SCALE"] * 1.3, "HOLD_FRAME": 70}),
        ("REF_SCALE=1.15 FS=1.15 HOLD=65", {"REF_SCALE": 1.15, "FRAME_STEP": 1.15, "HOLD_FRAME": 65}),
    ]:
        for k, v in base.items(): setattr(A.Backflip, k, v)
        for k, v in ov.items(): setattr(A.Backflip, k, v)
        sim, fsm, rec = run("BACKFLIP", 4.5)
        summarize(tag, sim, fsm, rec)
    for k, v in base.items(): setattr(A.Backflip, k, v)

    print("--- SPIN: inner substep control ---")
    for tag, ov in [("SUBSTEP=True (4x5ms)", {"SUBSTEP": True}), ("SUBSTEP=False (1x20ms)", {"SUBSTEP": False})]:
        for k, v in ov.items(): setattr(A.Spin, k, v)
        sim, fsm, rec = run("SPIN", 8.0)
        summarize(tag, sim, fsm, rec)
    A.Spin.SUBSTEP = True


if __name__ == "__main__":
    main()
