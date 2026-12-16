"""Quick tuning probes for unified official config: FS recovery, backflip/sideflip variants."""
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


def run(script, start=(6.0, -8.0), z0=0.45, init_pose=None, cmd=None):
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    d = sim.data
    d.qpos[:3] = [start[0], start[1], z0]
    d.qpos[3:7] = [1.0, 0, 0, 0]
    d.qpos[sim.qadr] = A.STAND if init_pose is None else init_pose
    d.qvel[:] = 0
    mujoco.mj_forward(sim.model, d)
    cmd = np.zeros(3) if cmd is None else cmd
    rec = []
    t = 0.0
    for name, dur in script:
        fsm.request(name)
        for _ in range(int(round(dur / A.CTRL_DT))):
            out = fsm.step(cmd)
            if getattr(sim, "self_stepped", False):
                sim.self_stepped = False
            else:
                sim.apply(out); sim.step()
            rec.append((round(t, 2), fsm.name, round(float(d.qpos[2]), 3), round(float(sim.upright()), 3),
                        round(float(d.qpos[0]), 2), round(float(d.qpos[1]), 2)))
            t += A.CTRL_DT
    return sim, fsm, rec


def summarize(tag, sim, fsm, rec, every=0.25):
    zmax = max(r[2] for r in rec); upmin = min(r[3] for r in rec)
    states = []
    for r in rec:
        if not states or states[-1][1] != r[1]:
            states.append((r[0], r[1]))
    ok = fsm.name == "FACTORY_STAND" and float(sim.upright()) > 0.95 and float(sim.base_pos()[2]) > 0.42
    print(f"{tag:<48} ok={ok} end={fsm.name:<13} z={sim.base_pos()[2]:.3f} up={sim.upright():.3f} "
          f"zmax={zmax:.3f} upmin={upmin:.3f} pos=({sim.base_pos()[0]:.2f},{sim.base_pos()[1]:.2f}) states={states[:6]}")


def fs_recovery():
    print("--- FS recovery from low poses ---")
    for z0 in (0.28, 0.32, 0.36):
        sim, fsm, rec = run([("FACTORY_STAND", 4.0)], z0=z0)
        pts = [f"{r[0]}s:z={r[2]:.2f}/up={r[3]:.2f}" for r in rec if abs(r[0] * 2 - round(r[0] * 2)) < 1e-6 and abs(r[0] - round(r[0] * 2) / 2) < 0.03]
        print(f"  z0={z0}: " + " ".join(pts[::2][:8]) + f" -> end z={sim.base_pos()[2]:.3f} up={sim.upright():.3f}")


def backflip_variants():
    print("--- BACKFLIP variants (unified official config) ---")
    base = {k: getattr(A.Backflip, k) for k in ("HOLD_FRAME", "SCALE", "BLEND_S", "HOLD_S", "SETTLE_MAX_S", "RES_CLIP_LEG", "RES_CLIP_WHEEL")}
    variants = [
        ("base HOLD_FRAME=60", {}),
        ("HOLD_FRAME=70", {"HOLD_FRAME": 70}),
        ("HOLD_FRAME=80", {"HOLD_FRAME": 80}),
        ("HOLD_FRAME=90", {"HOLD_FRAME": 90}),
        ("HOLD_FRAME=120", {"HOLD_FRAME": 120}),
        ("tape only (SCALE=0) HOLD=60", {"SCALE": np.zeros(16)}),
        ("tape only HOLD=90", {"SCALE": np.zeros(16), "HOLD_FRAME": 90}),
        ("res x0.5 HOLD=70", {"SCALE": base["SCALE"] * 0.5, "HOLD_FRAME": 70}),
        ("res x1.5 HOLD=70", {"SCALE": base["SCALE"] * 1.5, "HOLD_FRAME": 70}),
        ("BLEND_S=0.3 HOLD=70", {"HOLD_FRAME": 70, "BLEND_S": 0.3}),
        ("BLEND_S=1.0 HOLD=70", {"HOLD_FRAME": 70, "BLEND_S": 1.0}),
    ]
    for tag, ov in variants:
        for k, v in base.items():
            setattr(A.Backflip, k, v)
        for k, v in ov.items():
            setattr(A.Backflip, k, v)
        sim, fsm, rec = run([("FACTORY_STAND", 0.5), ("BACKFLIP", 4.0)])
        summarize(tag, sim, fsm, rec)
    for k, v in base.items():
        setattr(A.Backflip, k, v)


def sideflip_variants():
    print("--- SIDEFLIP variants (unified official config) ---")
    keys = ("H_ENTRY_UP", "H_ENTRY_Z", "H_CATCH_S", "H_RISE_S", "H_HOLD_S", "H_WAIT_MAX_S", "H_ABORT_UP", "H_ABORT_Z",
            "SETTLE_UP", "SETTLE_OMEGA", "SETTLE_SPEED", "H_START_FRAME")
    base = {k: getattr(A.SideFlip, k) for k in keys}
    variants = [
        ("base", {}),
        ("ENTRY_Z=0.35", {"H_ENTRY_Z": 0.35}),
        ("ENTRY_Z=0.60", {"H_ENTRY_Z": 0.60}),
        ("WAIT_MAX=1.0", {"H_WAIT_MAX_S": 1.0}),
        ("ABORT_UP=0.5", {"H_ABORT_UP": 0.5}),
        ("RISE_S=0.8", {"H_RISE_S": 0.8}),
        ("no hold (H_START_FRAME=999, WAIT_MAX=0.1)", {"H_START_FRAME": 999, "H_WAIT_MAX_S": 0.1}),
    ]
    for tag, ov in variants:
        for k, v in base.items():
            setattr(A.SideFlip, k, v)
        for k, v in ov.items():
            setattr(A.SideFlip, k, v)
        sim, fsm, rec = run([("FACTORY_STAND", 0.5), ("SIDEFLIP", 4.0)])
        summarize(tag, sim, fsm, rec)
    for k, v in base.items():
        setattr(A.SideFlip, k, v)


if __name__ == "__main__":
    fs_recovery()
    backflip_variants()
    sideflip_variants()
