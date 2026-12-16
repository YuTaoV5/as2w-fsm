"""Diagnose v449 stair-climb regression under the unified official config (lab stairs)."""
import sys
import types
import numpy as np

sys.path.insert(0, "/home/robot/as2w_fsm")
import mujoco  # noqa: E402
import as2w_fsm as A  # noqa: E402

ROOT = "/home/robot/as2w_fsm"; SCENE = "flat/as2w_scene_official.xml"


class Args:
    pass


def mkargs():
    a = Args()
    a.root = ROOT; a.model = SCENE; a.no_auto_glide = False; a.trick = "sit"; a.flat_policy = "v449"
    a.no_heading_assist = False; a.heading_assist = False; a.no_lateral_feedback = False
    a.no_stair_assist = False; a.no_input_filter = False; a.gamepad_dev = ""; a.no_gamepad = True; a.log = ""
    return a


def run(tag, variant, start=(0.0, -3.0), yaw=0.0, vx=1.0, dur=11.0):
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    m, d = sim.model, sim.data
    g = int(m.geom("ground").id)
    if "noself" in variant:
        # robot collision geoms: contype=2, conaffinity=1 -> collide with terrain (1,1), not each other
        rb = {int(m.body("robot/" + n).id) for n in A.CANON} | {int(m.body("robot/base_link").id), int(m.body("robot/JT128").id)}
        for gi in range(m.ngeom):
            if int(m.geom_bodyid[gi]) in rb and (m.geom_contype[gi] or m.geom_conaffinity[gi]):
                m.geom_contype[gi] = 2
                m.geom_conaffinity[gi] = 1
    if "oldgains" in variant:
        kp = np.array([55.0] * 12 + [0.0] * 4)
        kd = np.array([2.0] * 12 + ([1.0] if "wkd1" in variant else [2.0]) * 4)
        sim.set_gains = types.MethodType(lambda self, *a, **k: None, sim)
        sim.kp16 = kp.copy(); sim.kd16 = kd.copy()
    if "wkd1" in variant and "oldgains" not in variant:
        sim.set_gains = types.MethodType(lambda self, *a, **k: None, sim)
        sim.kp16 = sim.kp_off.copy(); sim.kd16 = sim.kd_off.copy(); sim.kd16[12:] = 1.0
    if "nopmsm" in variant:
        sim._u_applied = types.MethodType(lambda self: np.zeros(16) if self.passive else self.target.copy(), sim)
    if "solref7" in variant:
        for gi in range(m.ngeom):
            if abs(m.geom_solref[gi, 0] - 0.02) < 1e-9:
                m.geom_solref[gi] = (0.007, 1.0)
            elif abs(m.geom_solref[gi, 0] - 0.01) < 1e-9:
                m.geom_solref[gi] = (0.007, 1.0)
    if "noarm" in variant:
        m.dof_armature[:] = 0.0
    if "noassist" in variant:
        fsm.STAIR_ALIGN = False
    d.qpos[:3] = [start[0], start[1], 0.45]; d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND; d.qvel[:] = 0; mujoco.mj_forward(m, d)
    cmd = np.array([vx, 0.0, 0.0])
    fsm.request("FACTORY_STAND")
    for _ in range(25):
        out = fsm.step(np.zeros(3)); sim.apply(out); sim.step()
    fsm.request("FLATWALK")
    up_min = 1.0; zmax = 0.0; xs = []
    for _ in range(int(round(dur / A.CTRL_DT))):
        out = fsm.step(cmd)
        if getattr(sim, "self_stepped", False):
            sim.self_stepped = False
        else:
            sim.apply(out); sim.step()
        up_min = min(up_min, float(sim.upright())); zmax = max(zmax, float(d.qpos[2])); xs.append(float(d.qpos[0]))
    p = d.qpos[:3]
    climbed = (fsm.name not in ("PASSIVE", "GETUP")) and p[0] > 2.35 and p[2] > 0.85
    print(f"{tag:<44} {'CLIMB' if climbed else 'fail '} end={fsm.name:<13} pos=({p[0]:5.2f},{p[1]:5.2f},{p[2]:.2f}) "
          f"up_min={up_min:5.2f} zmax={zmax:.2f} xmax={max(xs):5.2f}")


def main():
    variants = [
        ("base (official)", ""),
        ("old gains kp55/kd2 + wheel kd2 (diag)", "oldgains"),
        ("old gains kp55/kd2 + wheel kd1 (diag)", "oldgains_wkd1"),
        ("official legs + wheel kd1 (diag)", "wkd1"),
        ("no self-collision (diag)", "noself"),
        ("no self-collision + old gains (diag)", "noself_oldgains"),
        ("contact solref 0.007 (diag)", "solref7"),
        ("no armature (diag)", "noarm"),
        ("no PMSM clip (diag)", "nopmsm"),
        ("no stair-assist (diag)", "noassist"),
    ]
    for tag, v in variants:
        run(tag, v)
    for vx in (0.85, 1.2):
        run(f"base vx={vx}", "", vx=vx)
    run("base vx=0.6", "", vx=0.6)
    run("base start x0=0.55 vx=1.0", "", start=(0.55, -3.0))
    run("base start x0=0.55 vx=0.6", "", start=(0.55, -3.0), vx=0.6)


if __name__ == "__main__":
    main()
