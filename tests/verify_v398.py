"""AS2W v398 (Y23) verification for as2w_fsm on the single unified world map.

Run on P3:  cd <repo-root> && python verify_v398.py

World map (flat/as2w_scene.xml): flat/obstacle playground + lab 4-step stairs
(17/15/15/13 cm + platform + 3 m ramp) + flights B (6/12/18->24 cm) and
C (8/16/24->32 cm) + small 10 cm stone steps + gravel road + 4 conical ramps.
"""
import numpy as np
import mujoco

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import as2w_fsm as A


class Args:
    pass


SCENE = "flat/as2w_scene.xml"


def build(policy="v398", hdg=True):
    a = Args()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = SCENE
    a.flat_policy = policy
    a.no_heading_assist = not hdg
    a.no_lateral_feedback = False
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    # legacy flat-policy verification: isolate from the 2026-12-21 F160 stair handover.
    fsm.F160_ENABLED = False
    fsm.F160_AUTO = False
    return sim, skills, fsm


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


def yaw_of(sim):
    w, x, y, z = [float(v) for v in sim.data.qpos[3:7]]
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def warm(sim, fsm, n=25):
    for _ in range(n):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()


def drive(sim, fsm, cmd, secs, rec=None):
    """Drive with a constant command; returns list of (vx,vy,wz,up,yaw,z) samples."""
    out = []
    for _ in range(int(secs / 0.02)):
        o = fsm.step(np.array(cmd, float))
        sim.apply(o)
        sim.step()
        s = (*bodyvel(sim), float(sim.upright()), yaw_of(sim), float(sim.base_pos()[2]))
        out.append(s)
        if rec is not None:
            rec.append(s)
    return out


def summarise(label, sim, fsm, rec, cmd=None, tail=1.5):
    a = np.array(rec)
    if len(a) == 0:
        print("%-28s (no samples)" % label)
        return
    n = max(1, int(tail / 0.02))
    m = a[-n:, :3].mean(0)
    line = "%-28s v=(%+.3f,%+.3f,%+.3f) " % (label, m[0], m[1], m[2])
    if cmd is not None:
        line += "err=(%.3f,%.3f,%.3f) " % (abs(m[0] - cmd[0]), abs(m[1] - cmd[1]), abs(m[2] - cmd[2]))
    line += "up_min=%.3f z_max=%.3f end=(%.2f,%.2f,%.2f) yaw=%.2f state=%s" % (
        a[:, 3].min(), a[:, 5].max(), *sim.base_pos(), a[-1, 4], fsm.name)
    print(line)


def part_map():
    sim, skills, fsm = build()
    m = sim.model
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in range(m.ngeom)]
    print("=== MAP: geoms=%d  meshes=%d  boards=%s ===" % (
        m.ngeom, m.nmesh,
        [n for n in names if n and (n.startswith("flight") or n.startswith("real_") or n.startswith("cone") or n == "gravel_bed")][:30]))
    for key in ("cone1", "cone2", "cone3", "cone4", "gravel_bed", "flightB_platform",
                "flightC_platform", "real_platform", "st1", "st3"):
        gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, key)
        print("  %-16s id=%d" % (key, gid))


def part_flat():
    print("=== A) flat tracking at origin (4 s/cmd, tail 1.5 s) ===")
    cmds = [(0.4, 0, 0), (-0.4, 0, 0), (0, 0.2, 0), (0, 0, 0.4), (0.4, 0.2, 0.4), (0.4, -0.2, -0.4), (0, 0, 0)]
    for c in cmds:
        sim, skills, fsm = build()
        place(sim, 0.0, 0.0)
        warm(sim, fsm)
        rec = drive(sim, fsm, c, 4.0)
        summarise(str(c), sim, fsm, rec, cmd=c)


def part_stop():
    print("=== B) stop / hold / resume (origin) ===")
    sim, skills, fsm = build()
    place(sim, 0.0, 0.0)
    warm(sim, fsm)
    drive(sim, fsm, (0.4, 0, 0), 4.0)
    rec = drive(sim, fsm, (0, 0, 0), 3.0, )
    a = np.array(rec)
    print("stop 3s: last1s |v|=(%.3f,%.3f,%.3f) up_min=%.3f state=%s" % (
        abs(a[-50:, 0]).mean(), abs(a[-50:, 1]).mean(), abs(a[-50:, 2]).mean(), a[-50:, 3].min(), fsm.name))
    rec = drive(sim, fsm, (0.4, 0, 0), 3.0)
    a = np.array(rec)
    print("resume 3s: last1s v=(%+.3f,%+.3f,%+.3f) up_min=%.3f state=%s" % (
        a[-50:, 0].mean(), a[-50:, 1].mean(), a[-50:, 2].mean(), a[-50:, 3].min(), fsm.name))


def part_turn():
    print("=== C) turn + straight (heading assist on/off): W2s -> (0.4,0,0.4)1s -> W5s ===")
    for hdg in (True, False):
        sim, skills, fsm = build(hdg=hdg)
        place(sim, 0.0, 0.0)
        warm(sim, fsm)
        drive(sim, fsm, (0.4, 0, 0), 2.0)
        drive(sim, fsm, (0.4, 0, 0.4), 1.0)
        y0 = yaw_of(sim)
        rec = drive(sim, fsm, (0.4, 0, 0), 5.0)
        a = np.array(rec)
        print("hdg=%d: yaw_after_turn=%.3f  yaw_drift_last4s=%.3f  y_end=%.3f  up_min=%.3f" % (
            hdg, y0, a[-1, 4] - a[0, 4], float(sim.base_pos()[1]), a[:, 3].min()))


def part_stairs():
    print("=== D) lab stairs: (0.55,-3.0) W 16 s; and stop mid-stairs + resume ===")
    sim, skills, fsm = build()
    place(sim, 0.55, -3.0)
    warm(sim, fsm)
    rec = drive(sim, fsm, (0.4, 0, 0), 16.0)
    summarise("lab W16s", sim, fsm, rec, cmd=(0.4, 0, 0), tail=2.0)

    sim, skills, fsm = build()
    place(sim, 0.55, -3.0)
    warm(sim, fsm)
    drive(sim, fsm, (0.4, 0, 0), 3.0)
    rec = drive(sim, fsm, (0, 0, 0), 2.5)
    a = np.array(rec)
    print("mid-stairs stop: |v_last1s|=(%.3f,%.3f,%.3f) up_min=%.3f z=%.2f end=(%.2f,%.2f,%.2f) state=%s" % (
        abs(a[-50:, 0]).mean(), abs(a[-50:, 1]).mean(), abs(a[-50:, 2]).mean(),
        a[-50:, 3].min(), float(sim.base_pos()[2]), *sim.base_pos(), fsm.name))
    rec = drive(sim, fsm, (0.4, 0, 0), 11.0)
    summarise("resume W11s", sim, fsm, rec, cmd=(0.4, 0, 0), tail=2.0)


def part_flights():
    print("=== E) stairs flights: B 12cm class (y=-2.0) & C 16cm class (y=-6.2), from x=-10.6, W 13 s ===")
    for name, y in (("flightB", -2.0), ("flightC", -6.2)):
        sim, skills, fsm = build()
        place(sim, -10.6, y)
        warm(sim, fsm)
        rec = drive(sim, fsm, (0.4, 0, 0), 13.0)
        summarise(name + " W13s", sim, fsm, rec, cmd=(0.4, 0, 0), tail=2.0)


def part_gravel():
    print("=== F) gravel road (y=8.4): (-4.0, 8.4) W 16 s ===")
    sim, skills, fsm = build()
    place(sim, -4.0, 8.4)
    warm(sim, fsm)
    rec = drive(sim, fsm, (0.4, 0, 0), 16.0)
    a = np.array(rec)
    summarise("gravel W16s", sim, fsm, rec, cmd=(0.4, 0, 0), tail=4.0)
    print("  gravel: y_drift=%.2f  up_min=%.3f  max_tilt=%.1f deg  vx_mean=%.3f" % (
        float(sim.base_pos()[1] - 8.4), a[:, 3].min(),
        float(np.degrees(np.arccos(np.clip(a[:, 3].min(), -1.0, 1.0)))),
        a[-200:, 0].mean()))


def part_cones():
    print("=== G) conical ramps ===")
    cases = [
        ("cone1 from -y", 7.8, -0.3, np.pi / 2, 9.0),
        ("cone2 from -x", 5.0, 5.6, 0.0, 9.0),
        ("cone3 from -y", -7.5, 0.0, np.pi / 2, 9.0),
        ("cone1 from -x", 4.8, 2.2, 0.0, 9.0),
        ("cone4 from -x", -9.8, 5.8, 0.0, 9.0),
    ]
    for label, x, y, yaw, secs in cases:
        sim, skills, fsm = build()
        place(sim, x, y, yaw)
        warm(sim, fsm)
        rec = drive(sim, fsm, (0.4, 0, 0), secs)
        a = np.array(rec)
        print("%-16s up_min=%.3f z_max=%.3f end=(%.2f,%.2f,%.2f) state=%s" % (
            label, a[:, 3].min(), a[:, 5].max(), *sim.base_pos(), fsm.name))


def part_stones():
    print("=== H) old stone steps (x=-4.2, 10/20/30 cm) from (-4.2, 0.0) facing +y ===")
    sim, skills, fsm = build()
    place(sim, -4.2, 0.0, np.pi / 2)
    warm(sim, fsm)
    rec = drive(sim, fsm, (0.4, 0, 0), 7.0)
    a = np.array(rec)
    print("stones: up_min=%.3f z_max=%.3f end=(%.2f,%.2f,%.2f) state=%s" % (
        a[:, 3].min(), a[:, 5].max(), *sim.base_pos(), fsm.name))


def part_reverse():
    print("=== I) reverse: origin S 3 s ===")
    sim, skills, fsm = build()
    place(sim, 0.0, 0.0)
    warm(sim, fsm)
    rec = drive(sim, fsm, (-0.4, 0, 0), 3.0)
    summarise("reverse S3s", sim, fsm, rec, cmd=(-0.4, 0, 0))


if __name__ == "__main__":
    part_map()
    part_flat()
    part_stop()
    part_turn()
    part_stairs()
    part_flights()
    part_gravel()
    part_cones()
    part_stones()
    part_reverse()
