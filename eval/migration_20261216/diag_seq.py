"""Diagnose sideflip -> queued backflip failure on the unified model."""
import math
import sys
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


def pyr(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def scenario(tag, start=(6.0, -8.0), events=(), total=14.0, trace=()):
    sim, skills = A.build(mkargs())
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    d = sim.data
    d.qpos[:3] = [start[0], start[1], 0.45]; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0; mujoco.mj_forward(sim.model, d)
    ev = sorted(events, key=lambda e: e[0]); k = 0
    cmd = np.zeros(3)
    print(f"=== {tag} ===")
    for t in np.arange(0.02, total + 1e-9, 0.02):
        while k < len(ev) and ev[k][0] <= t + 1e-9:
            tt, c, req = ev[k]
            if c is not None: cmd = np.array(c, float)
            if req is not None: fsm.request(req)
            k += 1
        out = fsm.step(cmd); sim.apply(out); sim.step()
        r, p, y = pyr(d.qpos[3:7]); w = np.linalg.norm(sim.angvel_b())
        if any(a <= t <= b for a, b in trace):
            sk = fsm.skills.get("BACKFLIP") if fsm.name == "BACKFLIP" else fsm.skills.get("SIDEFLIP") if fsm.name == "SIDEFLIP" else None
            print(f"  t={t:5.2f} {fsm.name:<13} pos=({d.qpos[0]:5.2f},{d.qpos[1]:5.2f},{d.qpos[2]:.2f}) up={sim.upright():5.2f} "
                  f"rpy=({r:6.1f},{p:6.1f},{y:6.1f}) |w|={w:5.2f} "
                  f"phase={getattr(sk,'phase',getattr(sk,'h_phase',''))} frame={getattr(sk,'frame','')}")
    r, p, y = pyr(d.qpos[3:7])
    print(f"  END state={fsm.name} pos={d.qpos[:3].round(2).tolist()} up={sim.upright():.2f} rpy=({r:.1f},{p:.1f},{y:.1f})")


def main():
    # full sequence: backflip @1.0, sideflip @1.8, backflip @2.6 (queued)
    scenario("A) R1@1.0 L1@1.8 R1@2.6 (queued)", events=[(1.0, None, "BACKFLIP"), (1.8, None, "SIDEFLIP"), (2.6, None, "BACKFLIP")],
             total=11.0, trace=[(5.5, 7.2)])
    # sideflip then a delayed backflip request (more rest)
    scenario("B) sideflip @1.0, backflip @6.5", events=[(1.0, None, "SIDEFLIP"), (6.5, None, "BACKFLIP")],
             total=11.0, trace=[(5.3, 7.4)])
    # backflip directly from where the sideflip ended (5.69,-6.88)
    scenario("C) backflip from (5.69,-6.88)", start=(5.69, -6.88), events=[(1.0, None, "BACKFLIP")],
             total=6.0, trace=[(0.8, 3.0)])
    # sideflip alone: check end yaw
    scenario("D) sideflip alone", events=[(1.0, None, "SIDEFLIP")], total=6.0, trace=[(2.4, 3.6)])


if __name__ == "__main__":
    main()
